-- Parameterised static motor matrix for the 8-motor QuadPlane.
-- ArduPilot Plane 4.7.0 ZeroOneM9 migration, Q_FRAME_CLASS=15.
-- Coordinates are FRD millimetres: X forward, Y right, Z down.
-- Parameters are read once at boot. Disarm, change parameters, then reboot.

local MOTOR_COUNT = 8
local PARAM_TABLE_KEY = 91
local PARAM_PREFIX = "VT8_"
local PARAM_COUNT = 49
local CONFIG_REVISION = 1

local CW = -1
local CCW = 1
local THROTTLE_FACTOR = 1.0

-- Small experimental aircraft defaults, not final-aircraft calibration.
-- TE/YE are SIMULATION INITIAL VALUEs, not collective-PWM scale factors.
local defaults = {
    {x= 400, y=-920, z=0, rot=CCW, te=1.000, ye=1.000},
    {x= 400, y= 920, z=0, rot=CW,  te=1.000, ye=1.000},
    {x=-400, y= 920, z=0, rot=CCW, te=1.000, ye=1.000},
    {x=-400, y=-920, z=0, rot=CW,  te=1.000, ye=1.000},
    {x= 780, y=-400, z=0, rot=CW,  te=1.000, ye=1.000},
    {x= 780, y= 400, z=0, rot=CCW, te=1.000, ye=1.000},
    {x=-780, y= 400, z=0, rot=CW,  te=1.000, ye=1.000},
    {x=-780, y=-400, z=0, rot=CCW, te=1.000, ye=1.000},
}

local function fail(message)
    gcs:send_text(2, "VT8 CONFIG ERROR: " .. message)
    error(message)
end

if MotorsMatrix == nil then
    fail("MotorsMatrix unavailable; set Q_FRAME_CLASS=15")
end
if not param:add_table(PARAM_TABLE_KEY, PARAM_PREFIX, PARAM_COUNT) then
    fail("cannot create parameter table")
end

local function add_parameter(index, suffix, default_value)
    if not param:add_param(PARAM_TABLE_KEY, index, suffix, default_value) then
        fail("cannot add " .. PARAM_PREFIX .. suffix)
    end
    local handle = Parameter(PARAM_PREFIX .. suffix)
    if handle == nil then
        fail("cannot bind " .. PARAM_PREFIX .. suffix)
    end
    return handle
end

local cfg_revision = add_parameter(1, "CFGREV", CONFIG_REVISION)
local motor_params = {}
local parameter_index = 2
for i, d in ipairs(defaults) do
    local stem = "M" .. tostring(i) .. "_"
    motor_params[i] = {
        x=add_parameter(parameter_index, stem .. "X", d.x),
        y=add_parameter(parameter_index + 1, stem .. "Y", d.y),
        z=add_parameter(parameter_index + 2, stem .. "Z", d.z),
        rot=add_parameter(parameter_index + 3, stem .. "ROT", d.rot),
        te=add_parameter(parameter_index + 4, stem .. "TE", d.te),
        ye=add_parameter(parameter_index + 5, stem .. "YE", d.ye),
    }
    parameter_index = parameter_index + 6
end

local function read_parameter(handle, name)
    local value = handle:get()
    if value == nil or value ~= value then
        fail(name .. " is unavailable or NaN")
    end
    return value
end

if math.abs(read_parameter(cfg_revision, "VT8_CFGREV") - CONFIG_REVISION) > 0.001 then
    fail("VT8_CFGREV must be " .. tostring(CONFIG_REVISION))
end

local motor_defs = {}
local max_abs_x = 0
local max_abs_y = 0
local weighted_yaw_sum = 0
for i, p in ipairs(motor_params) do
    local prefix = "VT8_M" .. tostring(i) .. "_"
    local x = read_parameter(p.x, prefix .. "X")
    local y = read_parameter(p.y, prefix .. "Y")
    local z = read_parameter(p.z, prefix .. "Z")
    local rotation_value = read_parameter(p.rot, prefix .. "ROT")
    local thrust_effectiveness = read_parameter(p.te, prefix .. "TE")
    local yaw_effectiveness = read_parameter(p.ye, prefix .. "YE")

    if math.abs(x) > 100000 or math.abs(y) > 100000 or math.abs(z) > 100000 then
        fail(prefix .. "coordinate exceeds 100000 mm")
    end
    if math.abs(x) < 1 and math.abs(y) < 1 then
        fail(prefix .. "X and Y cannot both be zero")
    end
    if math.abs(math.abs(rotation_value) - 1) > 0.001 then
        fail(prefix .. "ROT must be -1 (CW) or +1 (CCW)")
    end
    if thrust_effectiveness < 0.05 or thrust_effectiveness > 2.0 then
        fail(prefix .. "TE must be in [0.05, 2.0]")
    end
    if yaw_effectiveness < 0.05 or yaw_effectiveness > 2.0 then
        fail(prefix .. "YE must be in [0.05, 2.0]")
    end

    local rotation = rotation_value > 0 and CCW or CW
    motor_defs[i] = {id=i-1, x=x, y=y, z=z, yaw=rotation,
                     thrust_eff=thrust_effectiveness,
                     yaw_eff=yaw_effectiveness, test=i}
    max_abs_x = math.max(max_abs_x, math.abs(x))
    max_abs_y = math.max(max_abs_y, math.abs(y))
    weighted_yaw_sum = weighted_yaw_sum + rotation * yaw_effectiveness
end

if max_abs_x < 1 or max_abs_y < 1 then
    fail("geometry must provide roll and pitch authority")
end
if math.abs(weighted_yaw_sum) > 0.05 then
    fail(string.format("weighted yaw imbalance %.3f", weighted_yaw_sum))
end

for _, motor in ipairs(motor_defs) do
    -- Z is recorded but does not enter this static vertical-thrust Matrix.
    local roll_factor = -(motor.y / max_abs_y) * motor.thrust_eff
    local pitch_factor = (motor.x / max_abs_x) * motor.thrust_eff
    local yaw_factor = motor.yaw * motor.yaw_eff
    MotorsMatrix:add_motor_raw(motor.id, roll_factor, pitch_factor,
                               yaw_factor, motor.test)
    if not MotorsMatrix:set_throttle_factor(motor.id, THROTTLE_FACTOR) then
        fail("cannot set throttle factor for M" .. tostring(motor.id + 1))
    end
end

if not MotorsMatrix:init(MOTOR_COUNT) then
    fail("cannot initialise 8-motor matrix")
end
motors:set_frame_string("VT8-PARAM-R1")
gcs:send_text(6, "VT8 Matrix R1 loaded: FRD mm, equal base PWM")
