-- Generic read-only flight-state announcements for an ArduPlane QuadPlane.
-- This script never commands modes, motors, servos, arming, or missions.

local INFO = 6
local TILT_FUNCTION = 41
local NAV_VTOL_TAKEOFF = 84
local NAV_VTOL_LAND = 85
local REPORT_TICKS = 60 -- 60 * 500 ms = 30 s; stage changes report immediately

local mode_names = {
    [0]="MANUAL", [1]="CIRCLE", [2]="STABILIZE", [5]="FBWA",
    [6]="FBWB", [7]="CRUISE", [10]="AUTO", [11]="RTL",
    [12]="LOITER", [13]="TAKEOFF", [15]="GUIDED",
    [17]="QSTABILIZE", [18]="QHOVER", [19]="QLOITER",
    [20]="QLAND", [21]="QRTL", [23]="QACRO",
    [25]="LOITER_TO_QLAND",
}

local last_mode = nil
local last_armed = nil
local last_stage = nil
local last_tilt_pwm = nil
local report_ticks = 0

local function send(text)
    gcs:send_text(INFO, "VTOL: " .. text)
end

local function is_q_mode(mode)
    return mode == 17 or mode == 18 or mode == 19 or mode == 20 or
           mode == 21 or mode == 23 or mode == 25
end

local function get_stage(mode, armed, flying, nav_id, tilt_pwm)
    if not armed then return "GROUND_DISARMED" end
    if mode == 20 or mode == 25 then return "Q_LANDING" end
    if mode == 21 then return "Q_RETURN" end
    if mode == 17 then return "Q_ATTITUDE_CONTROL" end
    if mode == 18 then return "Q_ALT_HOLD" end
    if mode == 19 then return "Q_POSITION_HOLD" end
    if mode == 23 then return "Q_ACRO" end

    if mode == 10 and nav_id == NAV_VTOL_TAKEOFF then
        return "Q_TAKEOFF"
    end
    if mode == 10 and nav_id == NAV_VTOL_LAND then
        if tilt_pwm == nil or tilt_pwm <= 1250 then return "Q_LANDING" end
        if tilt_pwm < 1850 then return "TRANSITION_FW_TO_Q" end
        return "FW_APPROACH"
    end

    if tilt_pwm ~= nil and tilt_pwm > 1250 and tilt_pwm < 1850 then
        if last_tilt_pwm ~= nil and tilt_pwm < last_tilt_pwm then
            return "TRANSITION_FW_TO_Q"
        end
        return "TRANSITION_Q_TO_FW"
    end
    if tilt_pwm ~= nil and tilt_pwm >= 1850 then return "FW_FLIGHT" end
    if is_q_mode(mode) or (mode == 10 and flying) then return "Q_FLIGHT" end
    if flying then return "FW_FLIGHT" end
    return "GROUND_ARMED"
end

local function update()
    local mode = vehicle:get_mode()
    local armed = arming:is_armed()
    local flying = vehicle:get_likely_flying()
    local nav_id = mission:get_current_nav_id()
    local tilt_pwm = SRV_Channels:get_output_pwm(TILT_FUNCTION)
    local mode_name = mode_names[mode] or ("UNKNOWN_" .. tostring(mode))

    if mode ~= last_mode then
        send("MODE " .. mode_name)
        last_mode = mode
    end
    if armed ~= last_armed then
        send(armed and "ARMED" or "DISARMED")
        last_armed = armed
    end

    local stage = get_stage(mode, armed, flying, nav_id, tilt_pwm)
    if stage ~= last_stage then
        send("STAGE " .. stage)
        last_stage = stage
    end

    report_ticks = report_ticks + 1
    if report_ticks >= REPORT_TICKS then
        local airspeed = ahrs:airspeed_estimate()
        local air_text = airspeed and string.format("%.1f", airspeed) or "NA"
        local tilt_text = tilt_pwm and tostring(tilt_pwm) or "NA"
        send(string.format("STATUS mode=%s stage=%s armed=%s flying=%s air=%s tilt=%s",
            mode_name, stage, tostring(armed), tostring(flying), air_text, tilt_text))
        report_ticks = 0
    end

    last_tilt_pwm = tilt_pwm
    return update, 500
end

send("flight status monitor loaded")
return update, 500
