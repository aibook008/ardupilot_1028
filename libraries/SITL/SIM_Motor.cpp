/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  simple electric motor simulator class
*/

#include "SIM_Motor.h"
#include "SIM_MotorTable.h"
#include "SIM_JT1_MotorTable.h"
#include "SIM_DF200_OuterBench.h"
#include <AP_Motors/AP_Motors.h>

using namespace SITL;

// calculate rotational accel and thrust for a motor
void Motor::calculate_forces(const struct sitl_input &input,
                             uint8_t motor_offset,
                             Vector3f &torque,
                             Vector3f &thrust,
                             const Vector3f &velocity_air_bf,
                             const Vector3f &gyro,
                             float air_density,
                             float voltage,
                             bool use_drag)
{

    const float pwm = input.servos[motor_offset+servo];
    float command = pwm_to_command(pwm);
    float voltage_scale = voltage / voltage_max;

    if (voltage_scale < 0.1) {
        // battery is dead
        torque.zero();
        thrust.zero();
        current = 0;
        return;
    }

    // apply slew limiter to command
    uint64_t now_us = AP_HAL::micros64();
    if (last_calc_us != 0 && slew_max > 0) {
        float dt = (now_us - last_calc_us)*1.0e-6;
        float slew_max_change = slew_max * dt;
        command = constrain_float(command, last_command-slew_max_change, last_command+slew_max_change);
    }
    last_calc_us = now_us;
    last_command = command;

    // Air-relative velocity at the rotor disk, including body rotation.
    const Vector3f motor_vel = velocity_air_bf - position % gyro;
    float motor_thrust;
    float yaw_tq;

    // work out roll and pitch of motor relative to it pointing straight up
    float roll = 0, pitch = 0;

    uint64_t now = AP_HAL::micros64();

    // possibly roll and/or pitch the motor
    if (roll_servo >= 0) {
        uint16_t servoval = update_servo(input.servos[roll_servo+motor_offset], now, last_roll_value);
        if (roll_min < roll_max) {
            roll = constrain_float(roll_min + (servoval-1000)*0.001*(roll_max-roll_min), roll_min, roll_max);
        } else {
            roll = constrain_float(roll_max + (2000-servoval)*0.001*(roll_min-roll_max), roll_max, roll_min);
        }
    }
    if (pitch_servo >= 0) {
        uint16_t servoval = update_servo(input.servos[pitch_servo+motor_offset], now, last_pitch_value);
        if (pitch_min < pitch_max) {
            pitch = constrain_float(pitch_min + (servoval-1000)*0.001*(pitch_max-pitch_min), pitch_min, pitch_max);
        } else {
            pitch = constrain_float(pitch_max + (2000-servoval)*0.001*(pitch_min-pitch_max), pitch_max, pitch_min);
        }
    }
    last_change_usec = now;

    // Resolve the actual thrust axis before looking up rotor thrust/power.
    // A positive pitch servo angle tilts the rotor axis forward in body X.
    Vector3f motor_thrust_axis = thrust_vector;
    if (!is_zero(roll) || !is_zero(pitch)) {
        Matrix3f rotation;
        rotation.from_euler(radians(roll), radians(pitch), 0);
        motor_thrust_axis = rotation * motor_thrust_axis;
    }
    const float velocity_in = MAX(0.0f, motor_vel * motor_thrust_axis);
    if (thrust_model == TABLE_JT1_FIXED || thrust_model == TABLE_JT1_TILT) {
        const auto sample = JT1MotorTable::lookup(command, thrust_model == TABLE_JT1_TILT);
        last_rpm = sample.rpm;
        motor_thrust = sample.thrust * (air_density / 1.225f);
        yaw_tq = yaw_factor * sample.torque;
    } else if (thrust_model == MOMENTUM) {
        motor_thrust = calc_thrust(command, air_density, velocity_in, voltage_scale);
        last_rpm = 0;
        yaw_tq = yaw_factor * command * (0.05 * diagonal_size * motor_thrust);
    } else {
        last_rpm = thrust_model == TABLE_DF200_OUTER_60IN ?
            DF200MotorTable::outer_bench_lookup(command).rpm : command * DF200MotorTable::PROP40_MAX_RPM;
        motor_thrust = calc_thrust_table(command, air_density, velocity_in);
        yaw_tq = thrust_model == TABLE_DF200_OUTER_60IN ?
            DF200MotorTable::prop60_torque(last_rpm, yaw_factor) :
            DF200MotorTable::prop40_torque(last_rpm, velocity_in, yaw_factor);
    }

    thrust = motor_thrust_axis * motor_thrust;
    Vector3f rotor_torque = motor_thrust_axis * yaw_tq * -1.0f;

    if (use_drag) {
        // calculate momentum drag per motor
        const float momentum_drag_factor = momentum_drag_coefficient * sqrtf(air_density * true_prop_area);
        Vector3f momentum_drag;
        momentum_drag.x = momentum_drag_factor * motor_vel.x * (sqrtf(fabsf(thrust.y)) + sqrtf(fabsf(thrust.z)));
        momentum_drag.y = momentum_drag_factor * motor_vel.y * (sqrtf(fabsf(thrust.x)) + sqrtf(fabsf(thrust.z)));
        // The application of momentum drag to the Z axis is a 'hack' to compensate for incorrect modelling
        // of the variation of thust with inflow velocity. If not applied, the vehicle will
        // climb at an unrealistic rate during operation in STABILIZE. TODO replace prop and motor model in
        // with one based on DC motor, momentum disc and blade element theory.
        momentum_drag.z = momentum_drag_factor * motor_vel.z * (sqrtf(fabsf(thrust.x)) + sqrtf(fabsf(thrust.y)) + sqrtf(fabsf(thrust.z)));

        thrust -= momentum_drag;
    }

    // calculate total torque in newton-meters
    torque = (position % thrust) + rotor_torque;

    // calculate current
    float power;
    if (thrust_model == TABLE_JT1_FIXED || thrust_model == TABLE_JT1_TILT) {
        power = JT1MotorTable::lookup(command, thrust_model == TABLE_JT1_TILT).power;
    } else if (thrust_model == TABLE_DF200_OUTER_60IN) {
        power = DF200MotorTable::outer_bench_lookup(command).power_W;
    } else if (thrust_model == TABLE_DF200_INNER_40IN) {
        power = DF200MotorTable::prop40_power(last_rpm, velocity_in);
    } else {
        power = power_factor * fabsf(motor_thrust);
    }
    current = power / MAX(voltage, 0.1);
}

/*
  overload that also returns torque/force term breakdown for logging
 */
void Motor::calculate_forces(const struct sitl_input &input,
                             uint8_t motor_offset,
                             Vector3f &torque,
                             Vector3f &thrust,
                             const Vector3f &velocity_air_bf,
                             const Vector3f &gyro,
                             float air_density,
                             float voltage,
                             bool use_drag,
                             Vector3f &geom_torque,
                             Vector3f &rotor_tq,
                             Vector3f &mdrag_force,
                             float *vel_in,
                             float *thrust_mag,
                             Vector3f *mvel)
{
    const float pwm = input.servos[motor_offset+servo];
    float command = pwm_to_command(pwm);
    float voltage_scale = voltage / voltage_max;

    geom_torque.zero();
    rotor_tq.zero();
    mdrag_force.zero();
    if (vel_in) *vel_in = 0;
    if (thrust_mag) *thrust_mag = 0;
    if (mvel) mvel->zero();

    if (voltage_scale < 0.1) {
        torque.zero();
        thrust.zero();
        current = 0;
        return;
    }

    uint64_t now_us = AP_HAL::micros64();
    if (last_calc_us != 0 && slew_max > 0) {
        float dt = (now_us - last_calc_us)*1.0e-6;
        float slew_max_change = slew_max * dt;
        command = constrain_float(command, last_command-slew_max_change, last_command+slew_max_change);
    }
    last_calc_us = now_us;
    last_command = command;

    Vector3f motor_vel = velocity_air_bf - position % gyro;
    if (mvel) *mvel = motor_vel;

    float motor_thrust;
    float yaw_tq;
    float velocity_in = 0;
    Vector3f motor_thrust_axis = thrust_vector;
    float roll = 0, pitch = 0;
    uint64_t now = AP_HAL::micros64();
    if (roll_servo >= 0) {
        uint16_t servoval = update_servo(input.servos[roll_servo+motor_offset], now, last_roll_value);
        roll = constrain_float(roll_min + (servoval-1000)*0.001*(roll_max-roll_min), MIN(roll_min, roll_max), MAX(roll_min, roll_max));
    }
    if (pitch_servo >= 0) {
        uint16_t servoval = update_servo(input.servos[pitch_servo+motor_offset], now, last_pitch_value);
        pitch = constrain_float(pitch_min + (servoval-1000)*0.001*(pitch_max-pitch_min), MIN(pitch_min, pitch_max), MAX(pitch_min, pitch_max));
    }
    last_change_usec = now;
    if (!is_zero(roll) || !is_zero(pitch)) {
        Matrix3f rotation;
        rotation.from_euler(radians(roll), radians(pitch), 0);
        motor_thrust_axis = rotation * motor_thrust_axis;
    }
    velocity_in = MAX(0.0f, motor_vel * motor_thrust_axis);
    if (vel_in) *vel_in = velocity_in;
    if (thrust_model == TABLE_JT1_FIXED || thrust_model == TABLE_JT1_TILT) {
        const auto sample = JT1MotorTable::lookup(command, thrust_model == TABLE_JT1_TILT);
        last_rpm = sample.rpm;
        motor_thrust = sample.thrust * (air_density / 1.225f);
    } else if (thrust_model == MOMENTUM) {
        motor_thrust = calc_thrust(command, air_density, velocity_in, voltage_scale);
        last_rpm = 0;
    } else {
        last_rpm = thrust_model == TABLE_DF200_OUTER_60IN ?
            DF200MotorTable::outer_bench_lookup(command).rpm : command * DF200MotorTable::PROP40_MAX_RPM;
        motor_thrust = calc_thrust_table(command, air_density, velocity_in);
    }
    if (thrust_mag) *thrust_mag = motor_thrust;

    // same DF-200 measured reaction torque as the primary path above
    if (thrust_model == TABLE_JT1_FIXED || thrust_model == TABLE_JT1_TILT) {
        yaw_tq = yaw_factor * JT1MotorTable::lookup(command, thrust_model == TABLE_JT1_TILT).torque;
    } else if (thrust_model == TABLE_DF200_OUTER_60IN) {
        yaw_tq = DF200MotorTable::prop60_torque(last_rpm, yaw_factor);
    } else if (thrust_model == TABLE_DF200_INNER_40IN) {
        yaw_tq = DF200MotorTable::prop40_torque(last_rpm, velocity_in, yaw_factor);
    } else {
        const float yaw_scale = 0.05 * diagonal_size * motor_thrust;
        yaw_tq = yaw_factor * command * yaw_scale;
    }
    Vector3f rotor_torque = motor_thrust_axis * yaw_tq * -1.0f;
    thrust = motor_thrust_axis * motor_thrust;

    if (use_drag) {
        const float momentum_drag_factor = momentum_drag_coefficient * sqrtf(air_density * true_prop_area);
        Vector3f momentum_drag;
        momentum_drag.x = momentum_drag_factor * motor_vel.x * (sqrtf(fabsf(thrust.y)) + sqrtf(fabsf(thrust.z)));
        momentum_drag.y = momentum_drag_factor * motor_vel.y * (sqrtf(fabsf(thrust.x)) + sqrtf(fabsf(thrust.z)));
        momentum_drag.z = momentum_drag_factor * motor_vel.z * (sqrtf(fabsf(thrust.x)) + sqrtf(fabsf(thrust.y)) + sqrtf(fabsf(thrust.z)));
        mdrag_force = momentum_drag;
        thrust -= momentum_drag;
    }

    geom_torque = position % thrust;
    rotor_tq = rotor_torque;
    torque = geom_torque + rotor_torque;

    // calculate current
    float power;
    if (thrust_model == TABLE_JT1_FIXED || thrust_model == TABLE_JT1_TILT) {
        power = JT1MotorTable::lookup(command, thrust_model == TABLE_JT1_TILT).power;
    } else if (thrust_model == TABLE_DF200_OUTER_60IN) {
        power = DF200MotorTable::outer_bench_lookup(command).power_W;
    } else if (thrust_model == TABLE_DF200_INNER_40IN) {
        power = DF200MotorTable::prop40_power(last_rpm, velocity_in);
    } else {
        power = power_factor * fabsf(motor_thrust);
    }
    current = power / MAX(voltage, 0.1);
}

/*
  update and return current value of a servo. Calculated as 1000..2000
 */
uint16_t Motor::update_servo(uint16_t demand, uint64_t time_usec, float &last_value) const
{
    if (servo_rate <= 0) {
        return demand;
    }
    if (servo_type == SERVO_RETRACT) {
        // handle retract servos
        if (demand > 1700) {
            demand = 2000;
        } else if (demand < 1300) {
            demand = 1000;
        } else {
            demand = last_value;
        }
    }
    demand = constrain_int16(demand, 1000, 2000);
    float dt = (time_usec - last_change_usec) * 1.0e-6f;
    // assume servo moves through 90 degrees over 1000 to 2000
    float max_change = 1000 * (dt / servo_rate) * 60.0f / 90.0f;
    last_value = constrain_float(demand, last_value-max_change, last_value+max_change);
    return uint16_t(last_value+0.5);
}


// calculate current and voltage
float Motor::get_current(void) const
{
    return current;
}

// setup PWM ranges for this motor
void Motor::setup_params(uint16_t _pwm_min, uint16_t _pwm_max, float _spin_min, float _spin_max, float _expo, float _slew_max,
                         float _diagonal_size, float _power_factor, float _voltage_max, float _effective_prop_area,
                         float _velocity_max, Vector3f _position, Vector3f _thrust_vector, float _yaw_factor, 
                         float _true_prop_area, float _momentum_drag_coefficient)
{
    mot_pwm_min = _pwm_min;
    mot_pwm_max = _pwm_max;
    mot_spin_min = _spin_min;
    mot_spin_max = _spin_max;
    mot_expo = _expo;
    slew_max = _slew_max;
    power_factor = _power_factor;
    voltage_max = _voltage_max;
    effective_prop_area = _effective_prop_area;
    max_outflow_velocity = _velocity_max;
    true_prop_area = _true_prop_area;
    momentum_drag_coefficient = _momentum_drag_coefficient;
    diagonal_size = _diagonal_size;

    if (!_position.is_zero()) {
        position = _position;
    } else {
        position.x = cosf(radians(angle)) * _diagonal_size;
        position.y =  sinf(radians(angle)) * _diagonal_size;
        position.z = 0;
    }

    if (!_thrust_vector.is_zero()) {
        thrust_vector = _thrust_vector;
    }
    if (!is_zero(_yaw_factor)) {
        yaw_factor = _yaw_factor;
    }
}

/*
  convert a PWM value to a command value from 0 to 1
*/
float Motor::pwm_to_command(float pwm) const
{
    if (thrust_model == TABLE_DF200_OUTER_60IN ||
        thrust_model == TABLE_JT1_FIXED || thrust_model == TABLE_JT1_TILT) {
        // Bench throttle is the full PWM range. SPIN_MIN is a controller
        // operating limit, not the physical zero-thrust PWM.
        return constrain_float((pwm-mot_pwm_min)/(mot_pwm_max-mot_pwm_min), 0, 1);
    }
    const float pwm_thrust_max = mot_pwm_min + mot_spin_max * (mot_pwm_max - mot_pwm_min);
    const float pwm_thrust_min = mot_pwm_min + mot_spin_min * (mot_pwm_max - mot_pwm_min);
    const float pwm_thrust_range = pwm_thrust_max - pwm_thrust_min;
    return constrain_float((pwm-pwm_thrust_min)/pwm_thrust_range, 0, 1);
}

/*
  calculate thrust given a command value
*/
float Motor::calc_thrust(float command, float air_density, float velocity_in, float voltage_scale) const
{
    float velocity_out = voltage_scale * max_outflow_velocity * sqrtf((1-mot_expo)*command + mot_expo*sq(command));
    float ret = 0.5 * air_density * effective_prop_area * (sq(velocity_out) - sq(velocity_in));
#if 0
    if (command > 0) {
        ::printf("air_density=%f effective_prop_area=%f velocity_in=%f velocity_max=%f\n",
                 air_density, effective_prop_area, velocity_in, voltage_scale * max_outflow_velocity);
        ::printf("calc_thrust %.3f %.3f\n", command, ret);
    }
#endif
    return ret;
}

/*
  DF-200 table-model thrust. Outer uses bench command; inner uses RPM. Thrust >=0,
  scaled by air_density / 1.225. Voltage ignored (tables at ~398 V).
  Caller must have already written last_rpm.
*/
float Motor::calc_thrust_table(float command, float air_density, float velocity_in) const
{
    float thrust;
    if (thrust_model == TABLE_DF200_OUTER_60IN) {
        thrust = DF200MotorTable::outer_bench_lookup(command).thrust_N;
    } else {
        thrust = DF200MotorTable::prop40_thrust(last_rpm, velocity_in);
    }

    return MAX(0.0f, thrust) * (air_density / 1.225f);
}
