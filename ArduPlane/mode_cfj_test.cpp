#include "Plane.h"
#include "cfj_kinematics.h"

#if AP_PLANE_CFJ_ENABLED

bool ModeCFJTest::_pre_arm_checks(size_t buflen, char *buffer) const
{
    if (!Mode::_pre_arm_checks(buflen, buffer)) {
        return false;
    }
    if (!plane.g2.cfj_mixer.enabled() || !plane.yawController.rate_control_enabled() ||
        plane.g.acro_yaw_rate <= 0) {
        hal.util->snprintf(buffer, buflen, "CFJ_TEST requires CFJ and yaw rate control");
        return false;
    }
    if (!CFJKinematics::valid_attitude(plane.ahrs.get_roll_rad(), plane.ahrs.get_pitch_rad())) {
        hal.util->snprintf(buffer, buflen, "CFJ_TEST requires roll/pitch within 60 deg");
        return false;
    }
    return true;
}

bool ModeCFJTest::_enter()
{
    char reason[100] {};
    if (!_pre_arm_checks(sizeof(reason), reason)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s", reason);
        return false;
    }
    reset_controllers();
    plane.yawController.reset_rate_PID();
    was_active = false;
    return true;
}

void ModeCFJTest::_exit()
{
    reset_controllers();
    plane.yawController.reset_rate_PID();
}

bool ModeCFJTest::keep_integrators() const
{
    return plane.arming.is_armed_and_safety_off() &&
           !plane.any_failsafe_triggered() && !plane.failsafe.rc_failsafe &&
           plane.g2.cfj_mixer.enabled() && plane.yawController.rate_control_enabled() &&
           plane.g.acro_yaw_rate > 0;
}

bool ModeCFJTest::mode_allows_autotuning() const
{
    // Only the body-r controller supports native AUTOTUNE in this mode.
    return plane.g2.axis_bitmask.get() == int8_t(Plane::AutoTuneAxis::YAW);
}

bool ModeCFJTest::use_throttle_limits() const
{
    return !plane.g.throttle_passthru_stabilize;
}

void ModeCFJTest::update()
{
    plane.nav_roll_cd = plane.channel_roll->norm_input() * plane.aparm.roll_limit * 100;
    const float pitch_input = plane.channel_pitch->norm_input();
    const float pitch_delta = pitch_input >= 0 ? pitch_input * plane.aparm.pitch_limit_max :
                              -pitch_input * plane.pitch_limit_min;
    // Log the actual attitude target, including the explicitly configured offset.
    plane.nav_pitch_cd = constrain_float(plane.g.pitch_trim + pitch_delta,
                                        plane.pitch_limit_min, plane.aparm.pitch_limit_max) * 100;
}

void ModeCFJTest::run()
{
    const bool active = keep_integrators();
    const float scaler = plane.get_speed_scaler();
    const float roll = plane.ahrs.get_roll_rad();
    const float pitch = plane.ahrs.get_pitch_rad();
    const Vector3f gyro = plane.ahrs.get_gyro();
    float roll_dot, pitch_dot;
    if (!CFJKinematics::euler_rates(roll, pitch, degrees(gyro.x), degrees(gyro.y),
                                    degrees(gyro.z), roll_dot, pitch_dot)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "CFJ_TEST kinematics invalid; exit FBWA");
        plane.set_mode(plane.mode_fbwa, ModeReason::UNKNOWN);
        return;
    }
    if (!active || !was_active) {
        plane.rollController.reset_angle_target_rate(roll_dot);
        plane.pitchController.reset_angle_target_rate(pitch_dot);
    }
    was_active = active;
    // These are Euler angle rates, without the fixed-wing pitch coordination offset.
    const float roll_target = plane.rollController.get_angle_rate_target(plane.nav_roll_cd, false);
    const float pitch_target = plane.pitchController.get_angle_rate_target(plane.nav_pitch_cd, false);
    const float yaw_target = active ? plane.rudder_in_expo(true) / SERVO_MAX * plane.g.acro_yaw_rate : 0.0f;
    float p_target, q_target;
    if (!CFJKinematics::body_targets(roll, pitch, roll_target, pitch_target, yaw_target, p_target, q_target)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "CFJ_TEST rate target invalid; exit FBWA");
        plane.set_mode(plane.mode_fbwa, ModeReason::UNKNOWN);
        return;
    }
    const float p_limited = plane.rollController.constrain_body_rate_target(p_target);
    const float q_limited = plane.pitchController.constrain_body_rate_target(q_target);
#if HAL_LOGGING_ENABLED
    const uint8_t flags = (!is_equal(p_limited, p_target) ? 1U : 0U) |
                          (!is_equal(q_limited, q_target) ? 2U : 0U) | (!active ? 4U : 0U);
    // Rates are deg/s. Flags: bit0 p limited, bit1 q limited, bit2 inactive.
    AP::logger().Write("CFKT", "TimeUS,Phi,Theta,EDR,EDP,PReq,QReq,PCmd,QCmd,RCmd,Flags",
                       "QfffffffffB", AP_HAL::micros64(), degrees(roll), degrees(pitch),
                       roll_target, pitch_target, p_target, q_target, p_limited, q_limited, yaw_target, flags);
#endif
    output_pilot_throttle();
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron,
        plane.rollController.run_body_rate_control(p_limited, scaler, !active, !active));
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator,
        plane.pitchController.run_body_rate_control(q_limited, scaler, !active, !active));
    float yaw_output = 0;
    if (active) {
        yaw_output = plane.yawController.get_rate_out(yaw_target, scaler, false);
    } else {
        plane.yawController.reset_rate_PID();
    }
    output_rudder_and_steering(yaw_output);
}

#endif // AP_PLANE_CFJ_ENABLED
