#pragma once

#include <cmath>

namespace CFJKinematics {

// Experimental upright envelope; this mixed Euler/body command is singular at roll +/-90 deg.
inline bool valid_attitude(float roll, float pitch)
{
    constexpr float limit_rad = 1.0471975512f; // 60 degrees
    return std::isfinite(roll) && std::isfinite(pitch) &&
           std::fabs(roll) < limit_rad && std::fabs(pitch) < limit_rad;
}

// Angles in radians; all rates in the same units. Preserve the commanded body r.
inline bool body_targets(float roll, float pitch, float roll_dot, float pitch_dot,
                         float body_r, float &body_p, float &body_q)
{
    body_p = body_q = 0.0f;
    if (!valid_attitude(roll, pitch) || !std::isfinite(roll_dot) ||
        !std::isfinite(pitch_dot) || !std::isfinite(body_r)) {
        return false;
    }
    const float sin_roll = std::sin(roll);
    const float cos_roll = std::cos(roll);
    body_q = (pitch_dot + body_r * sin_roll) / cos_roll;
    body_p = roll_dot - std::tan(pitch) * (body_q * sin_roll + body_r * cos_roll);
    if (!std::isfinite(body_p) || !std::isfinite(body_q)) {
        body_p = body_q = 0.0f;
        return false;
    }
    return true;
}

inline bool euler_rates(float roll, float pitch, float body_p, float body_q,
                        float body_r, float &roll_dot, float &pitch_dot)
{
    roll_dot = pitch_dot = 0.0f;
    if (!valid_attitude(roll, pitch) || !std::isfinite(body_p) ||
        !std::isfinite(body_q) || !std::isfinite(body_r)) {
        return false;
    }
    roll_dot = body_p + std::tan(pitch) * (body_q * std::sin(roll) + body_r * std::cos(roll));
    pitch_dot = body_q * std::cos(roll) - body_r * std::sin(roll);
    return std::isfinite(roll_dot) && std::isfinite(pitch_dot);
}

} // namespace CFJKinematics
