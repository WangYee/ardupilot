#pragma once

#include <cmath>

// MIT mode 1 only. No common baseline, compensation, or controller here.
namespace CFJSingle {
struct Output {
    float left;
    float right;
};

inline Output allocate(float yaw_scaled, bool active)
{
    if (!active || !std::isfinite(yaw_scaled)) {
        return {0.0f, 0.0f};
    }
    const float yaw = std::fmax(-1.0f, std::fmin(1.0f, yaw_scaled / 4500.0f));
    return {std::fmax(yaw, 0.0f), std::fmax(-yaw, 0.0f)};
}
}
