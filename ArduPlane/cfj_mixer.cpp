#include "cfj_mixer.h"

#if AP_PLANE_CFJ_ENABLED
#include "cfj_allocation.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <SRV_Channel/SRV_Channel.h>

const AP_Param::GroupInfo AP_CFJ_Mixer::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: CFJ single-sided allocation
    // @Description: Map positive rudder scaled output to left CFJ (Actuator4), negative to right CFJ (Actuator5). Zero closes both. Requires one non-reversed output for each function, with MIN as off and MAX as full. Only MANUAL, FBWA and ACRO are enabled by this experimental integration. No yaw controller or baseline is added.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO_FLAGS("ENABLE", 0, AP_CFJ_Mixer, _enable, 0, AP_PARAM_FLAG_ENABLE),
    AP_GROUPEND
};

static bool valid_channel(SRV_Channel::Function function)
{
    const uint32_t mask = SRV_Channels::get_output_channel_mask(function);
    const SRV_Channel *channel = SRV_Channels::get_channel_for(function);
    return mask != 0 && (mask & (mask - 1)) == 0 && channel != nullptr &&
           !channel->get_reversed() && channel->get_output_min() > 0 &&
           channel->get_output_max() > channel->get_output_min();
}

static void write_jet(SRV_Channel::Function function, float command)
{
    const uint32_t mask = SRV_Channels::get_output_channel_mask(function);
    for (uint8_t i = 0; i < 32; i++) {
        if ((mask & (uint32_t(1) << i)) == 0) {
            continue;
        }
        const SRV_Channel *channel = SRV_Channels::srv_channel(i);
        if (channel == nullptr) {
            continue;
        }
        const uint16_t off = channel->get_output_min();
        const uint16_t maximum = channel->get_output_max();
        const uint16_t pwm = maximum > off ? off + uint16_t(command * (maximum - off)) : off;
        // Called after calc_pwm, before output_ch_all; never touches surfaces.
        SRV_Channels::set_output_pwm_chan(i, pwm);
    }
}

void AP_CFJ_Mixer::update(bool allowed, float yaw_scaled)
{
    const bool enabled = _enable.get() == 1;
    if (!enabled && !_owns_outputs) {
        return; // Default-disabled firmware does not claim generic actuators.
    }
    _owns_outputs = true;
    const bool configured = valid_channel(SRV_Channel::k_actuator4) && valid_channel(SRV_Channel::k_actuator5);
    const bool finite = std::isfinite(yaw_scaled);
    const bool active = enabled && allowed && configured && finite;
    const auto output = CFJSingle::allocate(yaw_scaled, active);
    write_jet(SRV_Channel::k_actuator4, output.left);
    write_jet(SRV_Channel::k_actuator5, output.right);

#if HAL_LOGGING_ENABLED
    const uint32_t now = AP_HAL::millis();
    if (now - _last_log_ms >= 40) {
        _last_log_ms = now;
        const uint8_t flags = (!allowed ? 1 : 0) | (!configured ? 2 : 0) | (!finite ? 4 : 0);
        AP::logger().Write("CFJM", "TimeUS,En,Act,Yaw,Left,Right,Flags", "QBBfffB",
                           AP_HAL::micros64(), uint8_t(enabled), uint8_t(active),
                           finite ? yaw_scaled : 0.0f, output.left, output.right, flags);
    }
#endif
}
#endif
