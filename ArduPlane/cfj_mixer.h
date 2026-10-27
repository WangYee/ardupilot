#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>

#ifndef AP_PLANE_CFJ_ENABLED
#define AP_PLANE_CFJ_ENABLED 0
#endif

#if AP_PLANE_CFJ_ENABLED
class AP_CFJ_Mixer {
public:
    AP_CFJ_Mixer() { AP_Param::setup_object_defaults(this, var_info); }
    void update(bool allowed, float yaw_scaled);
    bool enabled() const { return _enable.get() != 0; }
    static const AP_Param::GroupInfo var_info[];

private:
    AP_Int8 _enable;
    bool _owns_outputs = false;
    uint32_t _last_log_ms = 0;
};
#endif
