#pragma once

#include <AP_SerialManager/AP_SerialManager_config.h>

#ifndef AP_AIRANGLE_ENABLED
#define AP_AIRANGLE_ENABLED (AP_SERIALMANAGER_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif

#if AP_AIRANGLE_ENABLED
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>

// Passive receiver for the ESP32-C3 dual air-angle vane board.
class AP_AirAngle
{
public:
    AP_AirAngle();
    CLASS_NO_COPY(AP_AirAngle);

    static const AP_Param::GroupInfo var_info[];
    void update();

    enum Channel : uint8_t { AOA, SSA, NUM_CHANNELS };

    // Returns false for a disabled, invalid or stale measurement.
    bool get_angle_deg(Channel channel, float &angle) const;

private:
    static constexpr uint8_t FRAME_LEN = 11;
    static constexpr uint32_t TIMEOUT_MS = 250;

    AP_Int8 _mask;
    AP_Float _offset[NUM_CHANNELS];
    AP_Int8 _reverse[NUM_CHANNELS];
    AP_Int8 _gcs_hz;

    AP_HAL::UARTDriver *_port = nullptr;
    bool _initialised = false;
    uint8_t _frame[FRAME_LEN] {};
    uint8_t _length = 0;
    uint8_t _active_mask = 0;
    uint8_t _valid = 0;
    float _angle[NUM_CHANNELS] {};
    bool _have_frame = false;
    uint32_t _last_update_ms = 0;
    uint32_t _last_rx_ms = 0;
    uint32_t _last_frame_ms = 0;
    uint32_t _last_gcs_ms = 0;
    uint32_t _last_report_ms = 0;
    bool _warned = false;

    void init();
    void parse_byte(uint8_t byte, uint32_t now_ms);
    void decode_frame(uint32_t now_ms);
    void invalidate();
    void log_sample(float raw_aoa, float raw_ssa) const;
    void send_telemetry() const;
    void report_health(uint32_t now_ms);
};
#endif // AP_AIRANGLE_ENABLED
