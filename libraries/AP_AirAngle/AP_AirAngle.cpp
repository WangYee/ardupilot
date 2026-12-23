#include "AP_AirAngle.h"

#if AP_AIRANGLE_ENABLED

#include <AP_HAL/utility/sparse-endian.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/crc.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <GCS_MAVLink/GCS.h>

const AP_Param::GroupInfo AP_AirAngle::var_info[] = {
    // @Param: MASK
    // @DisplayName: Air angle vane channels
    // @Description: Select angle of attack and sideslip channels on one UART. Set exactly one SERIALx_PROTOCOL to 53 and SERIALx_BAUD to 115 and reboot after serial changes. Measurements are for logging and telemetry only.
    // @Bitmask: 0:Angle of attack,1:Sideslip
    // @User: Standard
    AP_GROUPINFO("MASK", 1, AP_AirAngle, _mask, 0),

    // @Param: AOA_OFS
    // @DisplayName: Angle of attack zero
    // @Description: Board reading at zero angle of attack. Subtracted before direction reversal and wrapping.
    // @Units: deg
    // @Range: 0 360
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("AOA_OFS", 2, AP_AirAngle, _offset[AOA], 0),

    // @Param: SSA_OFS
    // @DisplayName: Sideslip zero
    // @Description: Board reading at zero sideslip. Subtracted before direction reversal and wrapping.
    // @Units: deg
    // @Range: 0 360
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("SSA_OFS", 3, AP_AirAngle, _offset[SSA], 0),

    // @Param: AOA_REV
    // @DisplayName: Reverse angle of attack
    // @Description: Reverse the sign of the angle of attack after subtracting the zero reading.
    // @Values: 0:Normal,1:Reversed
    // @User: Standard
    AP_GROUPINFO("AOA_REV", 4, AP_AirAngle, _reverse[AOA], 0),

    // @Param: SSA_REV
    // @DisplayName: Reverse sideslip
    // @Description: Reverse the sign of the sideslip angle after subtracting the zero reading.
    // @Values: 0:Normal,1:Reversed
    // @User: Standard
    AP_GROUPINFO("SSA_REV", 5, AP_AirAngle, _reverse[SSA], 0),

    // @Param: GCS_HZ
    // @DisplayName: Vane telemetry rate
    // @Description: Maximum NAMED_VALUE_FLOAT rate per enabled channel. Zero disables named floats without affecting onboard VANE logs.
    // @Units: Hz
    // @Range: 0 10
    // @User: Advanced
    AP_GROUPINFO("GCS_HZ", 6, AP_AirAngle, _gcs_hz, 5),

    AP_GROUPEND
};

AP_AirAngle::AP_AirAngle()
{
    AP_Param::setup_object_defaults(this, var_info);
}

void AP_AirAngle::init()
{
    _initialised = true;
    _last_report_ms = AP_HAL::millis();
    invalidate();

#if AP_SERIALMANAGER_ENABLED
    const auto protocol = AP_SerialManager::SerialProtocol_AirAngle;
    const auto &manager = AP::serialmanager();
    if (manager.have_serial(protocol, 1) || manager.find_baudrate(protocol, 0) != 115200) {
        return;
    }
    _port = manager.find_serial(protocol, 0);
    if (_port != nullptr) {
        _port->begin(115200, 256, 0);
        _port->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
    }
#endif
}

void AP_AirAngle::invalidate()
{
    _length = 0;
    _have_frame = false;
    _valid = 0;
    for (float &angle : _angle) {
        angle = NaNf;
    }
}

bool AP_AirAngle::get_angle_deg(Channel channel, float &angle) const
{
    if (channel >= NUM_CHANNELS || !(_valid & (1U << channel)) ||
        AP_HAL::millis() - _last_frame_ms >= TIMEOUT_MS) {
        return false;
    }
    angle = _angle[channel];
    return true;
}

// AA 55, two little-endian binary32 angles, then the sum of the eight payload bytes.
void AP_AirAngle::parse_byte(uint8_t byte, uint32_t now_ms)
{
    if (_length == 0 && byte != 0xAA) {
        return;
    }
    if (_length == 1 && byte != 0x55) {
        _length = (byte == 0xAA) ? 1 : 0;
        return;
    }
    _frame[_length++] = byte;
    if (_length < FRAME_LEN) {
        return;
    }
    if (crc_sum_of_bytes(&_frame[2], 8) == _frame[FRAME_LEN - 1]) {
        decode_frame(now_ms);
        _length = 0;
        return;
    }

    // A truncated frame can already contain the next header or its first byte.
    for (uint8_t i = 1; i < FRAME_LEN; i++) {
        if (_frame[i] == 0xAA && (i == FRAME_LEN - 1 || _frame[i + 1] == 0x55)) {
            _length = FRAME_LEN - i;
            memmove(_frame, &_frame[i], _length);
            return;
        }
    }
    _length = 0;
}

void AP_AirAngle::decode_frame(uint32_t now_ms)
{
    _last_frame_ms = now_ms;
    _have_frame = true;
    _valid = 0;
    float raw[NUM_CHANNELS] {NaNf, NaNf};
    for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
        _angle[i] = NaNf;
        const uint8_t bit = 1U << i;
        if (!(_active_mask & bit)) {
            continue;
        }
        const uint32_t bits = le32toh_ptr(&_frame[2 + 4 * i]);
        // Reject infinities and all NaNs, including signalling NaNs, before FP operations.
        if ((bits & 0x7F800000U) == 0x7F800000U) {
            continue;
        }
        const float value = int32_to_float_le(bits);
        if (value < 0 || value >= 360) {
            continue;
        }
        raw[i] = value;
        const float offset = _offset[i].get();
        if (!isfinite(offset) || offset < 0 || offset > 360 || (_reverse[i] != 0 && _reverse[i] != 1)) {
            continue;
        }
        const float delta = _reverse[i] ? offset - value : value - offset;
        // Match the USB monitor's half-open interval [-180, 180).
        _angle[i] = wrap_360(delta + 180.0f) - 180.0f;
        _valid |= bit;
    }
    log_sample(raw[AOA], raw[SSA]);
}

void AP_AirAngle::log_sample(float raw_aoa, float raw_ssa) const
{
#if HAL_LOGGING_ENABLED
    // @LoggerMessage: VANE
    // @Description: One entry per decoded air angle frame and one invalid entry on timeout
    // @Field: TimeUS: Flight controller time at decoding or timeout, not sensor acquisition time
    // @Field: Mask: Enabled channels, bit 0 angle of attack and bit 1 sideslip
    // @Field: Valid: Valid corrected angles, same bits as Mask
    // @Field: RawAOA: Board angle of attack before flight controller correction
    // @Field: RawSSA: Board sideslip before flight controller correction
    // @Field: AOA: Corrected angle of attack
    // @Field: SSA: Corrected sideslip
    AP::logger().WriteStreaming("VANE", "TimeUS,Mask,Valid,RawAOA,RawSSA,AOA,SSA",
                                "s--hhdd", "F--0000", "QBBffff",
                                AP_HAL::micros64(), _active_mask, _valid, raw_aoa, raw_ssa, _angle[AOA], _angle[SSA]);
#endif
}

void AP_AirAngle::send_telemetry() const
{
#if HAL_GCS_ENABLED
    if (_active_mask & (1U << AOA)) {
        gcs().send_named_float("VANE_AOA", _angle[AOA]);
    }
    if (_active_mask & (1U << SSA)) {
        gcs().send_named_float("VANE_SSA", _angle[SSA]);
    }
#endif
}

void AP_AirAngle::report_health(uint32_t now_ms)
{
#if HAL_GCS_ENABLED
    if (_active_mask == _valid) {
        _last_report_ms = now_ms;
        if (_warned) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VANE: valid data restored");
            _warned = false;
        }
        return;
    }
    if (now_ms - _last_report_ms < (_warned ? 10000U : 1000U)) {
        return;
    }
    _last_report_ms = now_ms;
    _warned = true;
    if (_port == nullptr || !_port->is_initialized()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VANE: check one SERIAL protocol 53, baud 115");
    } else if (!_have_frame) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VANE: no valid UART frame");
    } else {
        const uint8_t missing = _active_mask & ~_valid;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VANE: invalid %s", missing == 3 ? "AOA/SSA" : (missing == 1 ? "AOA" : "SSA"));
    }
#endif
}

void AP_AirAngle::update()
{
    if (!_initialised) {
        init();
    }
    const uint32_t now_ms = AP_HAL::millis();
    const uint8_t mask = uint8_t(_mask.get()) & 3U;
    const bool changed = _active_mask != mask;
    const bool stalled = now_ms - _last_update_ms >= TIMEOUT_MS;
    _last_update_ms = now_ms;
    if (changed) {
        invalidate();
        _active_mask = mask;
        _warned = false;
        _last_report_ms = now_ms;
    }
    if (mask == 0) {
        return;
    }

    if (_have_frame && now_ms - _last_frame_ms >= TIMEOUT_MS) {
        invalidate();
        log_sample(NaNf, NaNf);
    }
    if (_port != nullptr) {
        // Never replay data queued while disabled or during a scheduler stall.
        if (changed || stalled) {
            _port->discard_input();
        }
        // A 50 Hz Plane loop normally dequeues two 100 Hz measurements at once.
        uint8_t buffer[96];
        const ssize_t count = _port->read(buffer, sizeof(buffer));
        if (count > 0) {
            // A partial first frame must also expire before any valid frame arrives.
            if (now_ms - _last_rx_ms >= TIMEOUT_MS) {
                _length = 0;
            }
            _last_rx_ms = now_ms;
            for (ssize_t i = 0; i < count; i++) {
                parse_byte(buffer[i], now_ms);
            }
        }
    }
    report_health(now_ms);
    const int8_t hz = _gcs_hz.get();
    if (hz > 0 && hz <= 10 && now_ms - _last_gcs_ms >= (999U + hz) / hz) {
        _last_gcs_ms = now_ms;
        send_telemetry();
    }
}
#endif // AP_AIRANGLE_ENABLED
