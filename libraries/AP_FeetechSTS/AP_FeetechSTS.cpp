#include "AP_FeetechSTS.h"

#if AP_FEETECHSTS_ENABLED

#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_HAL/utility/sparse-endian.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_Servo_Telem/AP_Servo_Telem.h>
#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>
#include <string.h>

extern const AP_HAL::HAL& hal;

const AP_Param::GroupInfo AP_FeetechSTS::var_info[] = {
    // @Param: MODE
    // @DisplayName: Feetech STS bus mode
    // @Description: Select feedback only for calibration. Control mirrors servo outputs even when disarmed if hardware safety permits. Changes take effect after reboot.
    // @Values: 0:Disabled,1:Feedback only,2:Position control and feedback
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("MODE", 1, AP_FeetechSTS, mode, 0),

    // @Param: GCS_HZ
    // @DisplayName: STS angle telemetry rate
    // @Description: Maximum rate per slot for MAVLink NAMED_VALUE_FLOAT measured angles in degrees. Zero disables these messages.
    // @Range: 0 10
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("GCS_HZ", 2, AP_FeetechSTS, gcs_hz, 0),

    // @Group: 1_
    // @Path: AP_FeetechSTS_Servo.cpp
    AP_SUBGROUPINFO(config[0], "1_", 3, AP_FeetechSTS, ServoConfig),

    // @Group: 2_
    // @Path: AP_FeetechSTS_Servo.cpp
    AP_SUBGROUPINFO(config[1], "2_", 4, AP_FeetechSTS, ServoConfig),

    // @Group: 3_
    // @Path: AP_FeetechSTS_Servo.cpp
    AP_SUBGROUPINFO(config[2], "3_", 5, AP_FeetechSTS, ServoConfig),

    // @Group: 4_
    // @Path: AP_FeetechSTS_Servo.cpp
    AP_SUBGROUPINFO(config[3], "4_", 6, AP_FeetechSTS, ServoConfig),

    // @Group: 5_
    // @Path: AP_FeetechSTS_Servo.cpp
    AP_SUBGROUPINFO(config[4], "5_", 7, AP_FeetechSTS, ServoConfig),

    // @Group: 6_
    // @Path: AP_FeetechSTS_Servo.cpp
    AP_SUBGROUPINFO(config[5], "6_", 8, AP_FeetechSTS, ServoConfig),

    // @Group: 7_
    // @Path: AP_FeetechSTS_Servo.cpp
    AP_SUBGROUPINFO(config[6], "7_", 9, AP_FeetechSTS, ServoConfig),

    // @Group: 8_
    // @Path: AP_FeetechSTS_Servo.cpp
    AP_SUBGROUPINFO(config[7], "8_", 10, AP_FeetechSTS, ServoConfig),

    AP_GROUPEND
};

AP_FeetechSTS::AP_FeetechSTS()
{
    AP_Param::setup_object_defaults(this, var_info);
    for (auto &slot : config) {
        AP_Param::setup_object_defaults(&slot, ServoConfig::var_info);
    }
}

void AP_FeetechSTS::init()
{
    initialised = true;
    start_ms = AP_HAL::millis();
    active_mode = mode.get();
    if (active_mode != 1 && active_mode != 2) {
        return;
    }

    AP_SerialManager &manager = AP::serialmanager();
    const auto protocol = AP_SerialManager::SerialProtocol_FeetechSTS;
    const uint32_t baud = manager.find_baudrate(protocol, 0);
    if (baud == 0 || manager.have_serial(protocol, 1)) {
        return;
    }
    port = manager.find_serial(protocol, 0);
    if (port == nullptr) {
        return;
    }

    // FE-URT-2 switches the bus direction. The FC uses a normal two-wire UART.
    port->begin(baud, 128, 128);
    port->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);

    // Allow for a full sync write, a read request and its reply at 8N1.
    constexpr uint32_t MAX_BUS_BYTES = 8 + 3 * MAX_SERVOS + 8 + 8;
    cycle_us = MAX_BUS_BYTES * 10000000UL / baud + 500U;
    reply_timeout_us = cycle_us + 2500U;
}

const char *AP_FeetechSTS::config_error() const
{
    if (port == nullptr || !port->is_initialized()) {
        return "Check SERIAL protocol 52";
    }
    bool any_enabled = false;
    for (uint8_t i = 0; i < MAX_SERVOS; i++) {
        const ServoConfig &c = config[i];
        const int8_t ch = c.channel.get();
        if (ch == 0) {
            continue;
        }
        any_enabled = true;
        if (ch < 1 || ch > NUM_SERVO_CHANNELS || (ch > 16 && !SRV_Channels::have_32_channels())) {
            return "Invalid output channel";
        }
        if (c.id < 0 || c.id > 253 || c.pos_trim < 0 || c.pos_trim > 4095) {
            return "Invalid ID or trim";
        }
        for (uint8_t j = 0; j < i; j++) {
            if (config[j].channel > 0 && (config[j].id.get() == c.id.get() || config[j].channel.get() == ch)) {
                return "Duplicate ID or channel";
            }
        }
        if (active_mode == 1) {
            continue;
        }
        if (c.pos_min < 0 || c.pos_min >= c.pos_trim.get() || c.pos_max <= c.pos_trim.get() || c.pos_max > 4095) {
            return "Check MIN < TRIM < MAX";
        }
        const SRV_Channel *out = SRV_Channels::srv_channel(ch - 1);
        if (out == nullptr || !out->valid_function() || out->get_function() == SRV_Channel::k_none ||
            SRV_Channel::should_e_stop(out->get_function())) {
            return "Invalid servo function";
        }
        if (out->get_output_min() >= out->get_trim() || out->get_trim() >= out->get_output_max()) {
            return "Invalid SERVO PWM range";
        }
    }
    return any_enabled ? nullptr : "No configured channel";
}

void AP_FeetechSTS::report_health(const char *fts_error)
{
#if HAL_GCS_ENABLED
    // One missing poll only invalidates its sample. Report persistent loss.
    constexpr uint32_t FEEDBACK_TIMEOUT_MS = 1000;
    constexpr uint32_t WARNING_INTERVAL_MS = 5000;
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - start_ms < FEEDBACK_TIMEOUT_MS) {
        return;
    }

    if (mode.get() != active_mode) {
        fts_error = "Reboot after MODE change";
    } else if (active_mode != 1 && active_mode != 2) {
        fts_error = "Invalid MODE";
    }

    int16_t missing_id = -1;
    if (fts_error == nullptr) {
        for (uint8_t i = 0; i < MAX_SERVOS; i++) {
            const ServoState &s = servos[i];
            if (config[i].channel > 0 && (s.feedback_id != config[i].id.get() ||
                                         now_ms - s.last_feedback_ms >= FEEDBACK_TIMEOUT_MS)) {
                missing_id = config[i].id.get();
                break;
            }
        }
    }

    const bool failed = fts_error != nullptr || missing_id >= 0;
    if (failed == unhealthy && (!failed || now_ms - last_warning_ms < WARNING_INTERVAL_MS)) {
        return;
    }

    // Send a telemetry-only STATUSTEXT. The normal text helper also writes
    // MSG to DataFlash, where this driver only needs servo position samples.
    mavlink_statustext_t msg {};
    msg.severity = failed ? MAV_SEVERITY_WARNING : MAV_SEVERITY_INFO;
    if (fts_error != nullptr) {
        hal.util->snprintf(msg.text, sizeof(msg.text), "FTS unhealthy: %s", fts_error);
    } else if (missing_id >= 0) {
        hal.util->snprintf(msg.text, sizeof(msg.text), "FTS unhealthy: ID %d no feedback", int(missing_id));
    } else {
        memcpy(msg.text, "FTS healthy", sizeof("FTS healthy"));
    }
    gcs().send_to_active_channels(MAVLINK_MSG_ID_STATUSTEXT, reinterpret_cast<const char *>(&msg));
    unhealthy = failed;
    last_warning_ms = now_ms;
#endif
}

uint8_t AP_FeetechSTS::checksum(const uint8_t *data, uint8_t length)
{
    return static_cast<uint8_t>(~crc_sum_of_bytes(data, length));
}

bool AP_FeetechSTS::request_position(uint8_t id)
{
    if (port == nullptr || pending_id != 0xFF) {
        return false;
    }

    uint8_t packet[8] = {
        0xFF, 0xFF,  // Header
        id,          // Servo ID
        0x04,        // Length
        0x02,        // Read instruction
        0x38,        // Present position address
        0x02,        // Read two bytes
        0x00         // Checksum
    };

    packet[7] = checksum(&packet[2], 5);

    if (port->txspace() < sizeof(packet)) {
        return false;
    }

    if (port->write(packet, sizeof(packet)) != sizeof(packet)) {
        return false;
    }

    pktbuf_ofs = 0;
    pending_id = id;
    last_request_us = AP_HAL::micros();

    return true;
}

void AP_FeetechSTS::read_bytes()
{
    // Bound receive work per scheduler tick, including on a noisy bus.
    uint32_t n = MIN(port->available(), 128U);
    while (n-- > 0) {
        uint8_t b;
        if (!port->read(b)) {
            break;
        }
        if (pending_id == 0xFF) {
            continue;
        }

        pktbuf[pktbuf_ofs++] = b;
        if (pktbuf_ofs < sizeof(pktbuf)) {
            continue;
        }

        if (pktbuf[0] == 0xFF && pktbuf[1] == 0xFF &&
            pktbuf[3] == 0x04 && checksum(&pktbuf[2], 5) == pktbuf[7]) {
            process_packet(pktbuf, sizeof(pktbuf));
            pktbuf_ofs = 0;
        } else {
            // Retain any partial header across scheduler calls.
            memmove(pktbuf, pktbuf + 1, sizeof(pktbuf) - 1);
            pktbuf_ofs = sizeof(pktbuf) - 1;
        }
    }

    if (pending_id != 0xFF && AP_HAL::micros() - last_request_us >= reply_timeout_us) {
        servos[pending_index].valid = false;
        // Preserve the transmitted target without reusing a stale measurement.
        if (sent_targets && config[pending_index].id.get() == pending_id) {
            publish_feedback(pending_index);
        }
        pending_id = 0xFF;
        pktbuf_ofs = 0;
    }
}

void AP_FeetechSTS::process_packet(const uint8_t *pkt, uint8_t length)
{
    // A locally echoed read instruction has status byte 0x02, not 0x00.
    if (length != 8 || pkt[2] != pending_id || pkt[4] != 0) {
        return;
    }
    const ServoConfig &c = config[pending_index];
    const uint16_t position = le16toh_ptr(&pkt[5]);
    if (c.id.get() != pending_id || c.channel <= 0 || c.channel > NUM_SERVO_CHANNELS ||
        position > 4095) {
        return;
    }

    ServoState &s = servos[pending_index];
    s.actual_position = position;
    s.last_feedback_ms = AP_HAL::millis();
    s.feedback_id = pending_id;
    s.valid = true;
    pending_id = 0xFF;
    publish_feedback(pending_index);
}

bool AP_FeetechSTS::sync_write_position()
{
    // Keep the bus free while waiting for a read response
    if (port == nullptr || pending_id != 0xFF) {
        return false;
    }

    uint8_t packet[8 + 3 * MAX_SERVOS] = {
        0xFF, 0xFF, 0xFE, 0x00,  // Header, broadcast ID, length
        0x83, 0x2A, 0x02         // Sync write, goal position, two bytes
    };

    uint8_t count = 0;

    for (uint8_t i = 0; i < MAX_SERVOS; i++) {

        // Skip disabled channels
        if (config[i].channel.get() <= 0) {
            continue;
        }

        const int16_t id = config[i].id.get();
        const ServoState &s = servos[i];

        // Do not send a partial group when any enabled output is inhibited.
        if (!s.target_valid) {
            return false;
        }

        // Append the ID and the little-endian position
        uint8_t *entry = &packet[7 + 3 * count];

        entry[0] = static_cast<uint8_t>(id);
        put_le16_ptr(&entry[1], s.target_position);

        count++;
    }

    // No active servos
    if (count == 0) {
        return false;
    }

    // Calculate packet length and checksum
    const uint8_t size = 8 + 3 * count;

    packet[3] = size - 4;
    packet[size - 1] = checksum(&packet[2], size - 3);

    // Check available TX space and transmit the packet
    if (port->txspace() < size ||
        port->write(packet, size) != size) {
        return false;
    }

    last_send_us = AP_HAL::micros();

    return true;
}

void AP_FeetechSTS::update_servo_output()
{
    const bool safety_on = hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED;
    const auto *board = AP_BoardConfig::get_singleton();
    const uint32_t safety_mask = board != nullptr ? board->get_safety_mask() : 0;

    for (uint8_t i = 0; i < MAX_SERVOS; i++) {
        const ServoConfig &c = config[i];
        ServoState &s = servos[i];
        s.target_valid = false;
        if (c.channel <= 0) {
            continue;
        }

        const uint8_t channel = c.channel.get() - 1;
        if (safety_on && (safety_mask & (1UL << channel)) == 0) {
            continue;
        }
        const SRV_Channel *out = SRV_Channels::srv_channel(channel);
        if (out == nullptr || out->get_output_pwm() == 0) {
            continue;
        }

        // The final PWM already includes mixing, reversal and output limits.
        // Interpolate separately around trim to preserve asymmetric travel.
        const uint16_t pwm = out->get_output_pwm();
        const uint16_t trim = out->get_trim();
        const bool upper = pwm >= trim;
        const uint16_t low = upper ? trim : out->get_output_min();
        const uint16_t high = upper ? out->get_output_max() : trim;
        const uint16_t start = upper ? c.pos_trim.get() : c.pos_min.get();
        const uint16_t end = upper ? c.pos_max.get() : c.pos_trim.get();
        if (high <= low || end <= start) {
            continue;
        }
        const uint32_t span = high - low;
        const uint32_t offset = constrain_int32(pwm, low, high) - low;
        s.target_position = start + (offset * (end - start) + span / 2) / span;
        s.target_valid = true;
    }
}

void AP_FeetechSTS::publish_feedback(uint8_t index)
{
#if AP_SERVO_TELEM_ENABLED || HAL_GCS_ENABLED
    const ServoConfig &c = config[index];
    ServoState &s = servos[index];
    constexpr float DEG_PER_COUNT = 360.0f / 4096.0f;
    if (c.channel <= 0 || c.channel > NUM_SERVO_CHANNELS) {
        return;
    }
    const float angle = s.valid ? (int32_t(s.actual_position) - c.pos_trim.get()) * DEG_PER_COUNT : NaNf;

#if AP_SERVO_TELEM_ENABLED
    AP_Servo_Telem *telem = AP_Servo_Telem::get_singleton();
    if (telem != nullptr) {
        AP_Servo_Telem::TelemetryData data {};
        data.present_types = AP_Servo_Telem::TelemetryData::MEASURED_POSITION;
        data.measured_position = angle;
        if (active_mode == 2) {
            // The telemetry frontend retains previous fields. Do not log a stale command.
            data.present_types |= AP_Servo_Telem::TelemetryData::COMMANDED_POSITION;
            data.command_position = sent_targets ? (int32_t(s.target_position) - c.pos_trim.get()) * DEG_PER_COUNT : NaNf;
        }
        telem->update_telem_data(c.channel.get() - 1, data);
    }
#endif

#if HAL_GCS_ENABLED
    const int8_t hz = gcs_hz.get();
    const uint32_t now_ms = AP_HAL::millis();
    if (s.valid && hz > 0 && hz <= 10 && now_ms - s.last_gcs_ms >= 1000U / uint8_t(hz)) {
        char name[] = "FTS1_DEG";
        name[3] = '1' + index;
        gcs().send_named_float(name, angle);
        s.last_gcs_ms = now_ms;
    }
#endif
#endif // AP_SERVO_TELEM_ENABLED || HAL_GCS_ENABLED
}

void AP_FeetechSTS::update()
{
    if (!initialised) {
        init();
    }
    if (active_mode == 0 && mode.get() == 0) {
        return;
    }

    // Service buffered replies before applying the transmit time limit.
    if (port != nullptr) {
        read_bytes();
    }
    const char *fts_error = config_error();
    report_health(fts_error);
    if (fts_error != nullptr) {
        return;
    }
    const uint32_t now = AP_HAL::micros();
    if (pending_id != 0xFF || now - last_send_us < cycle_us ||
        now - last_request_us < cycle_us || port->tx_pending()) {
        return;
    }

    // A broadcast write has no reply. Queue one unicast read after it.
    // This keeps position outputs at the Plane loop rate even at 50 Hz.
    sent_targets = false;
    if (active_mode == 2) {
        update_servo_output();
        sent_targets = sync_write_position();
    }
    for (uint8_t n = 0; n < MAX_SERVOS; n++) {
        const uint8_t i = (next_request_index + n) % MAX_SERVOS;
        if (config[i].channel > 0) {
            if (request_position(config[i].id.get())) {
                pending_index = i;
                next_request_index = (i + 1) % MAX_SERVOS;
            }
            break;
        }
    }
}

#endif // AP_FEETECHSTS_ENABLED
