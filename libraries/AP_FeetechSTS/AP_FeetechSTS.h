#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_FEETECHSTS_ENABLED
#define AP_FEETECHSTS_ENABLED (CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif

#if AP_FEETECHSTS_ENABLED
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>

class AP_FeetechSTS {
public:
    AP_FeetechSTS();

    // Do not allow copies
    CLASS_NO_COPY(AP_FeetechSTS);

    // ArduPilot parameter table
    static const struct AP_Param::GroupInfo var_info[];

    // Periodic driver update
    void update();

private:
    // Maximum number of supported servos
    static constexpr uint8_t MAX_SERVOS = 8;

    // UART management
    AP_HAL::UARTDriver *port = nullptr;
    bool initialised = false;
    AP_Int8 mode;
    int8_t active_mode = 0;
    AP_Int8 gcs_hz;
    uint32_t reply_timeout_us = 0;
    uint32_t cycle_us = 0;

    void init();

    // Individual servo configuration
    struct ServoConfig {
        AP_Int16 id;
        AP_Int8 channel;

        AP_Int16 pos_min;
        AP_Int16 pos_trim;
        AP_Int16 pos_max;

        static const struct AP_Param::GroupInfo var_info[];
    };

    ServoConfig config[MAX_SERVOS];

    // Servo runtime state
    struct ServoState {
        uint16_t target_position = 0;
        uint16_t actual_position = 0;

        uint32_t last_feedback_ms = 0;

        bool target_valid = false;
        bool valid = false;
        uint32_t last_gcs_ms = 0;
        int16_t feedback_id = -1;
    };

    ServoState servos[MAX_SERVOS];

    // Packet checksum calculation
    uint8_t checksum(const uint8_t *data, uint8_t length);

    // Command transmission
    bool sync_write_position();
    bool request_position(uint8_t id);

    // Receive buffer and packet processing
    uint8_t pktbuf[8] {};
    uint8_t pktbuf_ofs = 0;

    void read_bytes();
    void process_packet(const uint8_t *pkt, uint8_t length);

    // Map ArduPilot servo outputs to target positions
    void update_servo_output();
    const char *config_error() const;
    void publish_feedback(uint8_t index);

    // Health is advisory and independent of the arming checks.
    void report_health(const char *fts_error);
    uint32_t start_ms = 0;
    uint32_t last_warning_ms = 0;
    bool unhealthy = false;

    // Communication timing and request scheduling
    uint32_t last_send_us = 0;
    uint32_t last_request_us = 0;

    uint8_t next_request_index = 0;
    uint8_t pending_id = 0xFF;
    uint8_t pending_index = 0;
    bool sent_targets = false;
};

#endif // AP_FEETECHSTS_ENABLED
