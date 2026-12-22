#include "AP_FeetechSTS.h"

#if AP_FEETECHSTS_ENABLED

const AP_Param::GroupInfo AP_FeetechSTS::ServoConfig::var_info[] = {
    // @Param: ID
    // @DisplayName: STS servo ID
    // @Description: Unique bus address. Set this to the existing servo ID. The driver never reprograms IDs.
    // @Range: 0 253
    // @User: Advanced
    AP_GROUPINFO("ID", 1, ServoConfig, id, 1),

    // @Param: CH
    // @DisplayName: STS source channel
    // @Description: One-based SERVO output mirrored to this slot. Zero disables the slot. Use a different channel for each slot.
    // @Range: 0 32
    // @User: Advanced
    AP_GROUPINFO("CH", 2, ServoConfig, channel, 0),

    // @Param: MIN
    // @DisplayName: STS minimum position
    // @Description: Single-turn encoder count at the minimum PWM output. Must be below TRIM for position control.
    // @Range: 0 4095
    // @User: Advanced
    AP_GROUPINFO("MIN", 3, ServoConfig, pos_min, 2048),

    // @Param: TRIM
    // @DisplayName: STS neutral position
    // @Description: Encoder count at the channel trim. This is the reference for measured and commanded angles.
    // @Range: 0 4095
    // @User: Advanced
    AP_GROUPINFO("TRIM", 4, ServoConfig, pos_trim, 2048),

    // @Param: MAX
    // @DisplayName: STS maximum position
    // @Description: Single-turn encoder count at the maximum PWM output. Must be above TRIM for position control.
    // @Range: 0 4095
    // @User: Advanced
    AP_GROUPINFO("MAX", 5, ServoConfig, pos_max, 2048),

    AP_GROUPEND
};

#endif // AP_FEETECHSTS_ENABLED
