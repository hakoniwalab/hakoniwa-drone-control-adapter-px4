#pragma once

#include <cstdint>

// Only the constants PX4's failsafe code uses, from msg/versioned/BatteryStatus.msg.
// test/px4_message_stand_in_test.py compares them with the .msg file.
struct battery_status_s {
    static constexpr std::uint8_t WARNING_NONE = 0;
    static constexpr std::uint8_t WARNING_LOW = 1;
    static constexpr std::uint8_t WARNING_CRITICAL = 2;
    static constexpr std::uint8_t WARNING_EMERGENCY = 3;
    static constexpr std::uint8_t WARNING_FAILED = 4;
};
