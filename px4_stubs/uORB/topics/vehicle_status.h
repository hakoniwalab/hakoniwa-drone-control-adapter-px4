#pragma once

#include <cstdint>

// Only the constants PX4's failsafe code uses, from msg/versioned/VehicleStatus.msg.
// test/px4_message_stand_in_test.py compares them with the .msg file.
struct vehicle_status_s {
    static constexpr std::uint8_t NAVIGATION_STATE_MANUAL = 0;
    static constexpr std::uint8_t NAVIGATION_STATE_ALTCTL = 1;
    static constexpr std::uint8_t NAVIGATION_STATE_POSCTL = 2;
    static constexpr std::uint8_t NAVIGATION_STATE_AUTO_MISSION = 3;
    static constexpr std::uint8_t NAVIGATION_STATE_AUTO_LOITER = 4;
    static constexpr std::uint8_t NAVIGATION_STATE_AUTO_RTL = 5;
    static constexpr std::uint8_t NAVIGATION_STATE_POSITION_SLOW = 6;
    static constexpr std::uint8_t NAVIGATION_STATE_FREE5 = 7;
    static constexpr std::uint8_t NAVIGATION_STATE_ALTITUDE_CRUISE = 8;
    static constexpr std::uint8_t NAVIGATION_STATE_FREE3 = 9;
    static constexpr std::uint8_t NAVIGATION_STATE_ACRO = 10;
    static constexpr std::uint8_t NAVIGATION_STATE_FREE2 = 11;
    static constexpr std::uint8_t NAVIGATION_STATE_DESCEND = 12;
    static constexpr std::uint8_t NAVIGATION_STATE_TERMINATION = 13;
    static constexpr std::uint8_t NAVIGATION_STATE_OFFBOARD = 14;
    static constexpr std::uint8_t NAVIGATION_STATE_STAB = 15;
    static constexpr std::uint8_t NAVIGATION_STATE_FREE1 = 16;
    static constexpr std::uint8_t NAVIGATION_STATE_AUTO_TAKEOFF = 17;
    static constexpr std::uint8_t NAVIGATION_STATE_AUTO_LAND = 18;
    static constexpr std::uint8_t NAVIGATION_STATE_AUTO_FOLLOW_TARGET = 19;
    static constexpr std::uint8_t NAVIGATION_STATE_AUTO_PRECLAND = 20;
    static constexpr std::uint8_t NAVIGATION_STATE_ORBIT = 21;
    static constexpr std::uint8_t NAVIGATION_STATE_AUTO_VTOL_TAKEOFF = 22;
    static constexpr std::uint8_t NAVIGATION_STATE_EXTERNAL1 = 23;
    static constexpr std::uint8_t NAVIGATION_STATE_EXTERNAL2 = 24;
    static constexpr std::uint8_t NAVIGATION_STATE_EXTERNAL3 = 25;
    static constexpr std::uint8_t NAVIGATION_STATE_EXTERNAL4 = 26;
    static constexpr std::uint8_t NAVIGATION_STATE_EXTERNAL5 = 27;
    static constexpr std::uint8_t NAVIGATION_STATE_EXTERNAL6 = 28;
    static constexpr std::uint8_t NAVIGATION_STATE_EXTERNAL7 = 29;
    static constexpr std::uint8_t NAVIGATION_STATE_EXTERNAL8 = 30;
    static constexpr std::uint8_t NAVIGATION_STATE_MAX = 31;
    static constexpr std::uint8_t VEHICLE_TYPE_UNSPECIFIED = 0;
    static constexpr std::uint8_t VEHICLE_TYPE_ROTARY_WING = 1;
    static constexpr std::uint8_t VEHICLE_TYPE_FIXED_WING = 2;
    static constexpr std::uint8_t VEHICLE_TYPE_ROVER = 3;
};
