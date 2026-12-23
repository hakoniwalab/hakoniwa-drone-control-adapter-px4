#pragma once

#include <cstdint>

// Stand-in for the uORB message PX4 generates from msg/FailsafeFlags.msg (same fields, same order).
// test/px4_message_stand_in_test.py compares it with the .msg file.
struct failsafe_flags_s {
    std::uint64_t timestamp{};
    std::uint32_t mode_req_angular_velocity{};
    std::uint32_t mode_req_attitude{};
    std::uint32_t mode_req_local_alt{};
    std::uint32_t mode_req_local_position{};
    std::uint32_t mode_req_local_position_relaxed{};
    std::uint32_t mode_req_global_position{};
    std::uint32_t mode_req_global_position_relaxed{};
    std::uint32_t mode_req_mission{};
    std::uint32_t mode_req_offboard_signal{};
    std::uint32_t mode_req_home_position{};
    std::uint32_t mode_req_wind_and_flight_time_compliance{};
    std::uint32_t mode_req_prevent_arming{};
    std::uint32_t mode_req_manual_control{};
    std::uint32_t mode_req_other{};
    bool angular_velocity_invalid{};
    bool attitude_invalid{};
    bool local_altitude_invalid{};
    bool local_position_invalid{};
    bool local_position_invalid_relaxed{};
    bool local_velocity_invalid{};
    bool global_position_invalid{};
    bool global_position_invalid_relaxed{};
    bool auto_mission_missing{};
    bool offboard_control_signal_lost{};
    bool home_position_invalid{};
    bool manual_control_signal_lost{};
    bool gcs_connection_lost{};
    std::uint8_t battery_warning{};
    bool battery_low_remaining_time{};
    bool battery_unhealthy{};
    bool fd_critical_failure{};
    bool fd_esc_arming_failure{};
    bool fd_imbalanced_prop{};
    bool fd_motor_failure{};
    bool fd_alt_loss{};
    bool geofence_breached{};
    bool mission_failure{};
    bool vtol_fixed_wing_system_failure{};
    bool wind_limit_exceeded{};
    bool flight_time_limit_exceeded{};
    bool position_accuracy_low{};
    bool navigator_failure{};
    bool parachute_unhealthy{};
    bool remote_id_unhealthy{};
};
