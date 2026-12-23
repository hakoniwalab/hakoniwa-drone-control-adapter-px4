#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>

#include "hakoniwa/drone/control_adapter/flight_supervisor.hpp"
#include "hakoniwa/drone/control_adapter/px4_estimator_reset.hpp"

namespace hakoniwa::drone::control_adapter {

// PX4's parameters of the flight supervisor; PX4's defaults. In the PX4 controller config they are
// optional and have PX4's names. The other failsafe parameters stay at PX4's defaults: their inputs
// (battery, geofence, wind, ground station...) do not exist here.
struct Px4FlightSupervisorConfig {
    int manual_control_loss_action{2};           // NAV_RCL_ACT (0 off, 1 hold, 2 return, 3 land, 5 terminate, 6 disarm)
    int manual_control_loss_exceptions{0};       // COM_RCL_EXCEPT (bits: 0 mission, 1 hold and auto modes, 2 offboard)
    double manual_control_loss_timeout_sec{0.5}; // COM_RC_LOSS_T
    double failsafe_action_delay_sec{5.0};       // COM_FAIL_ACT_T: hold this long before the action
    double position_error_limit_m{5.0};          // COM_POS_FS_EPH (below 0: no limit)
    double spoolup_sec{1.0};                     // COM_SPOOLUP_TIME
    int flight_termination_breaker{121212};      // CBRK_FLIGHTTERM (121212: an excessive tilt only warns)
    int imbalanced_prop_threshold{30};          // FD_IMB_PROP_THR (0: not checked)
    int imu_integration_rate_hz{200};           // IMU_INTEG_RATE
    double max_roll_deg{60.0};                   // FD_FAIL_R (0: not checked)
    double max_pitch_deg{60.0};                  // FD_FAIL_P (0: not checked)
    double max_roll_time_sec{0.3};               // FD_FAIL_R_TTRI
    double max_pitch_time_sec{0.3};              // FD_FAIL_P_TTRI
    int actuator_failure_enabled{0};            // FD_ACT_EN
    float motor_current_per_thrust{35.0f};       // MOTFAIL_C2T, A at full thrust
    float motor_failure_time_sec{1.0f};          // MOTFAIL_TIME
    float motor_current_low_offset_a{10.0f};     // MOTFAIL_LOW_OFF
    float motor_current_high_offset_a{10.0f};    // MOTFAIL_HIGH_OFF
    int actuator_failure_action{0};             // COM_ACT_FAIL_ACT (warn, hold, land, return, terminate)
    double waypoint_yaw_acceptance_m{2.0};      // NAV_ACC_RAD for the navigator triplet
};

// What PX4's estimator publishes, beyond EkfEstimatedState.
struct Px4EstimatorStatus {
    std::uint64_t imu_time_usec{0};  // the last IMU sample the estimator took (0: none)
    bool attitude_valid{false};
    bool horizontal_position_valid{false};
    bool altitude_valid{false};
    bool global_position_published{false};
    bool global_position_valid{false};
    double horizontal_position_error_m{std::numeric_limits<double>::infinity()};  // eph
    Px4EstimatorReset reset{};
    std::optional<double> distance_to_ground_m{};  // valid PX4 terrain estimate (dist_bottom)
};

/**
 * PX4's Commander as the flight supervisor: PX4's own failsafe state machine (commander/failsafe,
 * unmodified) decides; this class builds its input flags as Commander's health checks do.
 *
 * - RequestedFlightMode::Automatic is PX4's AUTO_LOITER, the mode a reposition command flies in;
 *   ManualPosition is POSCTL.
 * - The state machine runs every 10 ms and the flags are renewed every 100 ms, as in Commander. A
 *   call in between returns the last decision.
 * - PX4 takes no action on the estimator's innovation test ratios in flight:
 *   FlightModeReason::EstimateInconsistent is never returned.
 * - With FD_IMB_PROP_THR, VehicleIMU and FailureDetector check accelerometer vibration and warn
 *   of an imbalanced propeller.
 * - With FD_ACT_EN, EscChecks::checkMotorStatus checks current. ESC timeouts, error
 *   bits and ESC arming status are outside this implementation.
 * - Not reproduced: the pilot taking over with the sticks, and PX4's Disarm action, which is returned
 *   as Terminate (native_mode "DISARM").
 */
class Px4FlightSupervisor final : public IFlightSupervisor {
public:
    // Returns the estimator's status now. Called inside update(); usually
    // [&ekf] { return ekf.get_estimator_status(); }, and the EKF must outlive the supervisor.
    using EstimatorStatusSource = std::function<Px4EstimatorStatus()>;

    // Throws std::invalid_argument for a missing source or an invalid parameter.
    Px4FlightSupervisor(const Px4FlightSupervisorConfig& config, EstimatorStatusSource estimator_status);
    ~Px4FlightSupervisor() override;

    Px4FlightSupervisor(const Px4FlightSupervisor&) = delete;
    Px4FlightSupervisor& operator=(const Px4FlightSupervisor&) = delete;

    void reset() override;

    // Throws std::invalid_argument for backwards time, non-increasing accelerometer sample times,
    // or FD_ACT_EN without valid motor current.
    FlightSupervisorOutput update(const FlightSupervisorInput& input) override;

private:
    struct State;

    Px4FlightSupervisorConfig config_;
    EstimatorStatusSource estimator_status_;
    std::unique_ptr<State> state_;
};

}  // namespace hakoniwa::drone::control_adapter
