#include "hakoniwa/drone/control_adapter/px4_flight_supervisor.hpp"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

#include <lib/hysteresis/hysteresis.h>
#include <mathlib/mathlib.h>
#include <mathlib/math/WelfordMeanVector.hpp>
#include <mathlib/math/filter/AlphaFilter.hpp>
#include <matrix/math.hpp>
#include <modules/commander/ModeUtil/mode_requirements.hpp>
#include <modules/commander/failsafe/failsafe.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/vehicle_status.h>

namespace hakoniwa::drone::control_adapter {

namespace {

using vs = vehicle_status_s;

constexpr hrt_abstime kFailsafeInterval = 10_ms;   // Commander::COMMANDER_MONITORING_INTERVAL
constexpr hrt_abstime kFlagsInterval = 100_ms;     // Commander::run, _last_health_and_arming_check
constexpr hrt_abstime kEstimateTimeout = 1_s;      // EstimatorChecks: attitude, position, angular velocity
constexpr hrt_abstime kPositionProbation = 1_s;    // EstimatorChecks::checkPosVelValidity
constexpr std::size_t kMaxEscCount = 12;           // EscStatus::CONNECTED_ESC_MAX

hrt_abstime to_usec(double seconds)
{
    return static_cast<hrt_abstime>(seconds * 1e6);
}

void require(bool condition, const std::string& message)
{
    if (!condition) {
        throw std::invalid_argument("PX4 flight supervisor: " + message);
    }
}

void validate(const Px4FlightSupervisorConfig& config)
{
    const int action = config.manual_control_loss_action;
    // PX4 flies on without an action for a value it does not know.
    require((action >= 0 && action <= 3) || action == 5 || action == 6, "NAV_RCL_ACT must be 0, 1, 2, 3, 5 or 6");
    const auto not_negative = [](double value, const char* name) {
        require(std::isfinite(value) && value >= 0.0, std::string(name) + " must be 0 or more");
    };
    not_negative(config.manual_control_loss_timeout_sec, "COM_RC_LOSS_T");
    not_negative(config.failsafe_action_delay_sec, "COM_FAIL_ACT_T");
    not_negative(config.spoolup_sec, "COM_SPOOLUP_TIME");
    require(config.imbalanced_prop_threshold >= 0, "FD_IMB_PROP_THR must be 0 or more");
    require(config.imu_integration_rate_hz > 0, "IMU_INTEG_RATE must be positive");
    not_negative(config.max_roll_deg, "FD_FAIL_R");
    not_negative(config.max_pitch_deg, "FD_FAIL_P");
    not_negative(config.max_roll_time_sec, "FD_FAIL_R_TTRI");
    not_negative(config.max_pitch_time_sec, "FD_FAIL_P_TTRI");
    require(std::isfinite(config.position_error_limit_m), "COM_POS_FS_EPH must be a number");
    require(config.actuator_failure_enabled == 0 || config.actuator_failure_enabled == 1,
        "FD_ACT_EN must be 0 or 1");
    require(config.actuator_failure_action >= 0 && config.actuator_failure_action <= 4,
        "COM_ACT_FAIL_ACT must be between 0 and 4");
    require(config.motor_current_per_thrust >= 0.0f && config.motor_current_per_thrust <= 50.0f,
        "MOTFAIL_C2T must be between 0 and 50 A");
    require(config.motor_failure_time_sec >= 0.01f && config.motor_failure_time_sec <= 10.0f,
        "MOTFAIL_TIME must be between 0.01 and 10 s");
    require(config.motor_current_low_offset_a >= 0.0f && config.motor_current_low_offset_a <= 30.0f,
        "MOTFAIL_LOW_OFF must be between 0 and 30 A");
    require(config.motor_current_high_offset_a >= 0.0f && config.motor_current_high_offset_a <= 30.0f,
        "MOTFAIL_HIGH_OFF must be between 0 and 30 A");
}

// The parameters Failsafe reads, PX4's defaults except the configured ones.
void stage_failsafe_params(const Px4FlightSupervisorConfig& config)
{
    namespace p = px4::params;
    using px4_stub::stage_param;
    stage_param(p::NAV_DLL_ACT, 0);
    stage_param(p::NAV_RCL_ACT, config.manual_control_loss_action);
    stage_param(p::COM_RCL_EXCEPT, config.manual_control_loss_exceptions);
    stage_param(p::COM_DLL_EXCEPT, 0);
    stage_param(p::COM_RC_IN_MODE, 3);
    stage_param(p::GF_ACTION, 2);
    stage_param(p::COM_SPOOLUP_TIME, config.spoolup_sec);
    stage_param(p::CBRK_FLIGHTTERM, config.flight_termination_breaker);
    stage_param(p::COM_ACT_FAIL_ACT, config.actuator_failure_action);
    stage_param(p::COM_LOW_BAT_ACT, 0);
    stage_param(p::COM_OBL_RC_ACT, 0);
    stage_param(p::COM_QC_ACT, 0);
    stage_param(p::COM_WIND_MAX_ACT, 0);
    stage_param(p::COM_FLTT_LOW_ACT, 0);
    stage_param(p::COM_POS_LOW_ACT, 3);
    stage_param(p::COM_ARM_ODID, 0);
    stage_param(p::COM_FAIL_ACT_T, config.failsafe_action_delay_sec);
}

// PX4's failsafe, which also keeps the cause it selected (PX4 only sends it to the ground station).
class FailsafeWithCause final : public ::Failsafe {
public:
    FailsafeWithCause() : ::Failsafe(nullptr) {}
    Cause cause() const { return cause_; }

protected:
    void getSelectedAction(const FailsafeBase::State& state, const failsafe_flags_s& status_flags,
                           bool user_intended_mode_updated, bool rc_sticks_takeover_request,
                           SelectedActionState& returned_state) const override
    {
        ::Failsafe::getSelectedAction(state, status_flags, user_intended_mode_updated,
                                      rc_sticks_takeover_request, returned_state);
        cause_ = returned_state.cause;
    }

private:
    mutable Cause cause_{Cause::Generic};
};

std::uint8_t to_nav_state(RequestedFlightMode mode)
{
    switch (mode) {
    case RequestedFlightMode::Automatic: return vs::NAVIGATION_STATE_AUTO_LOITER;
    case RequestedFlightMode::ManualPosition: return vs::NAVIGATION_STATE_POSCTL;
    }
    throw std::invalid_argument("PX4 flight supervisor: unknown requested flight mode");
}

ActiveFlightMode to_active_mode(FailsafeBase::Action action)
{
    using Action = FailsafeBase::Action;
    switch (action) {
    case Action::None:
    case Action::Warn: return ActiveFlightMode::Normal;
    case Action::FallbackAltCtrl:
    case Action::FallbackStab: return ActiveFlightMode::ManualFallback;
    case Action::Hold: return ActiveFlightMode::Hold;
    case Action::RTL: return ActiveFlightMode::ReturnHome;
    case Action::Land: return ActiveFlightMode::Land;
    case Action::Descend: return ActiveFlightMode::Descend;
    case Action::Disarm:
    case Action::Terminate: return ActiveFlightMode::Terminate;
    case Action::FallbackPosCtrl:  // only for a lost offboard signal, which is never requested here
    case Action::Count: break;
    }
    throw std::logic_error("PX4 flight supervisor: unexpected failsafe action");
}

const char* native_mode_name(FailsafeBase::Action action, std::uint8_t requested_nav_state)
{
    if (action == FailsafeBase::Action::Terminate) {
        return "TERMINATION";
    }
    if (action == FailsafeBase::Action::Disarm) {
        return "DISARM";
    }
    switch (FailsafeBase::modeFromAction(action, requested_nav_state)) {
    case vs::NAVIGATION_STATE_AUTO_LOITER: return "AUTO_LOITER";
    case vs::NAVIGATION_STATE_AUTO_RTL: return "AUTO_RTL";
    case vs::NAVIGATION_STATE_AUTO_LAND: return "AUTO_LAND";
    case vs::NAVIGATION_STATE_DESCEND: return "DESCEND";
    case vs::NAVIGATION_STATE_POSCTL: return "POSCTL";
    case vs::NAVIGATION_STATE_ALTCTL: return "ALTCTL";
    case vs::NAVIGATION_STATE_STAB: return "STAB";
    default: return "UNKNOWN";
    }
}

// EstimatorChecks::checkPosVelValidity: an invalid position is valid again only after it was good for
// 1 s; a valid one may exceed the limit 2.5 times.
struct PositionValidity {
    bool valid{false};
    hrt_abstime last_fail_time{0};

    void update(hrt_abstime now, bool data_valid, double error_m, double limit_m, hrt_abstime data_time)
    {
        const bool stale = data_time == 0 || now > data_time + kEstimateTimeout;
        const float limit = static_cast<float>(limit_m) * (valid ? 2.5f : 1.0f);
        if (data_valid && !stale && static_cast<float>(error_m) < limit) {
            valid = valid || now > last_fail_time + kPositionProbation;
        }
        else {
            valid = false;
            last_fail_time = now;
        }
    }
};

struct MotorCurrentCheck {
    bool reported_current{false};
    systemlib::Hysteresis undercurrent{false};
    systemlib::Hysteresis overcurrent{false};
};

}  // namespace

struct Px4FlightSupervisor::State {
    FailsafeWithCause failsafe;
    failsafe_flags_s flags{};
    systemlib::Hysteresis roll_failure{false};
    systemlib::Hysteresis pitch_failure{false};
    bool tilt_changed{false};
    std::array<MotorCurrentCheck, kMaxEscCount> motor_checks{};

    // VehicleIMU publishes the latest accelerometer covariance at its output cadence.
    math::WelfordMeanVector<float, 3> accel_mean;
    std::optional<hrt_abstime> last_accel_sample_time;
    hrt_abstime last_imu_output_time{0};
    hrt_abstime last_imu_status_time{0};
    bool accel_clipped{false};
    struct ImuStatus {
        hrt_abstime timestamp;
        matrix::Vector3f var_accel;
    };
    std::optional<ImuStatus> pending_imu_status;
    hrt_abstime previous_imu_status_time{0};
    AlphaFilter<float> imbalanced_prop_lpf;
    bool imbalanced_prop{false};
    bool imbalance_changed{false};

    PositionValidity local_position;
    PositionValidity local_position_relaxed;
    PositionValidity global_position;
    PositionValidity global_position_relaxed;
    hrt_abstime attitude_time{0};  // the last attitude PX4 would have published
    matrix::Quatf attitude{};
    hrt_abstime manual_control_time{0};
    bool manual_control_seen{false};
    bool home_set{false};

    bool started{false};
    hrt_abstime last_call{0};
    hrt_abstime last_failsafe_update{0};
    hrt_abstime last_flags_update{0};
    bool armed{false};
    FailsafeBase::Action action{FailsafeBase::Action::None};
    FlightSupervisorOutput output{};

    State()
    {
        mode_util::getModeRequirements(vs::VEHICLE_TYPE_ROTARY_WING, flags);
        // HealthAndArmingChecks' constructor; the mission and the offboard signal do not exist here.
        flags.angular_velocity_invalid = true;
        flags.attitude_invalid = true;
        flags.local_altitude_invalid = true;
        flags.local_position_invalid = true;
        flags.local_position_invalid_relaxed = true;
        flags.local_velocity_invalid = true;
        flags.global_position_invalid = true;
        flags.global_position_invalid_relaxed = true;
        flags.auto_mission_missing = true;
        flags.offboard_control_signal_lost = true;
        flags.home_position_invalid = true;
        flags.manual_control_signal_lost = true;
    }

    // FailureDetector::updateAttitudeStatus. Keep changes pending until the health check.
    void update_tilt(const Px4FlightSupervisorConfig& config, const FlightSupervisorInput& input)
    {
        const bool before = tilt_failure();
        if (!input.armed) {
            roll_failure = systemlib::Hysteresis(false);
            pitch_failure = systemlib::Hysteresis(false);
        }
        else if (attitude_time == input.time_usec) {
            const matrix::Eulerf euler(attitude);
            const float max_roll = math::radians(static_cast<float>(config.max_roll_deg));
            const float max_pitch = math::radians(static_cast<float>(config.max_pitch_deg));
            roll_failure.set_hysteresis_time_from(false, to_usec(config.max_roll_time_sec));
            pitch_failure.set_hysteresis_time_from(false, to_usec(config.max_pitch_time_sec));
            roll_failure.set_state_and_update(
                max_roll > FLT_EPSILON && std::fabs(euler.phi()) > max_roll, input.time_usec);
            pitch_failure.set_state_and_update(
                max_pitch > FLT_EPSILON && std::fabs(euler.theta()) > max_pitch, input.time_usec);
        }
        tilt_changed = tilt_changed || before != tilt_failure();
    }

    bool tilt_failure() const { return roll_failure.get_state() || pitch_failure.get_state(); }

    // VehicleIMU::UpdateAccel and Publish: samples are already in body axes.
    void collect_accel_samples(const Px4FlightSupervisorConfig& config, const FlightSupervisorInput& input)
    {
        require(input.accel_sample_count == 0 || input.accel_samples != nullptr,
            "accelerometer samples are missing");
        auto previous = last_accel_sample_time;
        for (std::size_t i = 0; i < input.accel_sample_count; ++i) {
            const auto time = input.accel_samples[i].time_usec;
            require(!previous || time > *previous, "accelerometer sample time did not increase");
            previous = time;
        }
        if (config.imbalanced_prop_threshold == 0) {
            last_accel_sample_time = previous;
            return;
        }

        const auto interval = std::max<hrt_abstime>(1, 1000000 / config.imu_integration_rate_hz);
        for (std::size_t i = 0; i < input.accel_sample_count; ++i) {
            const auto& sample = input.accel_samples[i];
            if (!last_accel_sample_time) {
                last_imu_output_time = sample.time_usec;
            }
            last_accel_sample_time = sample.time_usec;
            accel_mean.update(matrix::Vector3f{static_cast<float>(sample.x), static_cast<float>(sample.y),
                static_cast<float>(sample.z)});
            accel_clipped = accel_clipped || sample.clipped[0] || sample.clipped[1] || sample.clipped[2];
            const auto elapsed = sample.time_usec - last_imu_output_time;
            if (elapsed < interval) {
                continue;
            }
            last_imu_output_time += (elapsed / interval) * interval;
            const bool publish_interval_exceeded = sample.time_usec - last_imu_status_time >= 100_ms;
            if (accel_mean.valid() && (publish_interval_exceeded || accel_clipped)) {
                pending_imu_status = ImuStatus{sample.time_usec, accel_mean.covariance().diag()};
                last_imu_status_time = sample.time_usec;
                if (publish_interval_exceeded) {
                    accel_mean.reset();
                }
            }
            accel_clipped = false;
        }
    }

    // FailureDetector::updateImbalancedPropStatus: consume only the newest published status.
    void update_imbalance(const Px4FlightSupervisorConfig& config)
    {
        if (config.imbalanced_prop_threshold == 0 || !pending_imu_status) {
            return;
        }
        const auto& status = *pending_imu_status;
        const float dt = math::constrain((status.timestamp - previous_imu_status_time) * 1e-6f, 0.01f, 1.f);
        previous_imu_status_time = status.timestamp;
        imbalanced_prop_lpf.setParameters(dt, 5.f);
        const float std_x = sqrtf(math::max(status.var_accel(0), 0.f));
        const float std_y = sqrtf(math::max(status.var_accel(1), 0.f));
        const float std_z = sqrtf(math::max(status.var_accel(2), 0.f));
        const float metric = (std_x + std_y) / 2.f - std_z;
        const bool detected = imbalanced_prop_lpf.update(metric) > config.imbalanced_prop_threshold;
        imbalance_changed = detected != imbalanced_prop;
        imbalanced_prop = detected;
        pending_imu_status.reset();
    }

    // EscChecks::checkMotorStatus, with the motor and ESC reports already in actuator order.
    void update_motor_failure(const Px4FlightSupervisorConfig& config, const FlightSupervisorInput& input)
    {
        if (!config.actuator_failure_enabled) {
            return;
        }
        require(input.motor_count > 0 && input.motor_count <= motor_checks.size(),
            "FD_ACT_EN requires 1 to 12 allocated motors with ESC current");
        for (std::size_t i = 0; i < input.motor_count; ++i) {
            if (!input.motors[i].current_valid || !std::isfinite(static_cast<float>(input.motors[i].current_a))) {
                throw std::invalid_argument("PX4 flight supervisor: motor " + std::to_string(i + 1)
                    + " is missing valid current for FD_ACT_EN (requires a battery model)");
            }
        }

        flags.fd_motor_failure = false;
        if (!input.armed) {
            for (auto& check : motor_checks) {
                check.undercurrent.set_state_and_update(false, input.time_usec);
                check.overcurrent.set_state_and_update(false, input.time_usec);
            }
            return;
        }
        const auto duration = static_cast<hrt_abstime>(config.motor_failure_time_sec * 1_s);
        for (std::size_t i = 0; i < input.motor_count; ++i) {
            auto& check = motor_checks[i];
            const auto& motor = input.motors[i];
            const float current = static_cast<float>(motor.current_a);
            check.reported_current = check.reported_current || current > FLT_EPSILON;
            if (!check.reported_current) {
                continue;
            }

            const float command = static_cast<float>(motor.command);
            const float thrust = std::isfinite(command) ? std::fabs(command) : 0.0f;
            const float expected_current = thrust * config.motor_current_per_thrust;
            check.undercurrent.set_hysteresis_time_from(false, duration);
            check.overcurrent.set_hysteresis_time_from(false, duration);
            if (!check.undercurrent.get_state()) {
                check.undercurrent.set_state_and_update(
                    current < expected_current - config.motor_current_low_offset_a, input.time_usec);
            }
            if (!check.overcurrent.get_state()) {
                check.overcurrent.set_state_and_update(
                    current > expected_current + config.motor_current_high_offset_a, input.time_usec);
            }
            flags.fd_motor_failure = flags.fd_motor_failure
                || check.undercurrent.get_state() || check.overcurrent.get_state();
        }
    }

    // EstimatorChecks::setModeRequirementFlags, RcAndDataLinkChecks, HomePositionChecks.
    void update_flags(const Px4FlightSupervisorConfig& config, const Px4EstimatorStatus& status, hrt_abstime now)
    {
        const double limit = config.position_error_limit_m < 0.0
            ? std::numeric_limits<double>::infinity() : config.position_error_limit_m;
        const double no_limit = std::numeric_limits<double>::infinity();
        const double error = status.horizontal_position_error_m;
        const hrt_abstime global_time = status.global_position_published ? status.imu_time_usec : 0;

        local_position.update(now, status.horizontal_position_valid, error, limit, status.imu_time_usec);
        local_position_relaxed.update(now, status.horizontal_position_valid, error, no_limit, status.imu_time_usec);
        global_position.update(now, status.global_position_valid, error, limit, global_time);
        global_position_relaxed.update(now, status.global_position_valid, error, no_limit, global_time);

        const bool imu_stale = status.imu_time_usec == 0 || now > status.imu_time_usec + kEstimateTimeout;
        constexpr float eps = 1e-5f;
        bool attitude_ok = attitude_time != 0 && now <= attitude_time + kEstimateTimeout
            && std::fabs(1.f - attitude.norm()) <= eps;
        for (int i = 0; i < 4; ++i) {
            attitude_ok = attitude_ok && std::fabs(attitude(i)) <= 1.f + eps;
        }

        flags.timestamp = now;
        flags.angular_velocity_invalid = imu_stale;
        flags.attitude_invalid = !attitude_ok;
        flags.local_altitude_invalid = !status.altitude_valid || imu_stale;
        flags.local_position_invalid = !local_position.valid;
        flags.local_position_invalid_relaxed = !local_position_relaxed.valid;
        flags.local_velocity_invalid = !local_position_relaxed.valid;  // no mode requires it
        flags.global_position_invalid = !global_position.valid;
        flags.global_position_invalid_relaxed = !global_position_relaxed.valid;

        // HomePosition: set once the position is valid, and kept.
        home_set = home_set || (global_position.valid && local_position.valid);
        flags.home_position_invalid = !home_set;

        flags.manual_control_signal_lost = !manual_control_seen
            || now - manual_control_time > to_usec(config.manual_control_loss_timeout_sec);
        flags.fd_critical_failure = tilt_failure();
        tilt_changed = false;
        flags.fd_imbalanced_prop = imbalanced_prop;
        imbalance_changed = false;
    }

    FlightModeReason reason() const
    {
        if (action == FailsafeBase::Action::None) {
            return FlightModeReason::None;
        }
        if (failsafe.cause() == FailsafeBase::Cause::ManualControlLoss) {
            return FlightModeReason::ManualControlLost;
        }
        if (flags.fd_critical_failure) {
            return FlightModeReason::ExcessiveTilt;
        }
        if (flags.fd_motor_failure) {
            return FlightModeReason::MotorFailure;
        }
        if (flags.fd_imbalanced_prop) {
            return FlightModeReason::ImbalancedPropeller;
        }
        if (flags.local_position_invalid || flags.global_position_invalid) {
            return FlightModeReason::PositionInvalid;
        }
        // The action outlives its cause (PX4 keeps some until a mode change or disarming).
        return output.reason != FlightModeReason::None ? output.reason : FlightModeReason::Other;
    }
};

Px4FlightSupervisor::Px4FlightSupervisor(
    const Px4FlightSupervisorConfig& config, EstimatorStatusSource estimator_status)
    : config_(config)
    , estimator_status_(std::move(estimator_status))
{
    require(static_cast<bool>(estimator_status_), "the estimator status source is missing");
    validate(config_);
    reset();
}

Px4FlightSupervisor::~Px4FlightSupervisor() = default;

void Px4FlightSupervisor::reset()
{
    stage_failsafe_params(config_);  // Failsafe reads its parameters when it is created
    state_ = std::make_unique<State>();
}

FlightSupervisorOutput Px4FlightSupervisor::update(const FlightSupervisorInput& input)
{
    State& s = *state_;
    const hrt_abstime now = input.time_usec;
    require(!s.started || now >= s.last_call, "time_usec went back");
    const std::uint8_t nav_state = to_nav_state(input.requested_mode);
    s.collect_accel_samples(config_, input);
    s.last_call = now;

    const Px4EstimatorStatus status = estimator_status_();
    if (status.attitude_valid) {  // EKF2::PublishAttitude
        const auto& q = input.estimate.attitude_quaternion_wxyz;
        s.attitude = matrix::Quatf(static_cast<float>(q[0]), static_cast<float>(q[1]),
                                   static_cast<float>(q[2]), static_cast<float>(q[3]));
        s.attitude_time = now;
    }
    if (input.manual_control_available) {
        s.manual_control_time = now;
        s.manual_control_seen = true;
    }
    s.update_tilt(config_, input);

    if (!s.started || now >= s.last_failsafe_update + kFailsafeInterval) {
        s.update_imbalance(config_);
    }
    if (!s.started) {
        s.update_motor_failure(config_, input);
        s.update_flags(config_, status, now);
        s.last_flags_update = now;
    }
    else if (now < s.last_failsafe_update + kFailsafeInterval) {
        return s.output;
    }
    s.started = true;
    s.last_failsafe_update = now;

    // Commander::handleModeIntentionAndFailsafe
    FailsafeBase::State vehicle{};
    vehicle.armed = input.armed;
    vehicle.user_intended_mode = nav_state;
    vehicle.vehicle_type = vs::VEHICLE_TYPE_ROTARY_WING;
    s.failsafe.update(now, vehicle, false, false, s.flags);

    const FailsafeBase::Action previous = s.action;
    s.action = s.failsafe.selectedAction();
    s.output.active_mode = to_active_mode(s.action);
    s.output.reason = s.reason();
    s.output.warning = s.action == FailsafeBase::Action::Warn;
    s.output.native_mode = native_mode_name(s.action, nav_state);

    // Commander::run: the health checks follow, at their interval or at once after a change.
    if (now >= s.last_flags_update + kFlagsInterval || s.action != previous || s.armed != input.armed
        || s.tilt_changed || s.imbalance_changed) {
        s.update_motor_failure(config_, input);
        s.update_flags(config_, status, now);
        s.last_flags_update = now;
    }
    s.armed = input.armed;
    return s.output;
}

}  // namespace hakoniwa::drone::control_adapter
