// Px4FlightSupervisor: the decisions of PX4's failsafe for the inputs the adapter provides.
#include "hakoniwa/drone/control_adapter/px4_flight_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace hakoniwa::drone::control_adapter;

namespace {

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "px4_flight_supervisor_test: " << message << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

// Starts disarmed with a good estimate, then arms.
struct Vehicle {
    Px4EstimatorStatus status{};
    FlightSupervisorInput input{};
    FlightSupervisorOutput output{};
    bool imu_running{true};
    // Accelerometer samples at 1 kHz: gravity on z, a sine of this amplitude on x and y (92 Hz, a
    // rotor's speed), every sample marked clipped on x when clip_marks is set.
    double vibration_mps2{0.0};
    bool clip_marks{false};
    bool accel_running{true};
    std::vector<FlightSupervisorAccelSample> samples;
    Px4FlightSupervisor supervisor;
    const std::uint64_t step_usec;

    explicit Vehicle(const Px4FlightSupervisorConfig& config = {}, bool manual_control = true,
                     std::uint64_t interval_usec = 4000)
        : supervisor(config, [this] { return status; })
        , step_usec(interval_usec)
    {
        status.attitude_valid = true;
        status.horizontal_position_valid = true;
        status.altitude_valid = true;
        status.global_position_published = true;
        status.global_position_valid = true;
        status.horizontal_position_error_m = 0.5;
        input.manual_control_available = manual_control;
        input.motor_count = 4;
        for (std::size_t i = 0; i < input.motor_count; ++i) {
            input.motors[i].current_valid = true;
            input.motors[i].current_a = 17.5;  // MOTFAIL_C2T = 35 A, command = 0.5
            input.motors[i].command = 0.5;
        }
        run(2.0);
        input.armed = true;
        input.in_air = true;
        run(10.0);
        require(output.active_mode == ActiveFlightMode::Normal && !output.warning
                && output.reason == FlightModeReason::None,
            "a healthy flight must stay as requested");
    }

    double now() const { return input.time_usec / 1e6; }

    void step()
    {
        const std::uint64_t previous = input.time_usec;
        input.time_usec += step_usec;
        samples.clear();
        if (accel_running) {
            for (std::uint64_t t = previous + 1000 - previous % 1000; t <= input.time_usec; t += 1000) {
                FlightSupervisorAccelSample sample{};
                sample.time_usec = t;
                const double wave = vibration_mps2 * std::sin(2.0 * 3.14159265358979 * 92.0 * t / 1e6);
                sample.x = wave;
                sample.y = wave;
                sample.z = -9.80665;
                sample.clipped = {clip_marks, false, false};
                samples.push_back(sample);
            }
        }
        input.accel_samples = samples.empty() ? nullptr : samples.data();
        input.accel_sample_count = samples.size();
        if (imu_running) {
            status.imu_time_usec = input.time_usec;
        }
        output = supervisor.update(input);
    }

    void run(double seconds)
    {
        for (int i = 0; i < static_cast<int>(std::lround(seconds * 1e6 / step_usec)); ++i) {
            step();
        }
    }

    // Steps until the mode, and returns the seconds it took.
    double until(ActiveFlightMode mode, double limit_sec)
    {
        const double start = now();
        while (output.active_mode != mode) {
            require(now() - start < limit_sec, "the expected mode did not come");
            step();
        }
        return now() - start;
    }

    void lose_position()
    {
        status.horizontal_position_valid = false;
        status.global_position_valid = false;
    }

    void tilt(double roll_deg)
    {
        const double half = roll_deg * 3.14159265358979 / 360.0;
        input.estimate.attitude_quaternion_wxyz = {std::cos(half), std::sin(half), 0.0, 0.0};
    }
};

bool is(const FlightSupervisorOutput& output, ActiveFlightMode mode, FlightModeReason reason, const char* name)
{
    return output.active_mode == mode && output.reason == reason && std::strcmp(output.native_mode, name) == 0;
}

void position_lost_descends_at_once()
{
    Vehicle v;
    v.lose_position();
    const double delay = v.until(ActiveFlightMode::Descend, 1.0);
    require(delay <= 0.13, "Descend must follow the next health check, without the hold delay");
    require(is(v.output, ActiveFlightMode::Descend, FlightModeReason::PositionInvalid, "DESCEND"),
        "a lost position must descend for that reason");
    // The position comes back: valid after the 1 s probation.
    v.status.horizontal_position_valid = true;
    v.status.global_position_valid = true;
    const double recovery = v.until(ActiveFlightMode::Normal, 3.0);
    require(recovery > 0.95 && recovery < 1.3, "the position must be good for 1 s before the mode returns");
}

void inaccurate_position_lands()
{
    Vehicle v;
    v.status.horizontal_position_error_m = 12.0;  // a valid position may exceed the limit 2.5 times
    v.run(2.0);
    require(v.output.active_mode == ActiveFlightMode::Normal, "12 m is within 2.5 x 5 m");
    v.status.horizontal_position_error_m = 13.0;
    v.until(ActiveFlightMode::Land, 0.2);
    require(is(v.output, ActiveFlightMode::Land, FlightModeReason::PositionInvalid, "AUTO_LAND"),
        "an inaccurate but valid position must land");
}

void manual_position_falls_back_to_altitude()
{
    Vehicle v;
    v.input.requested_mode = RequestedFlightMode::ManualPosition;
    v.run(1.0);
    require(is(v.output, ActiveFlightMode::Normal, FlightModeReason::None, "POSCTL"), "POSCTL expected");
    v.lose_position();
    v.until(ActiveFlightMode::ManualFallback, 0.2);
    require(is(v.output, ActiveFlightMode::ManualFallback, FlightModeReason::PositionInvalid, "ALTCTL"),
        "the manual mode must fall back to ALTCTL");
}

void manual_control_lost_holds_then_lands()
{
    Px4FlightSupervisorConfig config{};
    config.manual_control_loss_action = 3;
    Vehicle v(config);
    v.input.manual_control_available = false;
    const double notice = v.until(ActiveFlightMode::Hold, 1.0);
    require(notice > 0.49 && notice < 0.63, "the loss must be noticed after COM_RC_LOSS_T");
    require(is(v.output, ActiveFlightMode::Hold, FlightModeReason::ManualControlLost, "AUTO_LOITER"),
        "the vehicle must hold before the action");
    const double hold = v.until(ActiveFlightMode::Land, 6.0);
    require(std::fabs(hold - 5.0) < 0.05, "the hold must last COM_FAIL_ACT_T");
    require(is(v.output, ActiveFlightMode::Land, FlightModeReason::ManualControlLost, "AUTO_LAND"), "AUTO_LAND");
    // PX4 keeps this action until a mode change or disarming.
    v.input.manual_control_available = true;
    v.run(3.0);
    require(is(v.output, ActiveFlightMode::Land, FlightModeReason::ManualControlLost, "AUTO_LAND"),
        "the landing must continue after the signal is back");
    // The position is lost during the landing.
    v.lose_position();
    v.until(ActiveFlightMode::Descend, 0.2);
    require(v.output.reason == FlightModeReason::PositionInvalid, "the new reason must be reported");
}

void manual_control_loss_default_returns_home()
{
    Vehicle v;
    v.input.manual_control_available = false;
    v.until(ActiveFlightMode::ReturnHome, 6.0);
    require(is(v.output, ActiveFlightMode::ReturnHome, FlightModeReason::ManualControlLost, "AUTO_RTL"), "AUTO_RTL");
}

void flight_without_manual_control()
{
    // Never available: PX4 treats it as optional until it appears.
    Vehicle v({}, false);
    v.run(10.0);
    require(v.output.active_mode == ActiveFlightMode::Normal, "a flight armed without manual control must go on");
}

void excessive_tilt()
{
    Vehicle v;
    v.tilt(70.0);
    v.run(0.28);
    require(!v.output.warning, "a short tilt must be ignored");
    v.run(0.1);
    require(v.output.warning && is(v.output, ActiveFlightMode::Normal, FlightModeReason::ExcessiveTilt, "AUTO_LOITER"),
        "by default a tilt only warns");

    Px4FlightSupervisorConfig config{};
    config.flight_termination_breaker = 0;
    Vehicle t(config);
    t.tilt(70.0);
    t.until(ActiveFlightMode::Terminate, 0.5);
    require(is(t.output, ActiveFlightMode::Terminate, FlightModeReason::ExcessiveTilt, "TERMINATION"), "TERMINATION");
    t.tilt(0.0);
    t.run(5.0);
    require(t.output.active_mode == ActiveFlightMode::Terminate, "a termination must stay");
    t.supervisor.reset();
    t.run(3.0);
    require(t.output.active_mode == ActiveFlightMode::Normal, "reset must clear the termination");

    // Just after arming PX4 disarms.
    Vehicle d;
    d.input.armed = false;
    d.run(1.0);
    d.input.armed = true;
    d.run(1.0);
    d.tilt(70.0);
    d.until(ActiveFlightMode::Terminate, 0.5);
    require(is(d.output, ActiveFlightMode::Terminate, FlightModeReason::ExcessiveTilt, "DISARM"), "DISARM");
}

void excessive_tilt_warning_timing()
{
    constexpr int health_check_interval_ms = 100;
    constexpr int decision_interval_ms = 10;
    constexpr int roll_hysteresis_ms = 300;  // FD_FAIL_R_TTRI
    constexpr int warning_limit_ms = roll_hysteresis_ms + 2 * decision_interval_ms;
    constexpr int clear_limit_ms = 2 * decision_interval_ms;

    const auto wait_for_warning_state = [](Vehicle& v, bool warning) {
        const auto start = v.input.time_usec;
        while (v.output.warning != warning && v.input.time_usec - start < 500'000) {
            v.step();
        }
        require(v.output.warning == warning, "the tilt warning must change state");
        return (v.input.time_usec - start) / 1000;
    };

    std::uint64_t longest_warning_ms = 0;
    std::uint64_t longest_clear_ms = 0;
    for (int phase_ms = 0; phase_ms < health_check_interval_ms; ++phase_ms) {
        Vehicle v({}, true, 1000);
        v.run(phase_ms / 1000.0);
        v.tilt(70.0);
        longest_warning_ms = std::max(longest_warning_ms, wait_for_warning_state(v, true));
        require(is(v.output, ActiveFlightMode::Normal, FlightModeReason::ExcessiveTilt, "AUTO_LOITER"),
            "the excessive tilt warning must keep the requested mode");

        // Selecting Warn runs a health check and starts a new 100 ms cycle.
        v.run((health_check_interval_ms + phase_ms) / 1000.0);
        v.tilt(0.0);
        longest_clear_ms = std::max(longest_clear_ms, wait_for_warning_state(v, false));
        require(is(v.output, ActiveFlightMode::Normal, FlightModeReason::None, "AUTO_LOITER"),
            "returning to level must clear the excessive tilt reason");
    }

    if (longest_warning_ms > warning_limit_ms || longest_clear_ms > clear_limit_ms) {
        std::cerr << "px4_flight_supervisor_test: tilt warning took up to " << longest_warning_ms
                  << " ms (limit " << warning_limit_ms << " ms), clearing took up to " << longest_clear_ms
                  << " ms (limit " << clear_limit_ms << " ms)" << std::endl;
    }
    require(longest_warning_ms <= warning_limit_ms && longest_clear_ms <= clear_limit_ms,
        "a tilt change must reach the failsafe within two decisions after the hysteresis");
}

void sensors_stopped()
{
    Vehicle v;
    v.imu_running = false;
    const double delay = v.until(ActiveFlightMode::Terminate, 2.0);
    require(delay > 0.99 && delay < 1.15, "a stopped IMU must be noticed after 1 s");
}

void vehicles_keep_their_own_parameters()
{
    Px4FlightSupervisorConfig land{};
    land.manual_control_loss_action = 3;
    land.failsafe_action_delay_sec = 0.0;
    Px4FlightSupervisorConfig go_on{};
    go_on.manual_control_loss_action = 0;
    Vehicle a(land);
    Vehicle b(go_on);
    a.input.manual_control_available = false;
    b.input.manual_control_available = false;
    for (int i = 0; i < 1000; ++i) {
        a.step();
        b.step();
    }
    require(a.output.active_mode == ActiveFlightMode::Land, "the first vehicle must land");
    require(b.output.active_mode == ActiveFlightMode::Normal, "the second vehicle must go on");
}

void motor_current_checks()
{
    Vehicle disabled;
    disabled.input.motors[0].current_a = 0.0;
    disabled.run(2.0);
    require(disabled.output.reason == FlightModeReason::None, "FD_ACT_EN defaults to off");

    Px4FlightSupervisorConfig config{};
    config.actuator_failure_enabled = 1;
    Vehicle v(config, true, 10000);
    v.input.motors[1].current_a = 0.0;
    v.run(0.8);
    require(v.output.reason == FlightModeReason::None, "undercurrent must wait for MOTFAIL_TIME");
    v.input.motors[1].current_a = 17.5;
    v.run(0.3);
    require(v.output.reason == FlightModeReason::None, "a short dip must clear the pending failure");
    const double start = v.now();
    v.input.motors[1].current_a = 0.0;
    while (v.output.reason == FlightModeReason::None && v.now() - start < 1.2) {
        v.step();
    }
    require(v.now() - start >= 1.0 && v.now() - start <= 1.12, "detection must follow the 1 s hysteresis and Commander cadence");
    require(v.output.warning && is(v.output, ActiveFlightMode::Normal, FlightModeReason::MotorFailure, "AUTO_LOITER"),
        "the default actuator action must warn");
    v.input.motors[1].current_a = 17.5;
    v.run(1.5);
    require(v.output.warning, "a detected failure must remain after recovery while armed");
    v.input.armed = false;
    v.input.in_air = false;
    v.run(0.3);
    require(v.output.reason == FlightModeReason::None, "disarming must clear the warning");
    v.input.armed = true;
    v.run(1.5);
    require(v.output.reason == FlightModeReason::None, "rearming with healthy current must not warn");
    v.input.motors[2].current_a = 30.0;
    v.run(1.2);
    require(v.output.reason == FlightModeReason::MotorFailure, "overcurrent must warn");
}

void motor_checks_wait_for_current_per_motor()
{
    Px4FlightSupervisorConfig config{};
    config.actuator_failure_enabled = 1;
    Vehicle v(config);
    v.supervisor.reset();
    v.input.motors[0].current_a = 0.0;
    v.run(2.0);
    require(v.output.reason == FlightModeReason::None, "a motor needs its own positive current sample before checking");
    v.input.motors[0].current_a = 17.5;
    v.run(0.2);
    v.input.motors[0].current_a = 0.0;
    v.run(1.2);
    require(v.output.reason == FlightModeReason::MotorFailure, "the check must start after current is seen");
}

void motor_failure_actions()
{
    const ActiveFlightMode modes[] = {ActiveFlightMode::Normal, ActiveFlightMode::Hold,
        ActiveFlightMode::Land, ActiveFlightMode::ReturnHome, ActiveFlightMode::Terminate};
    const char* names[] = {"AUTO_LOITER", "AUTO_LOITER", "AUTO_LAND", "AUTO_RTL", "TERMINATION"};
    for (int action = 0; action <= 4; ++action) {
        Px4FlightSupervisorConfig config{};
        config.actuator_failure_enabled = 1;
        config.actuator_failure_action = action;
        config.failsafe_action_delay_sec = 0.0;
        Vehicle v(config, true, 10000);
        v.input.motors[0].current_a = 0.0;
        v.run(1.2);
        require(is(v.output, modes[action], FlightModeReason::MotorFailure, names[action]),
            "COM_ACT_FAIL_ACT must select the PX4 mode and motor reason");
        require(v.output.warning == (action == 0), "only action 0 must set the warning flag");
    }
}

template <class F>
bool throws_invalid(F f)
{
    try {
        f();
    }
    catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

void invalid_use()
{
    const auto status = [] { return Px4EstimatorStatus{}; };
    require(throws_invalid([] { Px4FlightSupervisor s({}, nullptr); }), "a missing source must be rejected");
    Px4FlightSupervisorConfig unknown_action{};
    unknown_action.manual_control_loss_action = 4;
    require(throws_invalid([&] { Px4FlightSupervisor s(unknown_action, status); }), "an unknown action must be rejected");
    Px4FlightSupervisorConfig negative{};
    negative.failsafe_action_delay_sec = -1.0;
    require(throws_invalid([&] { Px4FlightSupervisor s(negative, status); }), "a negative time must be rejected");
    Vehicle v;
    v.input.time_usec -= 8000;
    require(throws_invalid([&] { v.supervisor.update(v.input); }), "time must not go back");

    Px4FlightSupervisorConfig motor_check{};
    motor_check.actuator_failure_enabled = 1;
    Px4FlightSupervisor motor_supervisor(motor_check, status);
    FlightSupervisorInput input{};
    input.motor_count = 2;
    input.motors[0].current_valid = true;
    try {
        motor_supervisor.update(input);
        require(false, "the first update must reject missing current even while disarmed");
    } catch (const std::invalid_argument& e) {
        require(std::strstr(e.what(), "motor 2") && std::strstr(e.what(), "current") && std::strstr(e.what(), "battery"),
            "the error must name the motor, the missing current and the battery model");
    }
}

}  // namespace

// FailureDetector::updateImbalancedPropStatus: the metric (std x + std y) / 2 - std z of the
// accelerometer, through a 5 s low-pass, against FD_IMB_PROP_THR (30). A sine of amplitude A has the
// standard deviation A / sqrt(2): 100 m/s^2 gives 70.7, crossing 30 after about 28 updates of 0.1 s.
double seconds_until_warning(Vehicle& v, bool warning, double limit_sec)
{
    const double start = v.now();
    while (v.output.warning != warning) {
        require(v.now() - start < limit_sec, "the imbalanced propeller warning did not change in time");
        v.step();
    }
    return v.now() - start;
}

void imbalanced_propeller_warns()
{
    Vehicle v({}, true, 1000);
    v.vibration_mps2 = 100.0;
    const double raised = seconds_until_warning(v, true, 5.0);
    require(raised > 2.6 && raised < 3.1, "the warning must come after about 2.8 s of a 70.7 m/s^2 metric");
    require(is(v.output, ActiveFlightMode::Normal, FlightModeReason::ImbalancedPropeller, "AUTO_LOITER"),
        "an imbalanced propeller only warns, keeping the requested mode");
    v.run(20.0);
    require(v.output.warning && v.output.active_mode == ActiveFlightMode::Normal,
        "the warning stays while the vibration stays, without a mode change");

    // About 4.3 s to fall from the settled 70.7 below 30 once the vibration stops.
    v.vibration_mps2 = 0.0;
    const double cleared = seconds_until_warning(v, false, 8.0);
    require(cleared > 4.0 && cleared < 4.7, "the warning must clear when the filtered metric falls below 30");
    require(is(v.output, ActiveFlightMode::Normal, FlightModeReason::None, "AUTO_LOITER"), "cleared reason");
}

void imbalanced_propeller_threshold_and_inputs()
{
    // Below the threshold: 70.7 never crosses 80.
    Px4FlightSupervisorConfig high{};
    high.imbalanced_prop_threshold = 80;
    Vehicle h(high, true, 1000);
    h.vibration_mps2 = 100.0;
    h.run(30.0);
    require(!h.output.warning, "a metric below FD_IMB_PROP_THR must not warn");

    // FD_IMB_PROP_THR 0 turns the check off.
    Px4FlightSupervisorConfig off{};
    off.imbalanced_prop_threshold = 0;
    Vehicle o(off, true, 1000);
    o.vibration_mps2 = 300.0;
    o.run(30.0);
    require(!o.output.warning, "FD_IMB_PROP_THR 0 must not warn");

    // No samples at all (an adapter host that passes none): nothing is published, nothing warns.
    Vehicle n({}, true, 1000);
    n.accel_running = false;
    n.vibration_mps2 = 100.0;
    n.run(30.0);
    require(!n.output.warning, "without samples there is no metric");

    // Clipped samples publish the status at every IMU output; the timing stays about the same
    // because the detector takes the latest status once per 10 ms decision.
    Vehicle c({}, true, 1000);
    c.vibration_mps2 = 100.0;
    c.clip_marks = true;
    const double raised = seconds_until_warning(c, true, 5.0);
    require(raised > 2.5 && raised < 3.2, "clipped samples must not change the warning time much");

    // The IMU output rate and the threshold must be usable values.
    Px4FlightSupervisorConfig bad_rate{};
    bad_rate.imu_integration_rate_hz = 0;
    bool threw = false;
    try {
        Px4FlightSupervisor s(bad_rate, [] { return Px4EstimatorStatus{}; });
    }
    catch (const std::invalid_argument&) {
        threw = true;
    }
    require(threw, "IMU_INTEG_RATE 0 must be refused");
    Px4FlightSupervisorConfig bad_threshold{};
    bad_threshold.imbalanced_prop_threshold = -1;
    threw = false;
    try {
        Px4FlightSupervisor s(bad_threshold, [] { return Px4EstimatorStatus{}; });
    }
    catch (const std::invalid_argument&) {
        threw = true;
    }
    require(threw, "a negative FD_IMB_PROP_THR must be refused");
}

void excessive_tilt_takes_precedence_over_imbalance()
{
    Vehicle v({}, true, 1000);
    v.vibration_mps2 = 100.0;
    seconds_until_warning(v, true, 5.0);
    v.tilt(70.0);
    v.run(0.5);
    require(v.output.warning && v.output.reason == FlightModeReason::ExcessiveTilt,
        "a tilt warning names the tilt even while the propeller is imbalanced");
    v.tilt(0.0);
    v.run(0.5);
    require(v.output.warning && v.output.reason == FlightModeReason::ImbalancedPropeller,
        "back to the imbalance once the tilt clears");
}

int main()
{
    position_lost_descends_at_once();
    inaccurate_position_lands();
    manual_position_falls_back_to_altitude();
    manual_control_lost_holds_then_lands();
    manual_control_loss_default_returns_home();
    flight_without_manual_control();
    excessive_tilt();
    excessive_tilt_warning_timing();
    sensors_stopped();
    vehicles_keep_their_own_parameters();
    motor_current_checks();
    motor_checks_wait_for_current_per_motor();
    motor_failure_actions();
    invalid_use();
    imbalanced_propeller_warns();
    imbalanced_propeller_threshold_and_inputs();
    excessive_tilt_takes_precedence_over_imbalance();
    std::cout << "px4_flight_supervisor_test: PASS" << std::endl;
    return EXIT_SUCCESS;
}
