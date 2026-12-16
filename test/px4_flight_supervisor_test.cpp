// Px4FlightSupervisor: the decisions of PX4's failsafe for the inputs the adapter provides.
#include "hakoniwa/drone/control_adapter/px4_flight_supervisor.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>

using namespace hakoniwa::drone::control_adapter;

namespace {

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "px4_flight_supervisor_test: " << message << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

// One vehicle, stepped at 4 ms. Starts disarmed with a good estimate, then arms.
struct Vehicle {
    Px4EstimatorStatus status{};
    FlightSupervisorInput input{};
    FlightSupervisorOutput output{};
    bool imu_running{true};
    Px4FlightSupervisor supervisor;

    explicit Vehicle(const Px4FlightSupervisorConfig& config = {}, bool manual_control = true)
        : supervisor(config, [this] { return status; })
    {
        status.attitude_valid = true;
        status.horizontal_position_valid = true;
        status.altitude_valid = true;
        status.global_position_published = true;
        status.global_position_valid = true;
        status.horizontal_position_error_m = 0.5;
        input.manual_control_available = manual_control;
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
        input.time_usec += 4000;
        if (imu_running) {
            status.imu_time_usec = input.time_usec;
        }
        output = supervisor.update(input);
    }

    void run(double seconds)
    {
        for (int i = 0; i < static_cast<int>(std::lround(seconds / 0.004)); ++i) {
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
}

}  // namespace

int main()
{
    position_lost_descends_at_once();
    inaccurate_position_lands();
    manual_position_falls_back_to_altitude();
    manual_control_lost_holds_then_lands();
    manual_control_loss_default_returns_home();
    flight_without_manual_control();
    excessive_tilt();
    sensors_stopped();
    vehicles_keep_their_own_parameters();
    invalid_use();
    std::cout << "px4_flight_supervisor_test: PASS" << std::endl;
    return EXIT_SUCCESS;
}
