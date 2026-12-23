#include "hakoniwa/drone/control_adapter/px4_position_control_3d_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string_view>
#include <utility>

using namespace hakoniwa::drone::control_adapter;

namespace {

constexpr double gravity = 9.80665;
constexpr double dt = 0.01;
constexpr double landing_x = 2.1;

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

Px4PositionControl3DBackendConfig config()
{
    Px4PositionControl3DBackendConfig value{};
    value.position_gain_xy = 1.0;
    value.position_gain_z = 1.0;
    value.velocity_p_xy = 2.5;
    value.velocity_p_z = 4.0;
    value.velocity_max_xy_mps = 5.0;
    value.velocity_max_up_mps = 3.0;
    value.velocity_max_down_mps = 2.0;
    value.tilt_limit_rad = 0.65;
    value.hover_thrust = 0.5;
    value.thrust_min = 0.1;
    value.thrust_max = 0.9;
    value.horizontal_thrust_margin = 0.3;
    value.decouple_horizontal_and_vertical_acceleration = true;
    value.trajectory.enabled = true;
    value.trajectory.landing_profile = true;
    value.trajectory.cruise_speed_mps = 3.0;
    value.trajectory.jerk_mps3 = 2.0;
    return value;
}

PositionControl3DPositionInput airborne(double speed_x = 0.0)
{
    PositionControl3DPositionInput input{};
    input.state.position.z = -7.0;
    input.state.velocity.x = speed_x;
    input.target_position = {speed_x > 0.0 ? 30.0 : 0.0, 0.0, -7.0};
    input.target_yaw_rad = 0.0;
    return input;
}

void request_landing(PositionControl3DPositionInput& input, double x)
{
    input.flight_phase = FlightPhase::Landing;
    input.target_position = {x, 0.0, 0.0};
}

Vector3D thrust(const PositionControl3DOutput& output)
{
    require(output.debug_thrust_sp.has_value(), "landing must produce a thrust setpoint");
    return *output.debug_thrust_sp;
}

// Point-mass fixture driven by the controller's commanded NED thrust.
void advance(PositionControl3DPositionInput& input, const PositionControl3DOutput& output, double hover_thrust)
{
    const auto command = thrust(output);
    auto& state = input.state;
    state.velocity.x += (command.x * gravity / hover_thrust) * dt;
    state.velocity.z += (command.z * gravity / hover_thrust + gravity) * dt;
    state.position.x += state.velocity.x * dt;
    state.position.z += state.velocity.z * dt;
}

void require_matching_output(const PositionControl3DOutput& actual, const PositionControl3DOutput& expected,
                             const char* message)
{
    const auto lhs = thrust(actual);
    const auto rhs = thrust(expected);
    require(std::fabs(lhs.x - rhs.x) < 1e-6 && std::fabs(lhs.y - rhs.y) < 1e-6
            && std::fabs(lhs.z - rhs.z) < 1e-6 && actual.target_yaw_rate_rad_sec == expected.target_yaw_rate_rad_sec,
            message);
}

void velocity_continuity()
{
    auto no_feedback = config();
    no_feedback.position_gain_xy = 0.0;
    no_feedback.velocity_p_xy = 0.0;
    auto with_feedback = no_feedback;
    with_feedback.velocity_p_xy = 1.0;
    Px4PositionControl3DBackend feedforward(no_feedback);
    Px4PositionControl3DBackend feedback(with_feedback);
    auto input = airborne(3.0);

    // With vertical decoupling and unsaturated tilt, -g * thrust.x/thrust.z is the
    // commanded X acceleration. Subtract the feedforward-only run to get the
    // X velocity error at unit velocity gain.
    const auto velocity_setpoint = [&] {
        const auto ff = thrust(feedforward.run_position(input, dt));
        const auto fb = thrust(feedback.run_position(input, dt));
        return input.state.velocity.x - gravity * (fb.x / fb.z - ff.x / ff.z);
    };
    const double before = velocity_setpoint();
    input.state.position.x += input.state.velocity.x * dt;
    request_landing(input, landing_x);
    const double after = velocity_setpoint();
    require(std::fabs(before - 3.0) < 1e-5 && std::fabs(after - before) < 0.01,
            "landing must preserve the 3 m/s velocity setpoint at entry");
}

void overshoot_and_return()
{
    const auto cfg = config();
    Px4PositionControl3DBackend backend(cfg);
    auto input = airborne(3.0);
    advance(input, backend.run_position(input, dt), cfg.hover_thrust);
    request_landing(input, landing_x);
    double furthest_x = input.state.position.x;
    for (int step = 0; step < 950; ++step) {
        advance(input, backend.run_position(input, dt), cfg.hover_thrust);
        furthest_x = std::max(furthest_x, input.state.position.x);
    }
    require(furthest_x > landing_x + 0.5, "landing at 3 m/s must carry past the stop point");
    require(std::fabs(input.state.position.x - landing_x) < 0.15 && std::fabs(input.state.velocity.x) < 0.15,
            "landing must settle at the stop point after overshooting it");
}

void synchronized_descent()
{
    const auto cfg = config();
    Px4PositionControl3DBackend moving(cfg);
    Px4PositionControl3DBackend hovering(cfg);
    auto moving_input = airborne(3.0);
    auto hover_input = airborne();
    advance(moving_input, moving.run_position(moving_input, dt), cfg.hover_thrust);
    advance(hover_input, hovering.run_position(hover_input, dt), cfg.hover_thrust);
    request_landing(moving_input, landing_x);
    request_landing(hover_input, 0.0);
    for (int step = 0; step < 100; ++step) {
        advance(moving_input, moving.run_position(moving_input, dt), cfg.hover_thrust);
        advance(hover_input, hovering.run_position(hover_input, dt), cfg.hover_thrust);
    }
    require(moving_input.state.position.z + 0.03 < hover_input.state.position.z,
            "landing must descend less while the horizontal trajectory brakes");
}

void height_setpoint()
{
    const auto cfg = config();
    auto no_height_feedback = cfg;
    no_height_feedback.position_gain_z = 0.0;
    Px4PositionControl3DBackend tracking(cfg);
    Px4PositionControl3DBackend velocity_only(no_height_feedback);
    auto input = airborne();
    request_landing(input, 0.0);
    Vector3D with_height{};
    Vector3D without_height{};
    for (int step = 0; step < 65; ++step) {
        // Keep the measured altitude fixed while the height setpoint keeps descending.
        input.target_position.z = -step * 0.1;
        with_height = thrust(tracking.run_position(input, dt));
        without_height = thrust(velocity_only.run_position(input, dt));
    }
    require(with_height.z > without_height.z + 0.01,
            "height feedback must respond to the trajectory's own descending Z setpoint");
}

double touchdown_time(const Px4PositionControl3DBackendConfig& cfg)
{
    Px4PositionControl3DBackend backend(cfg);
    auto input = airborne();
    backend.run_position(input, dt);
    request_landing(input, 0.0);
    for (int step = 1; step <= 1200; ++step) {
        advance(input, backend.run_position(input, dt), cfg.hover_thrust);
        if (input.state.position.z >= 0.0) {
            return step * dt;
        }
    }
    require(false, "landing from hover must reach the ground");
    return 0.0;
}

void hover_touchdown()
{
    const auto cfg = config();
    auto legacy = cfg;
    legacy.trajectory.enabled = false;
    const double previous_time = touchdown_time(legacy);
    const double trajectory_time = touchdown_time(cfg);
    std::cout << "Hover touchdown time (s), trajectory=" << trajectory_time << ", legacy=" << previous_time << '\n';
    require(std::fabs(trajectory_time - previous_time) <= 0.1,
            "hover touchdown must stay within 0.1 s of the independent landing ramp");
}

void navigator_timing()
{
    auto cfg = config();
    cfg.trajectory.update_interval_sec = 0.02;
    auto delayed_cfg = cfg;
    delayed_cfg.trajectory.navigator_delay_ms = {40.0};
    Px4PositionControl3DBackend delayed(delayed_cfg);
    Px4PositionControl3DBackend reference(cfg);
    auto early = airborne();
    auto on_update = early;
    for (int step = 1; step <= 20; ++step) {
        if (step == 5 || step == 13) {
            request_landing(early, step == 5 ? 1.0 : -1.0);
            early.target_yaw_rad = step == 5 ? 1.0 : -1.0;
        }
        if (step == 10 || step == 18) {
            on_update = early;
            on_update.target_position.z = NAN;
        }
        if (step >= 5) {
            early.target_position.z = -step * 0.3;
        }
        const auto actual = delayed.run_position(early, dt);
        require_matching_output(actual, reference.run_position(on_update, dt),
                "landing and yaw must share the navigator delay and update interval, ignoring caller Z");
        if (step == 10) {
            require(actual.target_yaw_rate_rad_sec.value_or(0.0) > 0.0
                    && *actual.target_yaw_rate_rad_sec <= 20.0 * M_PI / 180.0 * 0.02 + 1e-6,
                    "landing yaw must start changing at the first eligible update with bounded acceleration");
        }
    }
}

void takeoff_landing_and_reset()
{
    auto cfg = config();
    cfg.trajectory.takeoff_profile = true;
    cfg.trajectory.spoolup_sec = 0.2;
    cfg.trajectory.takeoff_ramp_sec = 0.5;
    Px4PositionControl3DBackend backend(cfg);
    PositionControl3DPositionInput takeoff{};
    takeoff.flight_phase = FlightPhase::Takeoff;
    takeoff.target_position.z = -10.0;
    auto input = takeoff;
    for (int step = 0; step < 170; ++step) {
        const auto output = backend.run_position(input, dt);
        advance(input, output, cfg.hover_thrust);
        if (input.state.position.z > 0.0) {
            input.state.position.z = 0.0;
            input.state.velocity.z = 0.0;
        }
    }
    require(input.state.position.z < -0.4 && input.state.velocity.z < -0.3,
            "takeoff fixture must be climbing when landing is commanded");
    const auto before = thrust(backend.run_position(input, dt));
    request_landing(input, 0.0);
    const auto first = backend.run_position(input, dt);
    require(std::fabs(thrust(first).z - before.z) < 0.03,
            "landing during the climb must retain the takeoff trajectory's vertical motion");
    advance(input, first, cfg.hover_thrust);
    for (int step = 0; step < 600 && input.state.position.z < 0.0; ++step) {
        advance(input, backend.run_position(input, dt), cfg.hover_thrust);
    }
    require(input.state.position.z >= 0.0, "landing from takeoff must descend to the ground");

    backend.reset();
    Px4PositionControl3DBackend fresh(cfg);
    for (int step = 0; step < 120; ++step) {
        require_matching_output(backend.run_position(takeoff, dt), fresh.run_position(takeoff, dt),
                "a reset after landing must start takeoff like a fresh backend");
    }
}

void cold_landing()
{
    const auto cfg = config();
    Px4PositionControl3DBackend backend(cfg);
    auto input = airborne();
    input.target_position = {-30.0, 0.0, -20.0};
    for (int step = 0; step < 30; ++step) {
        backend.run_position(input, dt);
    }
    // End the automatic trajectory, then inject a new estimate before selecting landing.
    backend.run_velocity(PositionControl3DVelocityInput{}, dt);
    input = airborne(3.0);
    input.state.position = {100.0, 0.0, -12.0};
    request_landing(input, 102.1);
    Px4PositionControl3DBackend fresh(cfg);
    const auto first = backend.run_position(input, dt);
    require_matching_output(first, fresh.run_position(input, dt),
            "a cold landing must discard the previous trajectory after a state jump");
    const auto command = thrust(first);
    require(std::fabs(command.x) < 0.01 && std::fabs(command.z + cfg.hover_thrust) < 1e-6,
            "a cold landing trajectory must start at the new measured position and velocity");

    Px4PositionControl3DBackend accelerating(cfg);
    input.state.acceleration.z = 0.4;
    const auto initial = thrust(accelerating.run_position(input, 0.0));
    const double expected_z = cfg.hover_thrust * (input.state.acceleration.z / gravity - 1.0);
    require(std::fabs(initial.z - expected_z) < 1e-6,
            "initial landing acceleration must use the estimate when no trajectory is active");

    auto interval_cfg = cfg;
    interval_cfg.trajectory.update_interval_sec = 2.0 * dt;
    Px4PositionControl3DBackend ticking(interval_cfg);
    input.target_yaw_rad = 1.0;
    const auto waiting = ticking.run_position(input, dt);
    require(std::fabs(thrust(waiting).x) < 1e-6 && std::fabs(thrust(waiting).z + cfg.hover_thrust) < 1e-6
            && !waiting.target_yaw_rate_rad_sec,
            "a cold landing must hold the measured state until the first trajectory update");
    require(ticking.run_position(input, dt).target_yaw_rate_rad_sec.value_or(0.0) > 0.0,
            "cold landing heading smoothing must start on the first trajectory update");
}

void profile_off()
{
    auto cfg = config();
    cfg.trajectory.landing_profile = false;
    Px4PositionControl3DBackend normal(cfg);
    Px4PositionControl3DBackend landing(cfg);
    auto target = airborne();
    target.target_position = {1.0, 0.0, -3.0};
    auto landing_target = target;
    landing_target.flight_phase = FlightPhase::Landing;
    for (int step = 0; step < 80; ++step) {
        require_matching_output(landing.run_position(landing_target, dt), normal.run_position(target, dt),
                "landing profile off must track the ordinary position trajectory");
    }
}

void no_ground_distance()
{
    auto cfg = config();
    cfg.trajectory.takeoff_profile = true;
    Px4PositionControl3DBackend untouched(cfg);
    Px4PositionControl3DBackend unavailable(cfg);
    PositionControl3DPositionInput input{};
    input.target_position.z = -5.0;
    input.target_yaw_rad = 0.3;
    input.flight_phase = FlightPhase::Takeoff;
    const auto same_bits = [](double a, double b) { return std::memcmp(&a, &b, sizeof(a)) == 0; };
    for (int step = 0; step < 1300; ++step) {
        if (step == 650) {
            request_landing(input, 0.0);
        }
        unavailable.set_distance_to_ground(std::nullopt);
        const auto lhs = untouched.run_position(input, dt);
        const auto rhs = unavailable.run_position(input, dt);
        const auto lhs_thrust = thrust(lhs);
        const auto rhs_thrust = thrust(rhs);
        require(same_bits(lhs_thrust.x, rhs_thrust.x) && same_bits(lhs_thrust.y, rhs_thrust.y)
                    && same_bits(lhs_thrust.z, rhs_thrust.z) && same_bits(lhs.thrust.body_z, rhs.thrust.body_z)
                    && same_bits(lhs.target_attitude.w, rhs.target_attitude.w)
                    && same_bits(lhs.target_attitude.x, rhs.target_attitude.x)
                    && same_bits(lhs.target_attitude.y, rhs.target_attitude.y)
                    && same_bits(lhs.target_attitude.z, rhs.target_attitude.z)
                    && lhs.target_yaw_rate_rad_sec.has_value() == rhs.target_yaw_rate_rad_sec.has_value()
                    && same_bits(lhs.target_yaw_rate_rad_sec.value_or(0.0), rhs.target_yaw_rate_rad_sec.value_or(0.0)),
                "an absent ground distance must be bit-identical to leaving the setter unused");
        advance(input, lhs, cfg.hover_thrust);
    }
}

void ground_distance_landing()
{
    const auto cfg = config();
    Px4PositionControl3DBackend backend(cfg);
    auto input = airborne();
    request_landing(input, 0.0);
    const auto settle = [&](double speed, const char* message) {
        for (int step = 0; step < 200; ++step) {
            backend.run_position(input, dt);
        }
        require(std::abs(backend.smoothed_setpoint()->velocity.z - speed) < 1e-4, message);
    };

    backend.set_distance_to_ground(1.01);
    settle(0.7, "a distance above the crawl threshold must select the ordinary landing speed");
    backend.set_distance_to_ground(1.0);
    settle(0.3, "the crawl threshold must be inclusive");
    backend.set_distance_to_ground(0.5);
    settle(0.3, "below the threshold the descent must continue at crawl speed");
    input.state.position.z = -3.0;
    backend.set_distance_to_ground(std::nullopt);
    settle(0.7, "losing the ground distance must restore the altitude-based speed");
    backend.set_distance_to_ground(NAN);
    settle(0.7, "non-finite distances must be ignored");
    backend.set_distance_to_ground(7.5);
    const double midpoint_speed = (cfg.trajectory.land_speed_mps + cfg.trajectory.velocity_down_mps) / 2.0;
    settle(midpoint_speed, "measured ground distance must set the interpolation independently of altitude");
    backend.set_distance_to_ground(0.5);
    backend.reset();
    settle(0.7, "reset must discard the previous ground distance");
}

void ground_distance_transition()
{
    const auto cfg = config();
    Px4PositionControl3DBackend backend(cfg);
    auto input = airborne();
    input.state.position.z = -1.6;
    input.state.velocity.z = 0.7;
    request_landing(input, 0.0);
    double previous_acceleration = 0.0;
    for (int step = 0; step < 400 && input.state.position.z < 0.0; ++step) {
        backend.set_distance_to_ground(-input.state.position.z);
        backend.run_position(input, dt);
        const auto setpoint = backend.smoothed_setpoint().value();
        require(std::abs(setpoint.acceleration.z) <= cfg.trajectory.acceleration_down_mps2 + 1e-5,
                "landing through the crawl threshold must obey the acceleration limit");
        require(std::abs(setpoint.acceleration.z - previous_acceleration) <= cfg.trajectory.jerk_mps3 * dt + 1e-5,
                "landing through the crawl threshold must obey the jerk limit");
        previous_acceleration = setpoint.acceleration.z;
        input.state.position.z = setpoint.position.z;
        input.state.velocity.z = setpoint.velocity.z;
    }
    require(input.state.position.z >= 0.0 && std::abs(input.state.velocity.z - 0.3) < 1e-4,
            "the smoothed trajectory must reach the ground at crawl speed");
}

void ground_distance_takeoff()
{
    auto cfg = config();
    cfg.trajectory.takeoff_profile = true;
    Px4PositionControl3DBackend backend(cfg);
    PositionControl3DPositionInput input{};
    input.target_position.z = -30.0;
    input.flight_phase = FlightPhase::Takeoff;
    const auto climb_at = [&](double distance) {
        backend.reset();
        for (int step = 0; step < 700; ++step) {
            backend.set_distance_to_ground(distance);
            backend.run_position(input, dt);
        }
        return -backend.smoothed_setpoint()->velocity.z;
    };
    require(std::abs(climb_at(9.9) - cfg.trajectory.takeoff_speed_mps) < 1e-4,
            "range below MPC_LAND_ALT1 must select the takeoff climb limit");
    require(std::abs(climb_at(10.0) - cfg.trajectory.velocity_up_mps) < 1e-4,
            "at MPC_LAND_ALT1 the limit must lift even when altitude above takeoff is still low");
}

}  // namespace

int main(int argc, char** argv)
{
    require(argc == 2, "select a landing trajectory test");
    const std::string_view name = argv[1];
    for (const auto& test : {
             std::pair<std::string_view, void (*)()>{"velocity_continuity", velocity_continuity},
             {"overshoot_and_return", overshoot_and_return},
             {"synchronized_descent", synchronized_descent},
             {"height_setpoint", height_setpoint},
             {"hover_touchdown", hover_touchdown},
             {"navigator_timing", navigator_timing},
             {"takeoff_landing_and_reset", takeoff_landing_and_reset},
             {"cold_landing", cold_landing},
             {"profile_off", profile_off},
             {"no_ground_distance", no_ground_distance},
             {"ground_distance_landing", ground_distance_landing},
             {"ground_distance_transition", ground_distance_transition},
             {"ground_distance_takeoff", ground_distance_takeoff},
         }) {
        if (test.first == name) {
            test.second();
            return EXIT_SUCCESS;
        }
    }
    require(false, "unknown landing trajectory test");
    return EXIT_FAILURE;
}
