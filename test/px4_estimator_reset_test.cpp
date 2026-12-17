#include "hakoniwa/drone/control_adapter/px4_position_control_3d_backend.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>

namespace {

using namespace hakoniwa::drone::control_adapter;

void check(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

Px4PositionControl3DBackendConfig config()
{
    Px4PositionControl3DBackendConfig value{};
    value.position_gain_xy = value.position_gain_z = 1.0;
    value.velocity_p_xy = value.velocity_p_z = 2.0;
    value.velocity_max_xy_mps = 5.0;
    value.tilt_limit_rad = 0.5;
    value.hover_thrust = 0.5;
    value.thrust_min = 0.1;
    value.thrust_max = 0.9;
    value.trajectory.enabled = true;
    value.trajectory.update_interval_sec = 0.02;
    value.trajectory.target_acceptance_m = 2.0;
    return value;
}

PositionControl3DPositionInput hover()
{
    PositionControl3DPositionInput input{};
    input.state.position.z = input.target_position.z = -10.0;
    input.target_yaw_rad = 0.0;
    return input;
}

void returns_under_trajectory_limits()
{
    constexpr double dt = 0.02;
    const auto cfg = config();
    Px4PositionControl3DBackend backend(cfg);
    auto input = hover();
    backend.run_position(input, dt);
    Px4EstimatorReset reset{};
    reset.xy_counter = 1;
    reset.delta_xy = {10.f, 0.f};
    input.state.position.x = 10.0;
    backend.set_estimator_reset(reset);
    backend.run_position(input, dt);
    auto previous = backend.smoothed_setpoint().value();
    check(std::abs(previous.position.x - 10.0) < 0.001, "new trajectory must start at the reset estimate");
    for (int step = 0; step < 500; ++step) {
        input.state.position = previous.position;
        input.state.velocity = previous.velocity;
        backend.set_estimator_reset(reset);
        backend.run_position(input, dt);
        const auto next = backend.smoothed_setpoint().value();
        check(std::abs(next.velocity.x) <= cfg.velocity_max_xy_mps + 1e-5, "trajectory speed limit");
        check(std::abs(next.acceleration.x) <= cfg.trajectory.acceleration_xy_mps2 + 1e-5, "trajectory acceleration limit");
        check(std::abs(next.acceleration.x - previous.acceleration.x) <= cfg.trajectory.jerk_mps3 * dt + 1e-5,
              "trajectory jerk limit");
        previous = next;
    }
    if (std::abs(previous.position.x) >= 0.3) {
        std::cerr << "remaining X displacement: " << previous.position.x << " m\n";
    }
    check(std::abs(previous.position.x) < 0.3, "unchanged reset count must allow return to the waypoint");
}

void adjusts_held_and_new_setpoints()
{
    for (const auto phase : {FlightPhase::Normal, FlightPhase::Takeoff, FlightPhase::Landing}) {
        auto cfg = config();
        cfg.trajectory.takeoff_profile = true;
        cfg.trajectory.landing_profile = true;
        auto input = hover();
        input.flight_phase = phase;
        if (phase == FlightPhase::Takeoff) {
            input.state.position.z = 0.0;
        }
        Px4PositionControl3DBackend backend(cfg);
        backend.run_position(input, 0.02);
        const auto before = backend.smoothed_setpoint().value();

        Px4EstimatorReset reset{};
        reset.xy_counter = reset.z_counter = reset.vxy_counter = reset.vz_counter = reset.heading_counter = 1;
        reset.delta_xy = {10.f, -3.f};
        reset.delta_z = -2.f;
        reset.delta_vxy = {0.25f, -0.5f};
        reset.delta_vz = 0.375f;
        reset.delta_heading = 0.5f;
        input.state.position = {10.0, -3.0, input.state.position.z - 2.0};
        input.state.velocity = {0.25, -0.5, 0.375};
        input.state.yaw_rad = 0.5;

        backend.set_estimator_reset(reset);
        backend.run_position(input, 0.005);
        const auto held = backend.smoothed_setpoint().value();
        check(held.position.x == before.position.x + 10.0 && held.position.y == before.position.y - 3.0,
              "held XY setpoint must shift on the first control cycle");
        check(std::abs(held.position.z - before.position.z + 2.0) < 1e-6, "held Z must shift");
        check(held.velocity.x == before.velocity.x + 0.25 && held.velocity.y == before.velocity.y - 0.5,
              "held XY velocity must shift");
        check(std::abs(held.velocity.z - before.velocity.z - 0.375) < 1e-6, "held Z velocity must shift");
        check(held.yaw_rad == 0.5, "held yaw must shift");
        backend.set_estimator_reset(reset);
        backend.run_position(input, 0.005);
        const auto repeated = backend.smoothed_setpoint().value();
        check(repeated.position.x == held.position.x && repeated.velocity.z == held.velocity.z
                  && repeated.yaw_rad == held.yaw_rad, "the held setpoint must shift only once");

        backend.run_position(input, 0.01);
        const auto update = backend.smoothed_setpoint().value();
        check(std::abs(update.position.x - input.state.position.x) < 0.02, "new XY trajectory must start at the estimate");
        check(std::abs(update.position.z - input.state.position.z) < 0.02, "new Z trajectory must start at the estimate");
        check(std::abs(update.velocity.y - input.state.velocity.y) < 0.03, "new XY velocity must start at the estimate");
        check(std::abs(update.velocity.z - input.state.velocity.z) < 0.03, "new Z velocity must start at the estimate");
        check(update.yaw_rad && std::abs(*update.yaw_rad - 0.5) < 0.01, "new heading must start in the reset frame");
    }
}

bool same_bits(double a, double b)
{
    return std::memcmp(&a, &b, sizeof(double)) == 0;
}

void no_reset_is_bit_identical()
{
    const auto cfg = config();
    Px4PositionControl3DBackend legacy(cfg);
    Px4PositionControl3DBackend tracking(cfg);
    auto input = hover();
    input.target_position.x = 5.0;
    input.target_yaw_rad = 1.0;
    for (int i = 0; i < 100; ++i) {
        tracking.set_estimator_reset({});
        const auto reference = legacy.run_position(input, 0.01);
        const auto actual = tracking.run_position(input, 0.01);
        check(same_bits(reference.thrust.body_z, actual.thrust.body_z)
                  && same_bits(reference.target_attitude.w, actual.target_attitude.w)
                  && same_bits(reference.target_attitude.x, actual.target_attitude.x)
                  && same_bits(reference.target_attitude.y, actual.target_attitude.y)
                  && same_bits(reference.target_attitude.z, actual.target_attitude.z)
                  && reference.target_yaw_rate_rad_sec == actual.target_yaw_rate_rad_sec,
              "a zero reset counter must leave the controller output identical");
    }
}

void resets_before_activation_and_during_descend()
{
    const auto cfg = config();
    auto input = hover();
    Px4PositionControl3DBackend waiting(cfg);
    waiting.run_position(input, 0.005);
    Px4EstimatorReset reset{};
    reset.xy_counter = 1;
    reset.delta_xy[0] = 10.f;
    input.state.position.x = 10.0;
    waiting.set_estimator_reset(reset);
    const auto pending = waiting.run_position(input, 0.005);
    check(!waiting.smoothed_setpoint(), "reset must preserve the first trajectory update time");
    check(std::abs(pending.debug_thrust_sp.value().x) < 1e-6, "waiting for the task must not create a position step");
    waiting.run_position(input, 0.01);
    check(std::abs(waiting.smoothed_setpoint().value().position.x - 10.0) < 0.001,
          "first update must use the new estimate without applying the reset twice");

    Px4PositionControl3DBackend descending(cfg);
    input.flight_phase = FlightPhase::Descend;
    const auto before = descending.run_position(input, 0.02);
    reset.heading_counter = 1;
    reset.delta_heading = 0.5f;
    input.state.yaw_rad = 0.5;
    descending.set_estimator_reset(reset);
    const auto held = descending.run_position(input, 0.005);
    const auto repeated = descending.run_position(input, 0.005);
    check(std::abs(held.target_attitude.z - std::sin(0.25)) < 1e-6
              && held.target_attitude.z == repeated.target_attitude.z, "descend shifts its held yaw once");
    const auto updated = descending.run_position(input, 0.01);
    check(updated.target_attitude.z == before.target_attitude.z, "a new Descend setpoint keeps the task heading");
}

}  // namespace

int main()
{
    returns_under_trajectory_limits();
    adjusts_held_and_new_setpoints();
    no_reset_is_bit_identical();
    resets_before_activation_and_during_descend();
}
