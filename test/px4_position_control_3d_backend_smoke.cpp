#include "hakoniwa/drone/control_adapter/px4_position_control_3d_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace hakoniwa::drone::control_adapter;

namespace {

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << message << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

bool finite_quaternion(const AttitudeQuaternion& q)
{
    return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}

bool nearly_equal(double a, double b, double eps = 1e-5)
{
    return std::fabs(a - b) <= eps;
}

void require_tilt(const PositionControl3DOutput& output, double expected_rad, const char* message)
{
    require(output.debug_thrust_sp.has_value(), "tilt test requires a thrust setpoint");
    const auto& thrust = *output.debug_thrust_sp;
    const double tilt_rad = std::atan2(std::hypot(thrust.x, thrust.y), -thrust.z);
    if (!nearly_equal(tilt_rad, expected_rad)) {
        std::cerr << message << ": expected " << expected_rad << " rad, got " << tilt_rad << " rad\n";
        std::exit(EXIT_FAILURE);
    }
}

void test_takeoff_tilt(Px4PositionControl3DBackendConfig config, const PositionControl3DState& hover_state)
{
    constexpr double dt = 0.0625;
    constexpr double land_tilt_rad = 12.0 * M_PI / 180.0;
    constexpr double tilt_slew_rad_s = 0.2;
    const double air_tilt_rad = config.tilt_limit_rad;
    config.trajectory.spoolup_sec = 0.0;
    config.trajectory.takeoff_ramp_sec = 2.0 * dt;
    config.velocity_p_xy = 8.0;
    config.velocity_p_z = 2.0;
    config.hover_thrust = 0.25;
    config.decouple_horizontal_and_vertical_acceleration = true;

    PositionControl3DPositionInput takeoff{};
    takeoff.state = hover_state;
    takeoff.target_position = {0.0, 0.0, -5.0};
    takeoff.flight_phase = FlightPhase::Takeoff;
    PositionControl3DPositionInput forward{};
    forward.state = hover_state;
    forward.target_position = {100.0, 0.0, 0.0};
    // Pass the far target straight to position control so it commands enough tilt to hit the limit.
    forward.feedforward_acceleration = Vector3D{};

    Px4PositionControl3DBackend backend(config);
    (void)backend.run_position(takeoff, dt);
    require_tilt(backend.run_position(forward, dt), land_tilt_rad, "last ramp update must use MPC_TILTMAX_LND");
    require_tilt(backend.run_position(forward, dt), land_tilt_rad + tilt_slew_rad_s * dt,
                 "first flight update must slew from MPC_TILTMAX_LND");

    PositionControl3DVelocityInput velocity{};
    velocity.state = forward.state;
    velocity.target_velocity.x = 5.0;
    require_tilt(backend.run_velocity(velocity, 2.0 * dt), land_tilt_rad + tilt_slew_rad_s * 3.0 * dt,
                 "velocity control in flight must continue the slew using its update interval");
    for (int update = 4; update <= 20; ++update) {
        const double expected = std::min(land_tilt_rad + tilt_slew_rad_s * dt * update, air_tilt_rad);
        require_tilt(backend.run_position(forward, dt), expected, "flight tilt limit must slew up to MPC_TILTMAX_AIR");
    }

    backend.reset();
    (void)backend.run_position(takeoff, dt);
    require_tilt(backend.run_position(forward, dt), land_tilt_rad, "second takeoff must start at MPC_TILTMAX_LND");
    require_tilt(backend.run_position(forward, dt), land_tilt_rad + tilt_slew_rad_s * dt,
                 "second takeoff must start a fresh slew");
    backend.reset();
    require_tilt(backend.run_position(forward, dt), air_tilt_rad, "reset during the slew must restore MPC_TILTMAX_AIR");

    config.trajectory.tilt_max_land_rad = 0.5;
    Px4PositionControl3DBackend capped_backend(config);
    (void)capped_backend.run_position(takeoff, dt);
    require_tilt(capped_backend.run_position(forward, dt), air_tilt_rad,
                 "MPC_TILTMAX_LND must be capped at MPC_TILTMAX_AIR");
    require_tilt(capped_backend.run_position(forward, dt), air_tilt_rad,
                 "flight must keep the cap if both limits coincide");

    config.trajectory.takeoff_profile = false;
    config.trajectory.tilt_max_land_rad = land_tilt_rad;
    Px4PositionControl3DBackend disabled_backend(config);
    (void)disabled_backend.run_position(takeoff, dt);
    require_tilt(disabled_backend.run_position(forward, dt), air_tilt_rad,
                 "disabled takeoff profile must use MPC_TILTMAX_AIR");
}

void test_automatic_descent_limit(Px4PositionControl3DBackendConfig config, PositionControl3DState state)
{
    constexpr double dt = 0.0625;
    constexpr double normal_limit = 1.5;
    constexpr double auto_limit = 1.8;
    constexpr double higher_limit = 2.0;
    config.velocity_max_down_mps = normal_limit;
    config.trajectory.enabled = true;
    config.trajectory.velocity_down_mps = 1.5;
    config.velocity_i_z = 0.0;
    config.velocity_d_z = 0.0;
    state.position.z = -15.0;
    // Start in descent so the smoother's initial velocity already exceeds either cap.
    state.velocity.z = 2.5;
    const auto check_limit = [&](const PositionControl3DOutput& output, double expected_limit,
                                 const char* message, double acceleration_ff = 0.0) {
        require(output.debug_thrust_sp.has_value(), "descent limit test requires a thrust setpoint");
        // With no tilt or integral/derivative action, the NED thrust shows the clipped velocity.
        constexpr double gravity = 9.80665;
        const double acceleration = gravity * (1.0 + output.debug_thrust_sp->z / config.hover_thrust);
        const double limited_velocity = state.velocity.z + (acceleration - acceleration_ff) / config.velocity_p_z;
        if (!nearly_equal(limited_velocity, expected_limit)) {
            std::cerr << message << ": expected " << expected_limit << " m/s, got " << limited_velocity << " m/s\n";
            std::exit(EXIT_FAILURE);
        }
    };

    PositionControl3DPositionInput position{};
    position.state = state;
    position.target_position = {0.0, 0.0, -1.0};
    Px4PositionControl3DBackend automatic(config);
    check_limit(automatic.run_position(position, dt), auto_limit, "automatic flight descent limit");

    PositionControl3DVelocityInput velocity{};
    velocity.state = state;
    velocity.target_velocity.z = state.velocity.z;
    check_limit(automatic.run_velocity(velocity, dt), normal_limit, "velocity limit after automatic flight");
    const auto resumed = automatic.run_position(position, dt);
    const auto resumed_setpoint = automatic.smoothed_setpoint();
    require(resumed_setpoint.has_value(), "position control must resume trajectory generation");
    check_limit(resumed, auto_limit, "automatic limit after velocity control", resumed_setpoint->acceleration.z);
    auto bypass = position;
    bypass.feedforward_velocity = Vector3D{};
    check_limit(automatic.run_position(bypass, dt), normal_limit, "feedforward bypass limit after automatic flight");

    auto higher_config = config;
    higher_config.velocity_max_down_mps = higher_limit;
    Px4PositionControl3DBackend higher(higher_config);
    check_limit(higher.run_position(position, dt), higher_limit, "automatic flight with a higher MPC_Z_VEL_MAX_DN");

    constexpr double position_control_period = 0.008;
    auto timed_config = config;
    timed_config.trajectory.update_interval_sec = 0.020;
    Px4PositionControl3DBackend timed(timed_config);
    for (int update = 0; update < 2; ++update) {
        check_limit(timed.run_position(position, position_control_period), normal_limit,
                    "limit before trajectory activation");
    }
    check_limit(timed.run_position(position, position_control_period), auto_limit, "limit on trajectory activation");
    // Position control consumes both held and newly generated setpoints over several trajectory updates.
    for (int update = 0; update < 8; ++update) {
        const auto output = timed.run_position(position, position_control_period);
        const auto setpoint = timed.smoothed_setpoint();
        require(setpoint.has_value(), "timed trajectory must supply a setpoint after activation");
        check_limit(output, auto_limit, "limit between trajectory updates", setpoint->acceleration.z);
    }

    auto takeoff_config = config;
    takeoff_config.trajectory.takeoff_profile = true;
    takeoff_config.trajectory.spoolup_sec = 0.0;
    takeoff_config.trajectory.takeoff_ramp_sec = 2.0 * dt;
    auto takeoff = position;
    takeoff.target_position.z = -20.0;
    takeoff.flight_phase = FlightPhase::Takeoff;
    Px4PositionControl3DBackend takeoff_backend(takeoff_config);
    check_limit(takeoff_backend.run_position(takeoff, dt), auto_limit, "descent limit during takeoff ramp-up");

    auto landing_config = config;
    landing_config.trajectory.landing_profile = true;
    auto landing = position;
    landing.flight_phase = FlightPhase::Landing;
    Px4PositionControl3DBackend landing_backend(landing_config);
    check_limit(landing_backend.run_position(landing, dt), auto_limit, "automatic landing descent limit");

    auto descend_config = config;
    descend_config.trajectory.land_speed_mps = state.velocity.z;
    Px4PositionControl3DBackend descend_backend(descend_config);
    check_limit(descend_backend.run_position(position, dt), auto_limit, "automatic limit before Descend");
    auto descend = position;
    descend.flight_phase = FlightPhase::Descend;
    check_limit(descend_backend.run_position(descend, dt), normal_limit, "Descend limit after automatic flight");

    config.trajectory.enabled = false;
    Px4PositionControl3DBackend disabled(config);
    check_limit(disabled.run_position(position, dt), normal_limit, "position limit with trajectory generation off");

    landing_config.trajectory.jerk_mps3 = 1.0;
    landing_config.trajectory.acceleration_down_mps2 = 1.0;
    Px4PositionControl3DBackend direct_landing(landing_config);
    check_limit(direct_landing.run_position(position, dt), auto_limit, "automatic limit before direct landing");
    // With no horizontal position target, the independent ramp supplies 3 m/s and 1 m/s² on its second update.
    landing.target_position.x = landing.target_position.y = NAN;
    (void)direct_landing.run_position(landing, dt);
    check_limit(direct_landing.run_position(landing, 3.0), normal_limit, "independent landing ramp limit", 1.0);
}

}  // namespace

int main()
{
    Px4PositionControl3DBackendConfig config{};
    config.position_gain_xy = 1.0;
    config.position_gain_z = 1.0;
    config.velocity_p_xy = 2.5;
    config.velocity_i_xy = 0.2;
    config.velocity_d_xy = 0.0;
    config.velocity_p_z = 2.5;
    config.velocity_i_z = 0.2;
    config.velocity_d_z = 0.0;
    config.velocity_max_xy_mps = 2.0;
    config.velocity_max_up_mps = 1.0;
    config.velocity_max_down_mps = 1.0;
    config.tilt_limit_rad = 0.4;
    config.hover_thrust = 0.5;
    config.thrust_min = 0.1;
    config.thrust_max = 0.9;
    config.horizontal_thrust_margin = 0.3;
    config.decouple_horizontal_and_vertical_acceleration = false;

    Px4PositionControl3DBackend backend(config);

    const PositionControl3DState hover_state{
        {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0},
        {},
        0.0
    };

    test_automatic_descent_limit(config, hover_state);

    const PositionControl3DOutput hold = backend.run_position(
        PositionControl3DPositionInput{
            hover_state,
            {0.0, 0.0, 0.0},
            {},
            {},
            0.0,
            0.0
        },
        0.01);

    require(finite_quaternion(hold.target_attitude), "expected finite hover target attitude");
    require(std::isfinite(hold.thrust.body_z), "expected finite hover thrust");
    require(hold.thrust.body_z < 0.0, "expected hover thrust to be upward/negative body-z command");
    require(nearly_equal(hold.thrust.body_z, -1.0, 0.05),
        "expected 3D hover thrust normalized to Hakoniwa convention");
    require(hold.debug_thrust_sp.has_value(), "expected debug thrust vector to be populated");

    PositionControl3DPositionInput tilted_input{
        hover_state,
        {0.0, 0.0, 0.0},
        {},
        Vector3D{2.0, 0.0, 0.0},
        0.0,
        0.0
    };
    backend.reset();
    const PositionControl3DOutput tilted = backend.run_position(tilted_input, 0.01);
    require(
        std::fabs(tilted.thrust.body_z) > std::fabs(hold.thrust.body_z),
        "3D position body_z must be derived from tilted thrust_body magnitude");

    backend.reset();
    const PositionControl3DOutput velocity = backend.run_velocity(
        PositionControl3DVelocityInput{
            hover_state,
            {1.0, 0.0, 0.0},
            {},
            0.0,
            0.0
        },
        0.01);

    require(finite_quaternion(velocity.target_attitude), "expected finite velocity target attitude");
    require(std::isfinite(velocity.thrust.body_z), "expected finite velocity thrust");
    require(velocity.thrust.body_z < 0.0, "expected velocity command to keep upward/negative body-z thrust");
    require(velocity.debug_thrust_sp.has_value(), "expected velocity debug thrust vector to be populated");

    Px4PositionControl3DBackendConfig integral_config = config;
    integral_config.velocity_p_xy = 0.0;
    integral_config.velocity_i_xy = 1.0;
    integral_config.velocity_d_xy = 0.0;
    Px4PositionControl3DBackend short_dt_backend(integral_config);
    Px4PositionControl3DBackend long_dt_backend(integral_config);
    PositionControl3DVelocityInput integral_input{
        hover_state,
        {0.1, 0.0, 0.0},
        {},
        0.0,
        0.0
    };
    (void)short_dt_backend.run_velocity(integral_input, 0.01);
    (void)long_dt_backend.run_velocity(integral_input, 0.04);
    const auto short_dt_output = short_dt_backend.run_velocity(integral_input, 0.01);
    const auto long_dt_output = long_dt_backend.run_velocity(integral_input, 0.04);
    require(short_dt_output.debug_thrust_sp.has_value(), "missing short-dt debug thrust");
    require(long_dt_output.debug_thrust_sp.has_value(), "missing long-dt debug thrust");
    require(
        std::fabs(long_dt_output.debug_thrust_sp->x) >
            std::fabs(short_dt_output.debug_thrust_sp->x) * 3.5,
        "3D position integrator must use call dt_sec");

    Px4PositionControl3DBackendConfig trajectory_config = config;
    trajectory_config.velocity_max_xy_mps = 5.0;
    trajectory_config.trajectory.enabled = true;
    Px4PositionControl3DBackendConfig direct_config = trajectory_config;
    direct_config.trajectory.enabled = false;

    PositionControl3DPositionInput distant_target{};
    distant_target.state = hover_state;
    distant_target.target_position = {30.0, 0.0, 0.0};
    distant_target.target_yaw_rad = M_PI_2;

    Px4PositionControl3DBackend direct_backend(direct_config);
    Px4PositionControl3DBackend smoothed_backend(trajectory_config);
    const auto direct = direct_backend.run_position(distant_target, 0.01);
    const auto smoothed = smoothed_backend.run_position(distant_target, 0.01);
    require(direct.debug_thrust_sp.has_value() && smoothed.debug_thrust_sp.has_value(),
        "trajectory comparison requires thrust setpoints");
    require(std::fabs(smoothed.debug_thrust_sp->x) < std::fabs(direct.debug_thrust_sp->x),
        "enabled trajectory must soften the first position step");
    require(smoothed.target_yaw_rate_rad_sec.has_value(),
        "heading smoothing must publish a yaw-rate target");
    require(*smoothed.target_yaw_rate_rad_sec > 0.0
            && *smoothed.target_yaw_rate_rad_sec <= 20.0 * M_PI / 180.0 * 0.01 + 1e-5,
        "heading smoothing must obey the yaw acceleration limit");

    PositionControl3DPositionInput feedforward = distant_target;
    feedforward.feedforward_velocity = Vector3D{0.2, 0.0, 0.0};
    Px4PositionControl3DBackend feedforward_direct(direct_config);
    Px4PositionControl3DBackend feedforward_smoothed(trajectory_config);
    const auto ff_direct = feedforward_direct.run_position(feedforward, 0.01);
    const auto ff_smoothed = feedforward_smoothed.run_position(feedforward, 0.01);
    require(nearly_equal(ff_direct.debug_thrust_sp->x, ff_smoothed.debug_thrust_sp->x),
        "feedforward position target must bypass trajectory generation");

    PositionControl3DPositionInput partial = distant_target;
    partial.target_position.z = NAN;
    Px4PositionControl3DBackend partial_direct(direct_config);
    Px4PositionControl3DBackend partial_smoothed(trajectory_config);
    const auto nan_direct = partial_direct.run_position(partial, 0.01);
    const auto nan_smoothed = partial_smoothed.run_position(partial, 0.01);
    // PX4 rejects a vertical axis without any setpoint: no thrust setpoint on either side.
    require(!nan_direct.debug_thrust_sp.has_value() && !nan_smoothed.debug_thrust_sp.has_value()
            && nearly_equal(nan_direct.thrust.body_z, nan_smoothed.thrust.body_z),
        "partial position target must bypass trajectory generation");

    smoothed_backend.reset();
    const auto after_reset = smoothed_backend.run_position(distant_target, 0.01);
    require(std::fabs(after_reset.debug_thrust_sp->x) < std::fabs(direct.debug_thrust_sp->x),
        "reset must restart a softened trajectory instead of stepping to the target");
    PositionControl3DVelocityInput zero_velocity{};
    zero_velocity.state = hover_state;
    (void)smoothed_backend.run_velocity(zero_velocity, 0.01);
    const auto after_velocity = smoothed_backend.run_position(distant_target, 0.01);
    require(std::fabs(after_velocity.debug_thrust_sp->x) < std::fabs(direct.debug_thrust_sp->x),
        "run_velocity must restart a softened position trajectory");

    // Turn east while moving north at cruise speed. Integrate the horizontal thrust setpoint
    // as acceleration so the trajectory sees the vehicle move through the turn.
    auto turn_config = trajectory_config;
    turn_config.trajectory.jerk_mps3 = 2.0;
    Px4PositionControl3DBackend turning_backend(turn_config);
    auto turn = distant_target;
    turn.state.velocity.x = 5.0;
    constexpr double turn_dt = 0.01;
    turning_backend.run_position(turn, turn_dt);
    turn.state.position.x += turn.state.velocity.x * turn_dt;
    turn.target_position = {turn.state.position.x, 30.0, 0.0};
    for (int i = 0; i < 200; ++i) {
        const auto output = turning_backend.run_position(turn, turn_dt);
        require(output.debug_thrust_sp.has_value(), "turn requires a thrust setpoint");
        const auto& thrust = *output.debug_thrust_sp;
        const double thrust_to_acceleration = 9.81 / turn_config.hover_thrust;
        turn.state.velocity.x += thrust.x * thrust_to_acceleration * turn_dt;
        turn.state.velocity.y += thrust.y * thrust_to_acceleration * turn_dt;
        turn.state.position.x += turn.state.velocity.x * turn_dt;
        turn.state.position.y += turn.state.velocity.y * turn_dt;
    }
    require(turn.state.velocity.y > 2.75,
        "a right-angle reposition at cruise speed must curve toward the new target");

#ifdef HAKO_ENABLE_GOTO_SPEED_LIMIT
    auto trajectory_response = [&](std::optional<double> speed_limit) {
        Px4PositionControl3DBackend test_backend(trajectory_config);
        PositionControl3DPositionInput test_input = distant_target;
        test_input.horizontal_speed_limit_m_s = speed_limit;
        PositionControl3DOutput result{};
        for (int i = 0; i < 100; ++i) {
            result = test_backend.run_position(test_input, 0.01);
        }
        require(result.debug_thrust_sp.has_value(), "goto-speed test requires thrust setpoint");
        return result.debug_thrust_sp->x;
    };
    const double configured_cruise = trajectory_response(std::nullopt);
    const double explicit_configured_cruise = trajectory_response(trajectory_config.trajectory.cruise_speed_mps);
    const double slow_cruise = trajectory_response(1.0);
    const double max_cruise = trajectory_response(trajectory_config.velocity_max_xy_mps);
    const double above_max_cruise = trajectory_response(100.0);
    require(nearly_equal(configured_cruise, explicit_configured_cruise),
        "an absent goto speed must use MPC_XY_CRUISE");
    require(std::fabs(slow_cruise) < std::fabs(configured_cruise),
        "a low goto speed must slow the trajectory");
    require(nearly_equal(max_cruise, above_max_cruise),
        "a goto speed above MPC_XY_VEL_MAX must be capped");
#endif

    Px4PositionControl3DBackendConfig takeoff_config = trajectory_config;
    takeoff_config.velocity_p_z = 10.0;
    takeoff_config.velocity_max_up_mps = 3.0;
    takeoff_config.trajectory.takeoff_profile = true;
    // Exercise the takeoff profile directly; subscription interval behavior
    // has its own dedicated test.
    takeoff_config.trajectory.update_interval_sec = 0.0;
    takeoff_config.trajectory.spoolup_sec = 1.0;
    takeoff_config.trajectory.takeoff_ramp_sec = 3.0;
    takeoff_config.trajectory.takeoff_speed_mps = 1.5;
    test_takeoff_tilt(takeoff_config, hover_state);
    PositionControl3DPositionInput takeoff_input{};
    takeoff_input.state = hover_state;
    takeoff_input.target_position = {0.0, 0.0, -5.0};

    Px4PositionControl3DBackend takeoff_backend(takeoff_config);
    const auto spool = takeoff_backend.run_position(takeoff_input, 0.01);
    // PX4 PositionControl keeps a 0.001 minimum thrust vector so attitude is
    // defined; normalized by hover_thrust=0.5 this is 0.002.
    require(std::fabs(spool.thrust.body_z) <= 0.0021,
        "takeoff profile must command no thrust during COM_SPOOLUP_TIME");

    Px4PositionControl3DBackendConfig no_takeoff_config = takeoff_config;
    no_takeoff_config.trajectory.takeoff_profile = false;
    Px4PositionControl3DBackend no_takeoff_backend(no_takeoff_config);
    const auto legacy_takeoff = no_takeoff_backend.run_position(takeoff_input, 0.01);
    require(std::fabs(legacy_takeoff.thrust.body_z) > 0.1,
        "takeoff_profile off must preserve ordinary trajectory tracking");

    takeoff_backend.reset();
    const auto spool_after_reset = takeoff_backend.run_position(takeoff_input, 0.01);
    require(std::fabs(spool_after_reset.thrust.body_z) <= 0.0021,
        "reset must allow the takeoff spool-up to start again");

    PositionControl3DPositionInput too_low = takeoff_input;
    too_low.target_position.z = -0.5;
    Px4PositionControl3DBackend threshold_backend(takeoff_config);
    const auto ordinary_low_target = threshold_backend.run_position(too_low, 0.01);
    require(std::fabs(ordinary_low_target.thrust.body_z) > 0.1,
        "a target only 0.5 m above the vehicle must not start takeoff");

    PositionControl3DPositionInput moving = takeoff_input;
    moving.state.velocity.z = -0.2;
    Px4PositionControl3DBackend moving_backend(takeoff_config);
    const auto ordinary_moving = moving_backend.run_position(moving, 0.01);
    require(std::fabs(ordinary_moving.thrust.body_z) > 0.1,
        "vertical speed at the 0.2 m/s boundary must not start takeoff");

    PositionControl3DPositionInput explicit_takeoff = too_low;
    explicit_takeoff.flight_phase = FlightPhase::Takeoff;
    Px4PositionControl3DBackend explicit_backend(takeoff_config);
    const auto explicit_spool = explicit_backend.run_position(explicit_takeoff, 0.01);
    require(std::fabs(explicit_spool.thrust.body_z) <= 0.0021,
        "an explicit Takeoff must start the profile without the legacy height condition");

    // Advance through spool-up and ramp-up before ending the phase. The normal
    // command then exercises the post-takeoff path used by the real caller.
    for (int i = 0; i < 500; ++i) {
        (void)explicit_backend.run_position(explicit_takeoff, 0.01);
    }
    PositionControl3DPositionInput normal_high = takeoff_input;
    normal_high.flight_phase = FlightPhase::Normal;
    const auto after_takeoff = explicit_backend.run_position(normal_high, 0.01);
    require(std::fabs(after_takeoff.thrust.body_z) > 0.1,
        "a phase other than Takeoff must end the explicit takeoff profile");

    Px4PositionControl3DBackend phase_seen_backend(takeoff_config);
    PositionControl3DPositionInput seen = takeoff_input;
    seen.flight_phase = FlightPhase::Landing;
    (void)phase_seen_backend.run_position(seen, 0.01);
    const auto no_inferred_spool = phase_seen_backend.run_position(normal_high, 0.01);
    require(std::fabs(no_inferred_spool.thrust.body_z) > 0.1,
        "legacy takeoff inference must stay disabled after an explicit phase is seen");

    Px4PositionControl3DBackendConfig landing_config = trajectory_config;
    landing_config.trajectory.enabled = false;
    landing_config.trajectory.landing_profile = true;
    landing_config.trajectory.land_speed_mps = 0.7;
    landing_config.trajectory.land_alt2_m = 5.0;
    landing_config.trajectory.land_alt1_m = 10.0;
    landing_config.trajectory.velocity_down_mps = 1.2;
    landing_config.trajectory.jerk_mps3 = 2.0;
    landing_config.trajectory.acceleration_down_mps2 = 1.0;
    PositionControl3DPositionInput landing_input{};
    landing_input.state = hover_state;
    landing_input.state.position.z = -7.0;
    landing_input.target_position = {3.0, -2.0, 0.0};
    landing_input.flight_phase = FlightPhase::Landing;
    Px4PositionControl3DBackend landing_backend(landing_config);
    const auto landing_start = landing_backend.run_position(landing_input, 0.1);
    require(landing_start.debug_thrust_sp.has_value(), "landing profile must produce a thrust setpoint");
    require(nearly_equal(landing_start.debug_thrust_sp->z, -landing_config.hover_thrust),
        "landing starts at hover thrust before the descent ramp advances");
    const auto landing_next = landing_backend.run_position(landing_input, 0.1);
    require(landing_next.debug_thrust_sp->z > landing_start.debug_thrust_sp->z,
        "landing speed must ramp downward from rest under jerk and acceleration limits");

    Px4PositionControl3DBackendConfig landing_off_config = landing_config;
    landing_off_config.trajectory.landing_profile = false;
    Px4PositionControl3DBackend landing_off_backend(landing_off_config);
    const auto landing_off = landing_off_backend.run_position(landing_input, 0.1);
    require(std::fabs(landing_off.debug_thrust_sp->z) > 0.1,
        "landing_profile off must preserve the caller's vertical position target");

    landing_backend.reset();
    const auto landing_after_reset = landing_backend.run_position(landing_input, 0.1);
    require(nearly_equal(landing_after_reset.debug_thrust_sp->z, landing_start.debug_thrust_sp->z),
        "reset must restart landing shaping from zero velocity and acceleration");

    return EXIT_SUCCESS;
}
