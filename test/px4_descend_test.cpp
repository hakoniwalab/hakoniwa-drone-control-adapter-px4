// FlightPhase::Descend of the 3D position backend (PX4's FlightTaskDescend), on a point mass.
#include "hakoniwa/drone/control_adapter/px4_position_control_3d_backend.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace hakoniwa::drone::control_adapter;

namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kDt = 0.004;

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "px4_descend_test: " << message << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

Px4PositionControl3DBackendConfig make_config(bool profiles)
{
    Px4PositionControl3DBackendConfig c{};
    c.position_gain_xy = 0.95;
    c.position_gain_z = 1.0;
    c.velocity_p_xy = 1.8;
    c.velocity_i_xy = 0.4;
    c.velocity_d_xy = 0.2;
    c.velocity_p_z = 4.0;
    c.velocity_i_z = 2.0;
    c.velocity_max_xy_mps = 12.0;
    c.velocity_max_up_mps = 3.0;
    c.velocity_max_down_mps = 1.5;
    c.tilt_limit_rad = 0.78;
    c.hover_thrust = 0.5;
    c.thrust_min = 0.12;
    c.thrust_max = 1.0;
    c.horizontal_thrust_margin = 0.3;
    c.trajectory.enabled = profiles;
    c.trajectory.takeoff_profile = profiles;
    c.trajectory.landing_profile = profiles;
    return c;
}

double tilt_rad(const AttitudeQuaternion& q)
{
    return std::acos(std::fmax(-1.0, std::fmin(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y))));
}

double yaw_rad(const AttitudeQuaternion& q)
{
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

struct Plant {
    double z{-10.0};
    double vz{0.0};
    double yaw{0.4};
    PositionControl3DOutput output{};

    void fly(Px4PositionControl3DBackend& backend, FlightPhase phase, double seconds, double target_z, bool good_xy)
    {
        for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i) {
            PositionControl3DPositionInput input{};
            const double xy = good_xy ? 0.0 : kNan;
            input.state.position = {good_xy ? 0.0 : 1e6, xy, z};
            input.state.velocity = {good_xy ? 0.0 : -50.0, xy, vz};
            input.state.yaw_rad = yaw;
            input.target_position = {xy, xy, target_z};
            input.flight_phase = phase;
            output = backend.run_position(input, kDt);
            const double thrust = std::isfinite(vz) ? -output.thrust.body_z : 0.0;
            require(std::isfinite(thrust) && std::isfinite(output.target_attitude.w), "the output must be finite");
            const double az = 9.80665 * (1.0 - thrust * std::cos(tilt_rad(output.target_attitude)));
            vz += az * kDt;
            z += vz * kDt;
            if (z > 0.0) {  // the ground
                z = 0.0;
                vz = 0.0;
            }
        }
    }
};

}  // namespace

int main()
{
    for (const bool profiles : {false, true}) {
        Px4PositionControl3DBackend backend(make_config(profiles));
        Plant plant;
        plant.z = 0.0;
        plant.fly(backend, FlightPhase::Takeoff, 15.0, -10.0, true);
        plant.fly(backend, FlightPhase::Normal, 5.0, -10.0, true);
        require(std::fabs(plant.z + 10.0) < 0.2, "the hover before the test failed");

        // The horizontal state and target are unusable (far off and NaN): they must not matter.
        plant.yaw = 0.4;
        plant.fly(backend, FlightPhase::Descend, kDt, kNan, false);
        require(tilt_rad(plant.output.target_attitude) < 1e-4, "Descend must be level");
        plant.yaw = 0.5;  // the vehicle turns: the heading of the start stays the target
        plant.fly(backend, FlightPhase::Descend, 4.0, kNan, false);
        std::cout << "descend speed " << plant.vz << " m/s, height " << -plant.z << " m" << std::endl;
        require(std::fabs(plant.vz - 0.7) < 0.02, "Descend must reach MPC_LAND_SPEED");
        require(tilt_rad(plant.output.target_attitude) < 1e-4, "Descend must stay level");
        require(std::fabs(yaw_rad(plant.output.target_attitude) - 0.4) < 1e-4, "Descend must hold the heading");

        // The position is back: the next phase flies from the vehicle's state.
        const double target = plant.z;
        plant.fly(backend, FlightPhase::Normal, 8.0, target, true);
        require(std::fabs(plant.z - target) < 0.2 && std::fabs(plant.vz) < 0.05, "the flight after Descend failed");
    }

    // Without a vertical velocity PX4 descends with a constant 0.3 m/s^2.
    Px4PositionControl3DBackend backend(make_config(false));
    PositionControl3DPositionInput input{};
    input.state.position = {kNan, kNan, kNan};
    input.state.velocity = {kNan, kNan, kNan};
    input.flight_phase = FlightPhase::Descend;
    const auto output = backend.run_position(input, kDt);
    const double expected = (9.80665 - 0.3) / 9.80665;
    require(std::fabs(-output.thrust.body_z - expected) < 1e-3, "the descent acceleration must be 0.3 m/s^2");
    std::cout << "px4_descend_test: PASS" << std::endl;
    return EXIT_SUCCESS;
}
