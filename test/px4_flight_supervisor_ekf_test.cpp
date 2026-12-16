// Px4FlightSupervisor on the real PX4 EKF: the GPS stops in a hover, EKF2 gives up the position, and
// the supervisor descends.
#include "hakoniwa/drone/control_adapter/px4_ekf_adapter.hpp"
#include "hakoniwa/drone/control_adapter/px4_flight_supervisor.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>

using namespace hakoniwa::drone::control_adapter;

namespace {

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "px4_flight_supervisor_ekf_test: " << message << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

}  // namespace

int main()
{
    Px4EkfAdapter ekf;
    ekf.set_config(EkfAdapterConfig{});
    ekf.set_armed_status(false);
    ekf.set_in_air_status(false);
    ekf.set_vehicle_at_rest(true);
    Px4FlightSupervisor supervisor({}, [&ekf] { return ekf.get_estimator_status(); });

    constexpr double arm_sec = 40.0;
    constexpr double gps_stop_sec = 60.0;
    double position_lost_sec = 0.0;
    double descend_sec = 0.0;
    FlightSupervisorOutput output{};
    for (int step = 1; step <= 20000 && descend_sec == 0.0; ++step) {
        const std::uint64_t now = static_cast<std::uint64_t>(step) * 4000;
        const double t = now / 1e6;
        const bool flying = t >= arm_sec;
        ekf.set_armed_status(flying);
        ekf.set_in_air_status(flying);
        ekf.set_vehicle_at_rest(!flying);
        // A hover that moves a little: 0.1 m/s^2 at 1 Hz.
        const double shake = flying ? 0.1 * std::sin(2.0 * 3.14159265358979 * t) : 0.0;
        ekf.push_imu(EkfImuInput{now, shake, 0.0, -9.80665, 0.0, 0.0, 0.0}, 0.004);
        if (step % 5 == 0) {
            ekf.push_mag(EkfMagInput{now, 0.22, 0.0, 0.43});
            EkfBaroInput baro{};
            baro.time_usec = now;
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
            baro.pressure_pa = 101325.0;
#endif
            ekf.push_baro(baro);
        }
        if (step % 50 == 0 && t < gps_stop_sec) {
            EkfHilGpsInput gps{};
            gps.time_usec = now;
            gps.fix_type = 3;
            gps.lat_deg = 35.681236;
            gps.lon_deg = 139.767125;
            gps.alt_m = 40.0;
            gps.satellites_visible = 16;
            gps.eph_m = 0.5;
            gps.epv_m = 0.8;
            gps.sacc_mps = 0.2;
            ekf.push_gps(gps);
        }
        ekf.update();

        FlightSupervisorInput input{};
        input.time_usec = now;
        input.armed = flying;
        input.in_air = flying;
        input.estimate = ekf.get_estimated_state();
        output = supervisor.update(input);
        if (t < gps_stop_sec) {
            require(output.active_mode == ActiveFlightMode::Normal, "the flight must be normal while the GPS works");
            require(t < gps_stop_sec - 1.0 || input.estimate.local_position_valid, "the EKF did not align");
        }
        if (t > gps_stop_sec && position_lost_sec == 0.0 && !input.estimate.local_position_valid) {
            position_lost_sec = t;
        }
        if (output.active_mode != ActiveFlightMode::Normal) {
            descend_sec = t;
        }
    }
    std::cout << "GPS stop -> position invalid " << position_lost_sec - gps_stop_sec << " s -> "
              << output.native_mode << " " << descend_sec - position_lost_sec << " s" << std::endl;
    require(position_lost_sec > 0.0 && descend_sec >= position_lost_sec, "the position must be lost first");
    require(descend_sec - position_lost_sec <= 0.13, "the decision must follow the next health check");
    require(output.active_mode == ActiveFlightMode::Descend && output.reason == FlightModeReason::PositionInvalid,
        "a lost GPS must descend");
    std::cout << "px4_flight_supervisor_ekf_test: PASS" << std::endl;
    return EXIT_SUCCESS;
}
