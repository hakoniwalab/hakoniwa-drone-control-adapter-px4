#include "hakoniwa/drone/control_adapter/px4_ekf_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <optional>

using namespace hakoniwa::drone::control_adapter;

namespace {

constexpr double pi = 3.14159265358979323846;

struct RunConfig {
    double target_height_m{3.0};
    double pitch_rad{0.0};
    double ground_distance_m{0.01};
    double min_valid_distance_m{0.1};
    std::optional<double> min_range_m{};
    bool send_range{true};
    bool primary_range{false};
    bool biased_baro{false};
    bool range_faults{false};
};

struct Result {
    double final_height_m{0.0};
    double max_fault_height_change_m{0.0};
    bool range_at_16_sec{false};
    bool range_at_end{false};
    bool ground_distance_published{false};
    std::optional<double> ground_distance_at_end_m{};
};

Result simulate(const RunConfig& run)
{
    EkfAdapterConfig config{};
    config.px4_params.ekf2_gps_ctrl = 0;
    if (run.primary_range) {
        config.px4_params.ekf2_rng_ctrl = 2;
        config.px4_params.ekf2_hgt_ref = 2;
    }
    config.px4_params.ekf2_min_rng = run.min_range_m;
    Px4EkfAdapter ekf(config);
    Result result{};
    double ground_z = 0.0;
    double pre_fault_z = 0.0;
    const double c = std::cos(run.pitch_rad);
    const double s = std::sin(run.pitch_rad);

    for (int step = 1; step <= 7000; ++step) {
        const std::uint64_t now = step * 4000ULL;
        const double t = now * 1e-6;
        const bool airborne = t >= 6.0;
        ekf.set_in_air_status(airborne);
        ekf.set_vehicle_at_rest(!airborne);

        double altitude = run.ground_distance_m;
        double acceleration_down = 0.0;
        if (t >= 10.0) {
            altitude = run.target_height_m;
        } else if (airborne) {
            const double phase_rate = pi / 4.0;
            const double phase = phase_rate * (t - 6.0);
            const double half_climb = (run.target_height_m - run.ground_distance_m) / 2.0;
            altitude += half_climb * (1.0 - std::cos(phase));
            acceleration_down = -half_climb * phase_rate * phase_rate * std::cos(phase);
        }

        const double specific_force_down = acceleration_down - 9.80665;
        ekf.push_imu({now, -s * specific_force_down, 0.0, c * specific_force_down, 0.0, 0.0, 0.0}, 0.004);
        if (step % 5 == 0) {
            ekf.push_mag({now, c * 0.22 - s * 0.43, 0.0, s * 0.22 + c * 0.43});
            EkfBaroInput baro{};
            baro.time_usec = now;
            baro.pressure_alt_m = altitude + (run.biased_baro && t >= 12.0 ? 3.0 : 0.0);
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
            baro.pressure_pa = 101325.0 * std::pow(1.0 - 2.25577e-5 * baro.pressure_alt_m, 5.25588);
#endif
            ekf.push_baro(baro);
        }

        const bool stopped = run.range_faults && t >= 23.0;
        if (run.send_range && !stopped && step % 12 == 0) {
            const bool bad_quality = run.range_faults && t >= 18.0 && t < 20.0;
            const bool outlier = run.range_faults && step == 4080;
            const double distance = bad_quality || outlier ? 12.0 : altitude / c;
            const bool invalid = distance < run.min_valid_distance_m || bad_quality;
            ekf.push_range({now, distance, invalid ? 0 : 100, run.min_valid_distance_m, 12.0});
        }

        ekf.update();
        const auto state = ekf.get_estimated_state();
        const double z = state.position_local_ned_m[2];
        if (step == 1400) {
            ground_z = z;
        }
        if (step == 4000) {
            pre_fault_z = z;
            result.range_at_16_sec = state.range_hgt_fused.value_or(false);
        }
        if (run.range_faults && step >= 4000) {
            result.max_fault_height_change_m =
                std::max(result.max_fault_height_change_m, std::abs(z - pre_fault_z));
        }
        result.final_height_m = ground_z - z;
        result.range_at_end = state.range_hgt_fused.value_or(false);
        result.ground_distance_at_end_m = ekf.get_estimator_status().distance_to_ground_m;
        result.ground_distance_published |= result.ground_distance_at_end_m.has_value();
    }
    return result;
}

void require(bool condition, const char* error)
{
    if (!condition) {
        std::cerr << error << '\n';
        std::exit(EXIT_FAILURE);
    }
}

}  // namespace

int main()
{
    require(Px4EkfAdapter{}.supports_range(), "PX4 must advertise range support");
    RunConfig baro_comparison{};
    baro_comparison.primary_range = true;
    baro_comparison.biased_baro = true;
    baro_comparison.send_range = false;
    const auto baro_only = simulate(baro_comparison);
    baro_comparison.send_range = true;
    const auto with_range = simulate(baro_comparison);
    require(!baro_only.range_at_end && baro_only.final_height_m > 5.0,
            "without a range sensor the 3 m barometer offset must affect the estimate");
    require(!baro_only.ground_distance_published, "the EKF must not publish ground distance without range samples");
    require(with_range.range_at_end && std::abs(with_range.final_height_m - 3.0) < 0.4,
            "range aiding must keep the estimate near 3 m with a biased barometer");
    // A range height reference can fuse height without validating terrain. Use the default
    // height reference to exercise PX4's separate terrain estimate.
    const auto terrain = simulate(RunConfig{});
    require(terrain.ground_distance_at_end_m && std::abs(*terrain.ground_distance_at_end_m - 3.0) < 0.05,
            "the EKF must publish the valid estimated ground distance");

    RunConfig defaults{};
    defaults.target_height_m = 10.0;
    require(!simulate(defaults).range_at_end, "default range height aiding must be off at 10 m");

    RunConfig tilted{};
    tilted.pitch_rad = pi / 12.0;
    tilted.primary_range = true;
    const auto corrected = simulate(tilted);
    require(corrected.range_at_end && std::abs(corrected.final_height_m - 3.0) < 0.05,
            "PX4 must correct the slant range at 15 degrees of pitch");

    tilted.range_faults = true;
    const auto faults = simulate(tilted);
    require(faults.range_at_16_sec && !faults.range_at_end,
            "range aiding must be active before the outlier and time out without samples");
    require(faults.max_fault_height_change_m < 0.05,
            "one outlier, zero-quality samples and a stopped sensor must not upset height");

    RunConfig below_valid_range{};
    below_valid_range.primary_range = true;
    below_valid_range.ground_distance_m = 0.2;
    below_valid_range.min_valid_distance_m = 0.4;
    below_valid_range.target_height_m = below_valid_range.ground_distance_m + 3.0;
    const auto default_ground = simulate(below_valid_range);
    below_valid_range.min_range_m = below_valid_range.ground_distance_m;
    const auto configured_ground = simulate(below_valid_range);
    std::cout << "3 m climb from below the valid range: " << default_ground.final_height_m
              << " m with defaults, " << configured_ground.final_height_m << " m with configured ground range\n";
    require(configured_ground.range_at_end && std::abs(configured_ground.final_height_m - 3.0) < 0.05,
            "the configured ground range must preserve the takeoff height estimate");
    require(default_ground.range_at_end && default_ground.final_height_m > 3.1,
            "the legacy ground range must overestimate the climb in this setup");

    below_valid_range.send_range = false;
    const auto no_sensor_configured = simulate(below_valid_range);
    below_valid_range.min_range_m.reset();
    const auto no_sensor_default = simulate(below_valid_range);
    require(!no_sensor_configured.range_at_end
                && no_sensor_configured.final_height_m == no_sensor_default.final_height_m,
            "the configured ground range must have no effect without range samples");

    std::cout << "3 m hover after barometer offset: " << baro_only.final_height_m
              << " m without range, " << with_range.final_height_m << " m with range\n"
              << "15 degree pitch: " << corrected.final_height_m
              << " m; maximum height change during range faults: "
              << faults.max_fault_height_change_m << " m\n";
}
