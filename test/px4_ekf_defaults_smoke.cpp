#include "EKF/common.h"
#include "EKF/ekf.h"

#include <cmath>
#include <cstdlib>
#include <iostream>

// Read-only test access to the wrapped EKF parameter handle. Production visibility is unchanged.
#define private public
#include "hakoniwa/drone/control_adapter/px4_ekf_adapter.hpp"
#undef private

using namespace hakoniwa::drone::control_adapter;

namespace {

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << message << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

bool nearly_equal(double left, double right, double tolerance = 1e-7)
{
    return std::fabs(left - right) <= tolerance;
}

void require_library_defaults(const parameters& actual, const parameters& expected)
{
    require(nearly_equal(actual.ekf2_delay_max, expected.ekf2_delay_max), "OFF: EKF2_DELAY_MAX changed");
    require(nearly_equal(actual.ekf2_acc_b_noise, expected.ekf2_acc_b_noise), "OFF: EKF2_ACC_B_NOISE changed");
    require(nearly_equal(actual.ekf2_gnd_eff_dz, expected.ekf2_gnd_eff_dz), "OFF: EKF2_GND_EFF_DZ changed");
    require(nearly_equal(actual.ekf2_req_hdrift, expected.ekf2_req_hdrift), "OFF: EKF2_REQ_HDRIFT changed");
    require(nearly_equal(actual.ekf2_req_vdrift, expected.ekf2_req_vdrift), "OFF: EKF2_REQ_VDRIFT changed");
    require(actual.ekf2_mag_check == expected.ekf2_mag_check, "OFF: EKF2_MAG_CHECK changed");
    require(nearly_equal(actual.ekf2_gyr_b_lim, expected.ekf2_gyr_b_lim), "OFF: EKF2_GYR_B_LIM changed");
}

void require_expected_defaults(const parameters& actual)
{
#ifdef EXPECT_PX4_EKF_DEFAULTS
    require(nearly_equal(actual.ekf2_delay_max, 200.0), "ON: EKF2_DELAY_MAX is not PX4's default");
    require(nearly_equal(actual.ekf2_acc_b_noise, 0.003), "ON: EKF2_ACC_B_NOISE is not PX4's default");
    require(nearly_equal(actual.ekf2_gnd_eff_dz, 4.0), "ON: EKF2_GND_EFF_DZ is not PX4's default");
    require(nearly_equal(actual.ekf2_req_hdrift, 0.1), "ON: EKF2_REQ_HDRIFT is not PX4's default");
    require(nearly_equal(actual.ekf2_req_vdrift, 0.2), "ON: EKF2_REQ_VDRIFT is not PX4's default");
    require(actual.ekf2_mag_check == 1, "ON: EKF2_MAG_CHECK is not PX4's default");
    require(nearly_equal(actual.ekf2_gyr_b_lim, 0.15), "ON: EKF2_GYR_B_LIM is not PX4's default");
    require(actual.ekf2_rng_ctrl == 1, "EKF2_RNG_CTRL must default to conditional");
    require(nearly_equal(actual.ekf2_rng_delay, 5.0), "EKF2_RNG_DELAY must default to 5 ms");
    require(nearly_equal(actual.ekf2_rng_noise, 0.1), "EKF2_RNG_NOISE must default to 0.1 m");
    require(nearly_equal(actual.ekf2_rng_gate, 5.0), "EKF2_RNG_GATE must default to 5");
    require(nearly_equal(actual.ekf2_rng_qlty_t, 1.0), "EKF2_RNG_QLTY_T must default to 1 s");
    require(nearly_equal(actual.ekf2_rng_k_gate, 1.0), "EKF2_RNG_K_GATE must default to 1");
    require(nearly_equal(actual.ekf2_rng_sfe, 0.05), "EKF2_RNG_SFE must default to 0.05");
    require(nearly_equal(actual.ekf2_rng_a_hmax, 5.0), "EKF2_RNG_A_HMAX must default to 5 m");
    require(nearly_equal(actual.ekf2_rng_a_vmax, 1.0), "EKF2_RNG_A_VMAX must default to 1 m/s");
    require(actual.rng_pos_body.norm() == 0.f, "EKF2_RNG_POS_X/Y/Z must default to zero");
    require(nearly_equal(actual.ekf2_rng_fog, 3.0), "EKF2_RNG_FOG must default to 3 m");
    require(nearly_equal(actual.ekf2_min_rng, 0.01), "EKF2_MIN_RNG must default to 0.01 m");
#else
    const parameters library_defaults{};
    require_library_defaults(actual, library_defaults);
#endif
}

const parameters& params(const Px4EkfAdapter& adapter)
{
    return *adapter.ekf_->getParamHandle();
}

void initialize(Px4EkfAdapter& adapter, std::uint64_t time_usec)
{
    EkfImuInput input{};
    input.time_usec = time_usec;
    input.zacc_mps2 = -9.81;
    adapter.push_imu(input, 0.004);
}

} // namespace

int main()
{
    EkfAdapterConfig config{};
    config.px4_params.ekf2_req_eph = 42.0;
    Px4EkfAdapter adapter(config);

    require(adapter.sensor_data_types_.imu == sensor_data_type::kExact
            && adapter.sensor_data_types_.gps == sensor_data_type::kExact,
        "EKF sensor data types must default to exact");
    adapter.set_sensor_data_types(
        {sensor_data_type::kImuFifoInt16, sensor_data_type::kMavlinkHilGps});
    require(adapter.sensor_data_types_.imu == sensor_data_type::kImuFifoInt16
            && adapter.sensor_data_types_.gps == sensor_data_type::kMavlinkHilGps,
        "EKF did not retain configured sensor data types");
    bool unsupported_rejected = false;
    try { adapter.set_sensor_data_types({"bad", sensor_data_type::kExact}); }
    catch (const std::runtime_error&) { unsupported_rejected = true; }
    require(unsupported_rejected, "EKF accepted an unsupported sensor data type");

    require_expected_defaults(params(adapter));
    initialize(adapter, 1'000'000);
    require(nearly_equal(params(adapter).ekf2_req_eph, 42.0),
        "configured EKF value must override the defaults during initialization");
    require_expected_defaults(params(adapter));

    adapter.reset();
    require_expected_defaults(params(adapter));
    initialize(adapter, 2'000'000);
    require(nearly_equal(params(adapter).ekf2_req_eph, 42.0),
        "configured EKF value must be restored after reset and initialization");
    require_expected_defaults(params(adapter));
    config.px4_params.ekf2_rng_delay = 250.0;
    config.px4_params.ekf2_rng_pos_z = 0.05;
    config.px4_params.ekf2_min_rng = 0.2;
    adapter.set_config(config);
    adapter.reset();
    initialize(adapter, 3'000'000);
    require(nearly_equal(params(adapter).ekf2_rng_delay, 250.0),
        "range delay must be applied on initialization");
    require(nearly_equal(params(adapter).ekf2_delay_max, 250.0),
        "the observation buffer must accommodate the configured range delay");
    require(nearly_equal(params(adapter).rng_pos_body(2), 0.05),
        "the EKF must receive the configured range mounting offset");
    require(nearly_equal(params(adapter).ekf2_min_rng, 0.2),
        "the EKF must receive the configured on-ground range");
    return EXIT_SUCCESS;
}
