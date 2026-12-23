#include "hakoniwa/drone/control_adapter/px4_ekf_adapter.hpp"

#include "EKF/common.h"
#include "EKF/ekf.h"
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
#include <lib/atmosphere/atmosphere.h>
#endif

#include <algorithm>
#include <cmath>
#include <limits>

namespace hakoniwa::drone::control_adapter {

float clamp_non_negative(double value)
{
    return static_cast<float>((value < 0.0) ? 0.0 : value);
}

Px4EkfAdapter::Px4EkfAdapter(const EkfAdapterConfig& config)
    : config_(config)
{
    reset();
}

Px4EkfAdapter::~Px4EkfAdapter()
{
    delete ekf_;
    ekf_ = nullptr;
}

// The EKF library's own defaults (EKF/common.h) differ from PX4's parameter defaults (the EKF2_*
// parameters PX4 loads), which are what PX4 runs with. Start from PX4's, as PX4 SITL does; the
// configured parameters are applied over them. Only the fields this EKF build compiles are set.
void apply_px4_parameter_defaults(::parameters& params)
{
    params.ekf2_delay_max = 200.f;     // EKF2_DELAY_MAX (library 110)
    params.ekf2_acc_b_noise = 3.0e-3f; // EKF2_ACC_B_NOISE (library 1e-2)
    params.ekf2_gnd_eff_dz = 4.f;      // EKF2_GND_EFF_DZ
    params.ekf2_req_hdrift = 0.1f;     // EKF2_REQ_HDRIFT
    params.ekf2_req_vdrift = 0.2f;     // EKF2_REQ_VDRIFT
    params.ekf2_mag_check = 1;         // EKF2_MAG_CHECK
    params.ekf2_gyr_b_lim = 0.15f;     // EKF2_GYR_B_LIM (library 0.4)
    params.ekf2_rng_sfe = 0.05f;      // EKF2_RNG_SFE (library 0)
    params.ekf2_rng_fog = 3.0f;       // EKF2_RNG_FOG (library 0)
    params.ekf2_min_rng = 0.01f;      // EKF2_MIN_RNG (library 0.1)
}

void Px4EkfAdapter::reset()
{
    delete ekf_;
    ekf_ = new ::Ekf();
    apply_px4_parameter_defaults(*ekf_->getParamHandle());
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
    set_sensor_model_v2_config(sensor_model_v2_);
    baro_pressure_sum_pa_ = 0.0;
    baro_time_sum_usec_ = 0;
    baro_sample_count_ = 0;
    baro_last_publication_usec_ = 0;
#endif
    initialized_ = false;
    last_input_time_usec_ = 0;
    last_imu_time_usec_ = 0;
}

void Px4EkfAdapter::set_config(const EkfAdapterConfig& config)
{
    config_ = config;
}

void Px4EkfAdapter::set_sensor_delays_ms(double gps_delay_ms, double baro_delay_ms)
{
    gps_delay_ms_ = std::max(0.0, gps_delay_ms);
    baro_delay_ms_ = std::max(0.0, baro_delay_ms);
    if (initialized_) {
        ekf_->getParamHandle()->ekf2_baro_delay = static_cast<float>(baro_delay_ms_);
    }
}

void Px4EkfAdapter::set_sensor_data_types(const Px4SensorDataTypes& types)
{
    validate_px4_sensor_data_types(types);
    sensor_data_types_ = types;
}

#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
void Px4EkfAdapter::set_sensor_model_v2_config(const Px4SensorModelV2Config& config)
{
    // [SEN-COM-340] Pass IMU and GPS mount offsets into the PX4 EKF path.
    sensor_model_v2_ = config;
    if (ekf_) {
        const matrix::Vector3f imu_position(
            static_cast<float>(config.imu_position_body_m[0]),
            static_cast<float>(config.imu_position_body_m[1]),
            static_cast<float>(config.imu_position_body_m[2]));
        ekf_->getParamHandle()->imu_pos_body = imu_position;
        ekf_->output_predictor().set_imu_offset(imu_position);
    }
}
#endif

void Px4EkfAdapter::set_armed_status(bool armed)
{
    // PX4 EKF2 exposes in-air and at-rest status, but no independent arming
    // input at this adapter boundary. Keep the generic state explicit without
    // incorrectly mapping it to a different EKF2 flag.
    (void)armed;
}

void Px4EkfAdapter::set_in_air_status(bool in_air)
{
    if (!ekf_) {
        return;
    }
    ekf_->set_in_air_status(in_air);
}

void Px4EkfAdapter::set_vehicle_at_rest(bool at_rest)
{
    if (!ekf_) {
        return;
    }
    ekf_->set_vehicle_at_rest(at_rest);
}

static void apply_range_parameters(::parameters& params, const EkfAdapterConfig::Px4EkfParams& config)
{
    const auto apply = [](float& param, const std::optional<double>& value) {
        if (value) {
            param = static_cast<float>(*value);
        }
    };
    if (config.ekf2_rng_ctrl) {
        params.ekf2_rng_ctrl = *config.ekf2_rng_ctrl;
    }
    apply(params.ekf2_rng_delay, config.ekf2_rng_delay);
    apply(params.ekf2_rng_noise, config.ekf2_rng_noise);
    apply(params.ekf2_rng_gate, config.ekf2_rng_gate);
    apply(params.ekf2_rng_qlty_t, config.ekf2_rng_qlty_t);
    apply(params.ekf2_rng_k_gate, config.ekf2_rng_k_gate);
    apply(params.ekf2_rng_sfe, config.ekf2_rng_sfe);
    apply(params.ekf2_rng_a_hmax, config.ekf2_rng_a_hmax);
    apply(params.ekf2_rng_a_vmax, config.ekf2_rng_a_vmax);
    apply(params.rng_pos_body(0), config.ekf2_rng_pos_x);
    apply(params.rng_pos_body(1), config.ekf2_rng_pos_y);
    apply(params.rng_pos_body(2), config.ekf2_rng_pos_z);
    apply(params.ekf2_rng_fog, config.ekf2_rng_fog);
    apply(params.ekf2_min_rng, config.ekf2_min_rng);
}

void Px4EkfAdapter::ensure_initialized(std::uint64_t time_usec)
{
    if (initialized_) {
        return;
    }

    auto* params = ekf_->getParamHandle();
    apply_range_parameters(*params, config_.px4_params);
    // EKF2 sizes its buffers for the largest configured sensor delay.
    params->ekf2_delay_max = static_cast<float>(std::max({
        static_cast<double>(params->ekf2_delay_max), gps_delay_ms_, baro_delay_ms_,
        static_cast<double>(params->ekf2_rng_delay)}));
    ekf_->init(time_usec);
    apply_sensor_policy();
    ekf_->set_in_air_status(false);
    ekf_->set_vehicle_at_rest(true);
    initialized_ = true;
}

void Px4EkfAdapter::apply_sensor_policy()
{
    auto* fusion = ekf_->getFusionControlHandle();
    fusion->gps.available = true;
    fusion->gps.enabled = true;
    fusion->baro.available = true;
    fusion->baro.enabled = true;
    fusion->mag.available = true;
    fusion->mag.enabled = true;

    auto* params = ekf_->getParamHandle();
    if (baro_delay_ms_ > 0.0) {
        params->ekf2_baro_delay = static_cast<float>(baro_delay_ms_);
    }
    params->ekf2_mag_decl = static_cast<float>(config_.mag_declination_deg);
    params->ekf2_decl_type = static_cast<int32_t>(GeoDeclinationMask::SAVE_GEO_DECL);

    const auto& px4 = config_.px4_params;
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
    // [SEN-COM-340] Rotate IMU measurements back to body axes before EKF input.
    set_sensor_model_v2_config(sensor_model_v2_);
#endif
    if (px4.ekf2_gps_ctrl) {
        params->ekf2_gps_ctrl = *px4.ekf2_gps_ctrl;
    }
    if (px4.ekf2_gps_check) {
        params->ekf2_gps_check = *px4.ekf2_gps_check;
    }
    if (px4.ekf2_req_eph) {
        params->ekf2_req_eph = static_cast<float>(*px4.ekf2_req_eph);
    }
    if (px4.ekf2_req_epv) {
        params->ekf2_req_epv = static_cast<float>(*px4.ekf2_req_epv);
    }
    if (px4.ekf2_req_sacc) {
        params->ekf2_req_sacc = static_cast<float>(*px4.ekf2_req_sacc);
    }
    if (px4.ekf2_req_nsats) {
        params->ekf2_req_nsats = *px4.ekf2_req_nsats;
    }
    if (px4.ekf2_req_pdop) {
        params->ekf2_req_pdop = static_cast<float>(*px4.ekf2_req_pdop);
    }
    if (px4.ekf2_req_fix) {
        params->ekf2_req_fix = *px4.ekf2_req_fix;
    }
    if (px4.ekf2_gps_p_noise) {
        params->ekf2_gps_p_noise = static_cast<float>(*px4.ekf2_gps_p_noise);
    }
    if (px4.ekf2_gps_v_noise) {
        params->ekf2_gps_v_noise = static_cast<float>(*px4.ekf2_gps_v_noise);
    }
    if (px4.ekf2_gps_p_gate) {
        params->ekf2_gps_p_gate = static_cast<float>(*px4.ekf2_gps_p_gate);
    }
    if (px4.ekf2_gps_v_gate) {
        params->ekf2_gps_v_gate = static_cast<float>(*px4.ekf2_gps_v_gate);
    }
    if (px4.ekf2_hgt_ref) {
        params->ekf2_hgt_ref = *px4.ekf2_hgt_ref;
    }
    if (px4.ekf2_baro_ctrl) {
        params->ekf2_baro_ctrl = *px4.ekf2_baro_ctrl;
    }
    if (px4.ekf2_baro_noise) {
        params->ekf2_baro_noise = static_cast<float>(*px4.ekf2_baro_noise);
    }
    if (px4.ekf2_baro_gate) {
        params->ekf2_baro_gate = static_cast<float>(*px4.ekf2_baro_gate);
    }
    if (px4.ekf2_mag_decl) {
        params->ekf2_mag_decl = static_cast<float>(*px4.ekf2_mag_decl);
    }
    if (px4.ekf2_decl_type) {
        params->ekf2_decl_type = *px4.ekf2_decl_type;
    }
    if (px4.ekf2_mag_type) {
        params->ekf2_mag_type = static_cast<MagFuseType>(*px4.ekf2_mag_type);
    }
    if (px4.ekf2_head_noise) {
        params->ekf2_head_noise = static_cast<float>(*px4.ekf2_head_noise);
    }
    if (px4.ekf2_hdg_gate) {
        params->ekf2_hdg_gate = static_cast<float>(*px4.ekf2_hdg_gate);
    }
    if (px4.ekf2_mag_noise) {
        params->ekf2_mag_noise = static_cast<float>(*px4.ekf2_mag_noise);
    }
    if (px4.ekf2_mag_gate) {
        params->ekf2_mag_gate = static_cast<float>(*px4.ekf2_mag_gate);
    }
}

void Px4EkfAdapter::push_imu(const EkfImuInput& exact_input, double dt_sec)
{
    EkfImuInput input = px4_imu_input(exact_input, sensor_data_types_.imu);
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
    // [SEN-COM-340] Rotate magnetic measurements back to body axes before EKF input.
    const auto gyro = rotate_sensor_to_body(sensor_model_v2_,
        {input.xgyro_rad_s, input.ygyro_rad_s, input.zgyro_rad_s});
    // [SEN-ACC-300] The accelerometer as PX4 corrects it: CAL_ACC0_* (0 and 1 unless written), then the rotation.
    const auto accel = correct_accel_sensor_to_body(sensor_model_v2_,
        {input.xacc_mps2, input.yacc_mps2, input.zacc_mps2});
    input.xgyro_rad_s = gyro[0];
    input.ygyro_rad_s = gyro[1];
    input.zgyro_rad_s = gyro[2];
    input.xacc_mps2 = accel[0];
    input.yacc_mps2 = accel[1];
    input.zacc_mps2 = accel[2];
    input.accel_clipping = rotate_clipping_to_body(sensor_model_v2_, input.accel_clipping);
#endif
    if (!std::isfinite(dt_sec) || dt_sec <= 0.0 || dt_sec > 1.0) {
        return;
    }

    ensure_initialized(input.time_usec);
    last_input_time_usec_ = input.time_usec;
    last_imu_time_usec_ = input.time_usec;

    estimator::imuSample imu{};
    imu.time_us = input.time_usec;
    imu.delta_ang = matrix::Vector3f(
        static_cast<float>(input.xgyro_rad_s * dt_sec),
        static_cast<float>(input.ygyro_rad_s * dt_sec),
        static_cast<float>(input.zgyro_rad_s * dt_sec));
    imu.delta_vel = matrix::Vector3f(
        static_cast<float>(input.xacc_mps2 * dt_sec),
        static_cast<float>(input.yacc_mps2 * dt_sec),
        static_cast<float>(input.zacc_mps2 * dt_sec));
    imu.delta_ang_dt = static_cast<float>(dt_sec);
    imu.delta_vel_dt = static_cast<float>(dt_sec);
    for (std::size_t axis = 0; axis < input.accel_clipping.size(); ++axis) {
        imu.delta_vel_clipping[axis] = input.accel_clipping[axis];
    }
    ekf_->setIMUData(imu);
}

void Px4EkfAdapter::push_mag(const EkfMagInput& input)
{
    ensure_initialized(input.time_usec);
    last_input_time_usec_ = input.time_usec;

    estimator::magSample mag{};
    mag.time_us = input.time_usec;
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
    const auto body = correct_mag_sensor_to_body(sensor_model_v2_,
        {input.xmag_gauss, input.ymag_gauss, input.zmag_gauss});
    mag.mag = matrix::Vector3f(body[0], body[1], body[2]);
#else
    mag.mag = matrix::Vector3f(
        static_cast<float>(input.xmag_gauss),
        static_cast<float>(input.ymag_gauss),
        static_cast<float>(input.zmag_gauss));
#endif
    ekf_->setMagData(mag);
}

void Px4EkfAdapter::push_baro(const EkfBaroInput& input)
{
    ensure_initialized(input.time_usec);
    last_input_time_usec_ = input.time_usec;

#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
    // [SEN-BAR-325] As PX4 SITL's sensors module (VehicleAirData): average the pressure samples, publish at
    // SENS_BARO_RATE with the mean sample time, and turn the mean pressure into a height against SENS_BARO_QNH
    // with PX4's atmosphere library. The temperature only feeds the air density there, which EKF2 does not use.
    baro_pressure_sum_pa_ += input.pressure_pa;
    baro_time_sum_usec_ += input.time_usec;
    ++baro_sample_count_;
    const auto interval_usec = static_cast<std::uint64_t>(1e6 / sensor_model_v2_.baro_rate_hz);
    const std::uint64_t mean_time_usec = baro_time_sum_usec_ / baro_sample_count_;
    if (mean_time_usec < baro_last_publication_usec_ + interval_usec && baro_last_publication_usec_ != 0) {
        return;
    }
    const float mean_pressure_pa = static_cast<float>(baro_pressure_sum_pa_ / baro_sample_count_);
    estimator::baroSample baro{};
    baro.time_us = mean_time_usec;
    baro.hgt = atmosphere::getAltitudeFromPressure(mean_pressure_pa,
        static_cast<float>(sensor_model_v2_.baro_qnh_hpa * 100.0));
    ekf_->setBaroData(baro);
    baro_last_publication_usec_ = mean_time_usec;
    baro_pressure_sum_pa_ = 0.0;
    baro_time_sum_usec_ = 0;
    baro_sample_count_ = 0;
#else
    estimator::baroSample baro{};
    baro.time_us = input.time_usec;
    baro.hgt = static_cast<float>(input.pressure_alt_m);
    ekf_->setBaroData(baro);
#endif
}

void Px4EkfAdapter::push_gps(const EkfHilGpsInput& exact_input)
{
    const EkfHilGpsInput input = px4_gps_input(exact_input, sensor_data_types_.gps);
    ensure_initialized(input.time_usec);
    last_input_time_usec_ = input.time_usec;

    estimator::gnssSample gps{};
    const auto gps_delay_usec = static_cast<std::uint64_t>(gps_delay_ms_ * 1000.0);
    gps.time_us = input.time_usec > gps_delay_usec ? input.time_usec - gps_delay_usec : 0;
    gps.lat = input.lat_deg;
    gps.lon = input.lon_deg;
    gps.alt = static_cast<float>(input.alt_m);
    gps.vel = matrix::Vector3f(
        static_cast<float>(input.vn_mps),
        static_cast<float>(input.ve_mps),
        static_cast<float>(input.vd_mps));
    gps.hacc = clamp_non_negative(input.eph_m);
    gps.vacc = clamp_non_negative(input.epv_m);
    gps.sacc = clamp_non_negative(input.sacc_mps);
    gps.fix_type = static_cast<std::uint8_t>(input.fix_type);
    gps.nsats = static_cast<std::uint8_t>((input.satellites_visible < 0) ? 0 : input.satellites_visible);
    gps.pdop = 0.0f;
    gps.yaw = std::numeric_limits<float>::quiet_NaN();
    gps.yaw_acc = 0.0f;
    gps.yaw_offset = 0.0f;
    gps.spoofed = false;
    gps.jammed = false;
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
    gps.pos_body = matrix::Vector3f(
        static_cast<float>(sensor_model_v2_.gps_position_body_m[0]),
        static_cast<float>(sensor_model_v2_.gps_position_body_m[1]),
        static_cast<float>(sensor_model_v2_.gps_position_body_m[2]));
#else
    gps.pos_body = matrix::Vector3f(0.f, 0.f, 0.f);
#endif
    ekf_->setGpsData(gps);
}

void Px4EkfAdapter::push_range(const EkfRangeInput& input)
{
    ensure_initialized(input.time_usec);
    ekf_->getFusionControlHandle()->rng.enabled = true;
    ekf_->set_rangefinder_limits(
        static_cast<float>(input.min_distance_m), static_cast<float>(input.max_distance_m));
    estimator::sensor::rangeSample sample{};
    sample.time_us = input.time_usec;
    sample.rng = static_cast<float>(input.distance_m);
    sample.quality = static_cast<std::int8_t>(input.quality_percent);
    ekf_->setRangeData(sample);
}

void Px4EkfAdapter::update()
{
    if (!initialized_) {
        return;
    }
    ekf_->update();
}

EkfEstimatedState Px4EkfAdapter::get_estimated_state() const
{
    EkfEstimatedState state{};
    if (!initialized_) {
        return state;
    }

    state.time_usec = last_input_time_usec_;

    const auto quat = ekf_->getQuaternion();
    const auto vel = ekf_->getVelocity();
    const auto pos = ekf_->getPosition();
    const auto lla = ekf_->getLatLonAlt();

    state.attitude_quaternion_wxyz = {
        static_cast<double>(quat(0)),
        static_cast<double>(quat(1)),
        static_cast<double>(quat(2)),
        static_cast<double>(quat(3)),
    };
    state.velocity_ned_mps = {
        static_cast<double>(vel(0)),
        static_cast<double>(vel(1)),
        static_cast<double>(vel(2)),
    };
    state.position_local_ned_m = {
        static_cast<double>(pos(0)),
        static_cast<double>(pos(1)),
        static_cast<double>(pos(2)),
    };
    state.lat_deg = lla.latitude_deg();
    state.lon_deg = lla.longitude_deg();
    state.alt_m_amsl = static_cast<double>(lla.altitude());

    state.attitude_valid = ekf_->attitude_valid();
    state.local_position_valid = ekf_->isLocalHorizontalPositionValid() && ekf_->isLocalVerticalPositionValid();
    state.global_position_valid = ekf_->isGlobalHorizontalPositionValid() && ekf_->isGlobalVerticalPositionValid();

    state.active_horizontal_aiding_sources = ekf_->getNumberOfActiveHorizontalAidingSources();
    state.active_horizontal_position_aiding_sources = ekf_->getNumberOfActiveHorizontalPositionAidingSources();
    state.active_horizontal_velocity_aiding_sources = ekf_->getNumberOfActiveHorizontalVelocityAidingSources();
    state.active_vertical_position_aiding_sources = ekf_->getNumberOfActiveVerticalPositionAidingSources();
    state.active_vertical_velocity_aiding_sources = ekf_->getNumberOfActiveVerticalVelocityAidingSources();

    const auto &control_flags = ekf_->control_status_flags();
    state.gnss_pos_fused = control_flags.gnss_pos;
    state.gnss_vel_fused = control_flags.gnss_vel;
    state.gps_hgt_fused = control_flags.gps_hgt;
    if (ekf_->getFusionControlHandle()->rng.enabled) {
        state.range_hgt_fused = control_flags.rng_hgt;
    }

    const auto& fault_flags = ekf_->fault_status_flags();
    state.bad_acc_clipping = static_cast<bool>(fault_flags.bad_acc_clipping);
    state.bad_acc_vertical = static_cast<bool>(fault_flags.bad_acc_vertical);

    state.horizontal_velocity_innovation_test_ratio =
        static_cast<double>(ekf_->getHorizontalVelocityInnovationTestRatio());
    state.vertical_velocity_innovation_test_ratio =
        static_cast<double>(ekf_->getVerticalVelocityInnovationTestRatio());
    state.horizontal_position_innovation_test_ratio =
        static_cast<double>(ekf_->getHorizontalPositionInnovationTestRatio());
    state.vertical_position_innovation_test_ratio =
        static_cast<double>(ekf_->getVerticalPositionInnovationTestRatio());
    return state;
}

Px4EstimatorStatus Px4EkfAdapter::get_estimator_status() const
{
    Px4EstimatorStatus status{};
    if (!initialized_) {
        return status;
    }
    // EKF2::PublishAttitude, PublishLocalPosition and PublishGlobalPosition
    status.imu_time_usec = last_imu_time_usec_;
    status.attitude_valid = ekf_->attitude_valid();
    status.horizontal_position_valid = ekf_->isLocalHorizontalPositionValid();
    status.altitude_valid = ekf_->isLocalVerticalPositionValid() || ekf_->isLocalVerticalVelocityValid();
#if defined(CONFIG_EKF2_TERRAIN)
    if (ekf_->isTerrainEstimateValid()) {
        const float height = ekf_->getHagl();
        if (std::isfinite(height)) {
            status.distance_to_ground_m = std::max(height, 0.f);
        }
    }
#endif
    status.global_position_published = ekf_->global_origin_valid() && ekf_->control_status_flags().yaw_align;
    status.global_position_valid = ekf_->isGlobalHorizontalPositionValid() && ekf_->isGlobalVerticalPositionValid();
    float eph = 0.f;
    float epv = 0.f;
    ekf_->get_ekf_lpos_accuracy(&eph, &epv);
    status.horizontal_position_error_m = static_cast<double>(eph);
    auto& reset = status.reset;
    ekf_->get_posNE_reset(reset.delta_xy.data(), &reset.xy_counter);
    ekf_->get_posD_reset(&reset.delta_z, &reset.z_counter);
    ekf_->get_velNE_reset(reset.delta_vxy.data(), &reset.vxy_counter);
    ekf_->get_velD_reset(&reset.delta_vz, &reset.vz_counter);
    matrix::Quatf delta_quaternion;
    ekf_->get_quat_reset(&delta_quaternion(0), &reset.heading_counter);
    reset.delta_heading = matrix::Eulerf(delta_quaternion).psi();
    return status;
}

}  // namespace hakoniwa::drone::control_adapter
