// #423 stage 2 (PX4 adapter): accelerometer clipping marks reach PX4 EKF2 in body axes.
// Spec: hakoniwa-drone-pro pro-docs/failsafe/imu-clipping.md SEN-ACC-410. Expected values by hand:
// - Rotation: like PX4 VehicleIMU, the 0/1 marks are turned with the same sensor-to-body rotation as the values and
//   an axis is marked when round(|component|) > 0. SENS_BOARD_ROT Yaw 90 (2) maps sensor x to body y and sensor y to
//   body -x (same mapping as T-ACC-U1-050 in px4_sensor_model_v2_smoke); Yaw 45 (1) spreads sensor x over body x and y
//   (0.707 each, rounds to 1); Roll 180 (8) keeps x and flips y, z (marks stay on their axes).
// - EKF2: kClipCountLimit = 1 / dt_ekf_avg (10 ms -> 100 EKF updates = 1 s). With one axis marked on every sample,
//   that axis reaches the limit after about 1 s and bad_acc_clipping is set (any axis critical); with no marks it
//   stays false, and after the marks stop it falls again. Note (PX4 v1.17 height_control.cpp 138-143): a counter at
//   the limit is decremented even while the axis keeps clipping, so under constant clipping the flag toggles on and
//   off around the limit. The test therefore checks the first rise, not the value at one instant.
#include <array>
#include <cstdint>
#include <cstdlib>
#include <iostream>

#include "EKF/ekf.h"

#define private public
#include "hakoniwa/drone/control_adapter/px4_ekf_adapter.hpp"
#undef private
#include "hakoniwa/drone/control_adapter/px4_sensor_model_v2.hpp"

using namespace hakoniwa::drone::control_adapter;

namespace {

using Flags = std::array<bool, 3>;
constexpr double kHomeLatDeg = 35.681236;
constexpr double kHomeLonDeg = 139.767125;

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << message << std::endl;
        std::exit(EXIT_FAILURE);
    }
}

void rotation_cases()
{
    Px4SensorModelV2Config none{};
    require(rotate_clipping_to_body(none, {true, false, true}) == Flags{true, false, true},
        "no rotation must keep the marks");
    require(rotate_clipping_to_body(none, {false, false, false}) == Flags{false, false, false},
        "no marks must stay no marks");

    Px4SensorModelV2Config yaw90{};
    yaw90.board_rotation = 2;
    require(rotate_clipping_to_body(yaw90, {true, false, false}) == Flags{false, true, false},
        "T-ACC-U2-420: Yaw 90, sensor x must mark body y");
    require(rotate_clipping_to_body(yaw90, {false, true, false}) == Flags{true, false, false},
        "T-ACC-U2-420: Yaw 90, sensor y must mark body x");
    require(rotate_clipping_to_body(yaw90, {false, false, true}) == Flags{false, false, true},
        "T-ACC-U2-420: Yaw 90, sensor z must mark body z");

    Px4SensorModelV2Config yaw45{};
    yaw45.board_rotation = 1;
    require(rotate_clipping_to_body(yaw45, {true, false, false}) == Flags{true, true, false},
        "Yaw 45: sensor x must mark body x and y");

    Px4SensorModelV2Config roll180{};
    roll180.board_rotation = 8;
    require(rotate_clipping_to_body(roll180, {false, true, true}) == Flags{false, true, true},
        "Roll 180: y and z marks must stay on y and z");
}

// Runs the real EKF2 at rest, level, for align_s, then marks the sensor x axis on every IMU sample for clip_s,
// then clears the marks for clear_s. Returns bad_acc_clipping at the end of each phase.
struct Phases {
    bool during_align{true};     // ever true before any clipping
    double first_rise_s{-1.0};   // seconds after the marks start when the flag first rose; -1 = never
    bool after_clear{true};      // at the end, 2 s after the marks stop
    bool estimate_matches{true}; // get_estimated_state() carried both fault flags at every step
};

Phases run_ekf()
{
    Px4EkfAdapter ekf;
    ekf.set_sensor_model_v2_config(Px4SensorModelV2Config{});
    EkfAdapterConfig config{};
    config.mag_declination_deg = 0.0;
    ekf.set_config(config);
    ekf.set_armed_status(false);
    ekf.set_in_air_status(false);
    ekf.set_vehicle_at_rest(true);
    constexpr double dt = 0.004;
    constexpr std::uint64_t dt_usec = 4000;
    constexpr int align_steps = 7500;  // 30 s
    constexpr int clip_steps = 500;    // 2 s
    constexpr int clear_steps = 500;   // 2 s
    Phases phases;
    phases.during_align = false;
    for (int step = 1; step <= align_steps + clip_steps + clear_steps; ++step) {
        const std::uint64_t now = static_cast<std::uint64_t>(step) * dt_usec;
        EkfImuInput imu{now, 0.0, 0.0, -9.80665, 0.0, 0.0, 0.0};
        const bool clipping = step > align_steps && step <= align_steps + clip_steps;
        imu.accel_clipping = {clipping, false, false};
        ekf.push_imu(imu, dt);
        if (step % 5 == 0) {
            ekf.push_mag(EkfMagInput{now, 0.22, 0.0, 0.43});
            ekf.push_baro(EkfBaroInput{now, 0.0});
        }
        if (step % 50 == 0) {
            EkfHilGpsInput gps{};
            gps.time_usec = now;
            gps.fix_type = 3;
            gps.lat_deg = kHomeLatDeg;
            gps.lon_deg = kHomeLonDeg;
            gps.alt_m = 40.0;
            gps.satellites_visible = 16;
            gps.eph_m = 0.5;
            gps.epv_m = 0.8;
            gps.sacc_mps = 0.2;
            ekf.push_gps(gps);
        }
        ekf.update();
        const bool flag = ekf.ekf_->fault_status_flags().bad_acc_clipping;
        // #423 stage 4: the estimate reports the same two EKF2 fault flags (SL-CLP-030, level 3).
        const auto estimate = ekf.get_estimated_state();
        if (!estimate.bad_acc_clipping.has_value() || *estimate.bad_acc_clipping != flag) {
            phases.estimate_matches = false;
        }
        if (!estimate.bad_acc_vertical.has_value()
                || *estimate.bad_acc_vertical != ekf.ekf_->fault_status_flags().bad_acc_vertical) {
            phases.estimate_matches = false;
        }
        if (step <= align_steps) {
            phases.during_align = phases.during_align || flag;
        } else if (step <= align_steps + clip_steps) {
            if (flag && phases.first_rise_s < 0.0) {
                phases.first_rise_s = (step - align_steps) * dt;
            }
        } else if (step == align_steps + clip_steps + clear_steps) {
            phases.after_clear = flag;
        }
    }
    return phases;
}

}  // namespace

int main()
{
    rotation_cases();
    const auto phases = run_ekf();
    require(!phases.during_align, "bad_acc_clipping must stay false before any clipping");
    require(phases.first_rise_s > 0.0, "T-ACC-U2-420/430: 2 s of x-axis clipping marks must set EKF2 bad_acc_clipping");
    // About 1 s (the counter limit) plus the EKF's delayed-time horizon; never before 0.9 s, well within 2 s.
    require(phases.first_rise_s >= 0.9 && phases.first_rise_s <= 1.5,
        "bad_acc_clipping must first rise about 1 s after the marks start");
    std::cout << "first rise " << phases.first_rise_s << " s after the marks start" << std::endl;
    require(phases.estimate_matches, "the estimate must report bad_acc_clipping and bad_acc_vertical as EKF2 has them");
    require(!phases.after_clear, "bad_acc_clipping must clear within 2 s after the marks stop");
    std::cout << "px4_accel_clipping_smoke: OK" << std::endl;
    return EXIT_SUCCESS;
}
