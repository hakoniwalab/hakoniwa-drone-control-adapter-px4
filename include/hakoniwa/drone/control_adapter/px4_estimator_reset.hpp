#pragma once

#include <array>
#include <cstdint>

namespace hakoniwa::drone::control_adapter {

// PX4 vehicle_local_position reset counters and their latest deltas in NED.
struct Px4EstimatorReset {
    std::uint8_t xy_counter{};
    std::uint8_t z_counter{};
    std::uint8_t vxy_counter{};
    std::uint8_t vz_counter{};
    std::uint8_t heading_counter{};
    std::array<float, 2> delta_xy{};
    float delta_z{};
    std::array<float, 2> delta_vxy{};
    float delta_vz{};
    float delta_heading{};
};

}  // namespace hakoniwa::drone::control_adapter
