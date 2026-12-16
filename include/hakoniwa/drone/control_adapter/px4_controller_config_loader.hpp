#pragma once

#include <string>

#include "hakoniwa/drone/control_adapter/px4_altitude_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/px4_attitude_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/px4_control_allocation_backend.hpp"
#include "hakoniwa/drone/control_adapter/px4_flight_supervisor.hpp"
#include "hakoniwa/drone/control_adapter/px4_horizontal_position_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/px4_position_control_3d_backend.hpp"
#include "hakoniwa/drone/control_adapter/px4_rate_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/px4_sensor_data_type.hpp"
#include "hakoniwa/drone/control_adapter/px4_sensor_model_v2.hpp"

namespace hakoniwa::drone::control_adapter {

struct Px4ControllerRuntimeConfig {
    double altitude_hz{0.0};
    double attitude_hz{0.0};
    double horizontal_hz{0.0};
    double position_hz{0.0};
    double rate_hz{0.0};
};

struct Px4ControllerConfig {
    Px4ControllerRuntimeConfig runtime{};
    Px4AltitudeControlBackendConfig altitude_control{};
    Px4AttitudeControlBackendConfig attitude_control{};
    Px4ControlAllocationBackendConfig control_allocation{};
    Px4FlightSupervisorConfig flight_supervisor{};
    Px4HorizontalPositionControlBackendConfig horizontal_control{};
    Px4PositionControl3DBackendConfig position_control{};
    Px4RateControlBackendConfig rate_control{};
    Px4SensorDataTypes sensor_data_types{};
#ifdef HAKO_ENABLE_SENSOR_MODEL_V2
    Px4SensorModelV2Config sensor_model_v2{};
#endif
};

class Px4ControllerConfigLoader {
public:
    Px4ControllerConfig load_from_file(const std::string& path) const;
    Px4ControllerConfig load_from_text(const std::string& text) const;
};

}  // namespace hakoniwa::drone::control_adapter
