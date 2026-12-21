# PX4 Controller Config

## Purpose

This document defines the role of `px4-controller-config.json`.

This file is the single runtime-facing configuration artifact for the PX4
adapter backend.

Its role is to:

- serve as the source of truth for PX4 backend execution
- capture the exact PX4-side controller configuration used at initialization
- allow backend execution without requiring Hakoniwa-native parameter files
- provide a stable evidence artifact for replay, debugging, and regression runs

## Design Rule

The PX4 backend must depend only on `px4-controller-config.json`.

It must not depend directly on:

- Hakoniwa-native controller `txt` files
- intermediate mapped parameter sets
- PX4 extra-only configuration files

Those are upstream inputs to the config-generation process, not runtime inputs
to the backend.

## Input Modes

Two input modes are expected.

### 1. Compose mode

Inputs:

- Hakoniwa-native controller `txt`
- PX4 extra JSON

Process:

- map compatible Hakoniwa parameters into PX4 parameters
- merge them with PX4-specific extras
- write `px4-controller-config.json`

Then:

- the backend starts from `px4-controller-config.json`

### 2. Config-only mode

Input:

- `px4-controller-config.json`

Then:

- the backend starts directly from this file

This mode is intended for:

- reproducible execution
- generic runtime tests
- regression checks
- distribution of known PX4 controller settings

## Why This File Exists

If runtime execution depends on multiple inputs simultaneously, it becomes hard
to answer:

- what exact PX4 parameter set was used
- whether a failure came from mapping or from backend execution
- how to replay the same run without the original Hakoniwa parameter context

Using a single runtime-facing config solves this.

## Recommended File Shape

At minimum, the config file should be allowed to contain:

- schema version
- PX4 source version metadata
- runtime configuration
- controller parameter sections

Example high-level shape:

```json
{
  "schema_version": 1,
  "px4_version": {
    "git_commit": "a1726d316a941af9524f6279eb293a713d8fdcac",
    "git_describe": "v1.17.0-alpha1-1702-ga1726d316a"
  },
  "runtime": {
    "altitude_hz": 250.0,
    "attitude_hz": 250.0,
    "horizontal_hz": 250.0,
    "rate_hz": 250.0
  },
  "common": {
    "parameters": {
      "MPC_THR_HOVER": 0.5,
      "MPC_THR_MAX": 0.9,
      "MPC_THR_MIN": 0.1
    }
  },
  "position_control": {
    "parameters": {
      "MPC_ACC_DECOUPLE": 1.0,
      "MPC_THR_XY_MARG": 0.3,
      "MPC_TILTMAX_AIR": 0.2617993877991494,
      "MPC_XY_P": 6.0,
      "MPC_XY_VEL_P_ACC": 10.0,
      "MPC_XY_VEL_I_ACC": 0.0,
      "MPC_XY_VEL_D_ACC": 0.1,
      "MPC_XY_VEL_MAX": 20.0,
      "MPC_Z_P": 10.0,
      "MPC_Z_VEL_P_ACC": 15.0,
      "MPC_Z_VEL_I_ACC": 0.0,
      "MPC_Z_VEL_D_ACC": 10.0,
      "MPC_Z_VEL_MAX_UP": 10.0,
      "MPC_Z_VEL_MAX_DN": 10.0
    }
  },
  "attitude_control": {
    "parameters": {
      "MC_ROLL_P": 2.5,
      "MC_PITCH_P": 2.5,
      "MC_YAW_P": 0.1,
      "MC_YAW_WEIGHT": 0.4,
      "MC_ROLLRATE_MAX": 188.49,
      "MC_PITCHRATE_MAX": 188.49,
      "MC_YAWRATE_MAX": 18.84
    }
  },
  "control_allocation": {
    "parameters": {
      "CA_RPY_NORMALIZE": 1.0,
      "CA_METRIC_ALLOCATION": 0.0,
      "CA_UPDATE_NORMALIZATION_SCALE": 1.0
    }
  },
  "rate_control": {
    "parameters": {
      "MC_ROLLRATE_P": 0.1,
      "MC_ROLLRATE_I": 0.01,
      "MC_ROLLRATE_D": 0.001,
      "MC_ROLLRATE_FF": 0.0,
      "MC_RR_INT_LIM": 0.3
    }
  }
}
```

The exact schema can evolve, but the runtime dependency rule should not.

## Thrust Normalization Contract

The allocation backend does not know the plant.  Its actuator values are
**normalized rotor thrust**:

```text
u_i = T_i / T_hover_per_rotor        (u_i = 1.0: one rotor at hover thrust)
```

This applies to `ControlAllocationOutput::actuator_commands`, and to the
`limit`, `trim` and `linearization_point` of each actuator in
`ControlAllocationInput`.  `u_i` is **not** a PWM duty.  Converting it to the
plant command is the caller's responsibility; Hakoniwa Drone PRO does it in
`AdapterAircraftMixer` with its rotor model
(`pro-docs/control-link/interface-spec.md` "ControlAllocation / Mixer").

### Conversion chain

```text
PX4 altitude control:  thrust[2]      (NED vertical, tilt limit 0, no tilt compensation)
PX4 position control 3D: thrust_body[2] (body Z, PX4 compensates the planned tilt)
  (PX4 units, hover = -MPC_THR_HOVER)
      |  body_z = value / MPC_THR_HOVER   (px4_altitude_control_backend.cpp,
      |                                    px4_position_control_3d_backend.cpp)
      v
Control Adapter contract
  command.thrust.body_z (hover = -1.0)
      |  PX4 allocator in PX4 actuator units (1.0 = one rotor at maximum thrust)
      v
  actuator_commands: normalized rotor thrust u_i (hover = 1.0 per rotor)
      |  caller: plant conversion (Drone PRO: u -> thrust -> omega -> PWM duty)
      v
plant actuator command
```

### Parameters

| Parameter | Section | Meaning |
|---|---|---|
| `MPC_THR_HOVER` | `common` | Hover collective thrust as a fraction of maximum thrust (PX4 native meaning) |
| `MPC_THR_MIN` / `MPC_THR_MAX` | `common` | Collective thrust limits, same unit as `MPC_THR_HOVER` |
| `CA_HOVER_DUTY` | `control_allocation` | **Obsolete.** Ignored by the loader. It scaled the output into a duty-like value, which assumed thrust linear in duty |

- `MPC_THR_HOVER` cancels out of `body_z`, so it sets the PX4 internal thrust
  unit. With the PX4 native meaning, `MPC_THR_MAX / MPC_THR_HOVER` is the
  largest collective thrust in hover units. Generate it from vehicle physics
  as `T_hover_per_rotor / T_max_per_rotor`; the Drone PRO converter does this
  (`pro-docs/control-link/px4/px4-param-convert-spec.md` section 7).
- Before 2026-10-07 the backend output `u_i * CA_HOVER_DUTY` and the caller
  used it as PWM duty. Because rotor thrust is close to quadratic in duty, a
  request of twice the hover thrust produced more than three times the hover thrust.

## Torque Normalization Contract

`ThrustTorqueCommand::torque_x/y/z` is the output of PX4 `RateControl`: a
normalized control demand in PX4 actuator units (1.0 = one rotor at maximum
thrust), not a physical torque.

The allocator runs in PX4 actuator units, as on a PX4 vehicle, so PX4
constants keep their meaning. `MPC_THR_HOVER` (= `T_hover / T_max`) converts
between PX4 units and the hover units of the public interface:

```text
allocator torque  = torque_x/y/z                        (unchanged)
allocator thrust  = body_z * MPC_THR_HOVER              (hover: -MPC_THR_HOVER)
allocator limits  = limit / trim / linearization_point * MPC_THR_HOVER
output u_i        = allocator actuator_i / MPC_THR_HOVER (hover units)
```

In hover units the torque demand therefore acts as `torque / MPC_THR_HOVER`,
the torque counterpart of `body_z = px4_thrust_z / MPC_THR_HOVER` in the
altitude backend. The loader copies `MPC_THR_HOVER` into
`Px4ControlAllocationBackendConfig::hover_thrust`; the backend rejects a value
outside `(0, 1]`.

With `CA_RPY_NORMALIZE = 1` the PX4 allocator renormalizes each torque column
of the mix matrix, so a demand of 1.0 moves each rotor by about 0.707
(roll/pitch) and 1.0 (yaw) in PX4 units on a 4-rotor X frame, as on a real
PX4 vehicle. `status.unallocated_torque_*` is returned in the input unit and
`status.unallocated_thrust_body_z` in `body_z` units.

### Reconstructing torque from the outputs

The Control Link contract tests compare the physical torque produced by the
outputs with the torque command. For this adapter the conversion from the
normalized demand to N·m, per axis a (roll, pitch, yaw), is

```text
tau_phys_a = tau_cmd_a * S_a * T_max_per_rotor / s_a
```

- `m_i = position_i x axis_i - moment_ratio_i * axis_i` (physical moment arm of rotor i)
- `S_a = max(sum of positive m_i,a, sum of negative -m_i,a)`
  (`axis_scale_from_physical_effects`, the row scale of the effectiveness matrix)
- `E`: rows `m_i,a / S_a` and the thrust row `-1/n`; `M = pinv(E)`
- `s_roll = s_pitch = max(r_roll, r_pitch)`,
  `r_a = sqrt(|M_col_a|^2 / (k_a / 2))`, `k_a` = number of `|M_i,a| > 1e-3`;
  `s_yaw = max_i M_i,yaw` (PX4 `ControlAllocationPseudoInverse` scale with
  `CA_RPY_NORMALIZE = 1`)
- `T_max_per_rotor = T_hover_per_rotor / MPC_THR_HOVER`

This follows from PX4's `getAllocatedControl() = (E (u_px4 - trim)) .* s` with
trim 0. See `pro-docs/control-link/contract-test/interface-contract-test-spec.md`
Appendix A in Drone PRO.

### Saturation

The backend uses PX4's multicopter allocator,
`ControlAllocationSequentialDesaturation`. When the actuators saturate it keeps
thrust and roll/pitch and gives up yaw first (with `MC_AIRMODE = 0`), instead
of clipping each actuator independently. `MC_AIRMODE` (optional, default 0,
section `control_allocation`) selects PX4's air mode: 0 disabled, 1 roll/pitch,
2 roll/pitch/yaw. PX4 parameters are process-global, so all backends in one
process use the same value.

Because desaturation keeps the outputs inside the limits by reducing part of
the demand, `status.clipped` is true when any actuator was clipped **or** any
part of the demand stayed unallocated.

The library is built without the PX4 parameter system. `px4_stubs/` provides a
minimal `px4_platform_common/module_params.h` for this class and the failsafe code
([Flight Supervisor](#flight-supervisor)); PX4 sources stay unmodified.

- Before 2026-10-07 the backend used `ControlAllocationPseudoInverse` and only
  clipped each actuator. A large yaw demand then pushed rotors to their limits
  without preserving thrust: after a rotor-fault recovery the vehicle climbed
  at the minimum thrust command.
- Before 2026-10-07 the backend divided the demand by per-axis geometry scales
  (sum of arm lengths, and sum of `|moment_ratio|` for yaw). The column
  normalization cancels those scales on the effectiveness side, so only the
  division of the demand remained and each axis gain became `1 / scale`. The
  yaw scale is an order of magnitude smaller than the roll/pitch scale, so yaw
  was far stronger than on PX4. PID gains tuned before that date do
  not carry over.

## Flight Supervisor

`Px4FlightSupervisor` runs PX4's own failsafe state machine (`commander/failsafe`,
unmodified) and builds its input flags as Commander's health checks do. Creating it
is the host's choice; nothing here switches it on, and the other backends do not
depend on it.

```cpp
Px4EkfAdapter ekf(ekf_config);
Px4FlightSupervisor supervisor(
    controller_config.flight_supervisor,
    [&ekf] { return ekf.get_estimator_status(); });  // the EKF must outlive the supervisor
```

The parameters are optional, in any section, with PX4's names, units and defaults:

| Parameter | Default | Meaning |
|---|---|---|
| `NAV_RCL_ACT` | 2 | Action when manual control is lost: 0 off, 1 hold, 2 return, 3 land, 5 terminate, 6 disarm |
| `COM_RCL_EXCEPT` | 0 | Modes in which that loss is ignored (bits) |
| `COM_RC_LOSS_T` | 0.5 s | Time until manual control counts as lost |
| `COM_FAIL_ACT_T` | 5 s | Hold before the action (only while the position is usable) |
| `COM_POS_FS_EPH` | 5 m | Horizontal position error limit; 2.5 times while the position was valid; below 0: no limit |
| `COM_SPOOLUP_TIME` | 1 s | Shared with the takeoff profile |
| `CBRK_FLIGHTTERM` | 121212 | 121212: an excessive tilt only warns; 0: it terminates the flight |
| `FD_IMB_PROP_THR` | 30 m/s² | Filtered accelerometer vibration metric above which an imbalanced propeller warns (0 disables the check) |
| `IMU_INTEG_RATE` | 200 Hz | IMU output rate for the accelerometer variance calculation; must be positive |
| `FD_FAIL_R` / `FD_FAIL_P` | 60 deg | Tilt limit; 0: not checked |
| `FD_FAIL_R_TTRI` / `FD_FAIL_P_TTRI` | 0.3 s | Time above the limit |

Every other failsafe parameter stays at PX4's default, because its input (battery,
geofence, wind, ground station, motor failure) does not exist in the adapter.

`FlightPhase::Descend` in `Px4PositionControl3DBackend` is PX4's `FlightTaskDescend`:
`MPC_LAND_SPEED` downward, level, the heading held, no horizontal state used. It needs
no switch; `landing_profile` shapes only `FlightPhase::Landing`.

## Relationship To Mapping

The mapping pipeline may produce intermediate results such as:

- `mapped`
- `extra`

These are useful for tooling, inspection, and debugging.

However:

- they are not runtime inputs
- they are not the backend source of truth

The backend source of truth is only:

- `px4-controller-config.json`

## Current Stage

At the current implementation stage:

- `Px4AltitudeControlBackend` already has a typed config surface
- `Px4RateControlBackend` already has a typed config surface
- `Px4AttitudeControlBackend` already has a typed config surface
- `Px4ControlAllocationBackend` already has a typed config surface
- `Px4HorizontalPositionControlBackend` already has a typed config surface
- `Px4PositionControl3DBackend` and `Px4EkfAdapter` are implemented (the loader
  reads the `position_control` section)
- the loader reads altitude, attitude, control-allocation, horizontal, and rate control sections
- angle and rate limits are in SI units: `MPC_TILTMAX_AIR` in rad and
  `MC_*RATE_MAX` in rad/s, unlike PX4's native degrees
- the Python converter emits altitude, attitude, control-allocation, horizontal, and rate sections

## Runtime Mode And Config Responsibility

The runtime config file contains backend parameters only.

It does not contain runtime input mode such as:

- altitude hold vs climb/descent velocity command
- horizontal position hold vs horizontal velocity command

Those are runtime input decisions expressed through the backend API on each
`run()` call.

## Practical Direction

The intended long-term flow is:

1. Hakoniwa `txt`
2. PX4 extra JSON
3. converter tool
4. `px4-controller-config.json`
5. PX4 backend startup

This keeps runtime logic clean and makes backend execution testable without
Hakoniwa.
