#pragma once

// Minimal stand-in for PX4's px4_platform_common/module_params.h.
//
// The adapter compiles PX4 library code without the PX4 parameter system. Two users:
// - ControlAllocationSequentialDesaturation reads only MC_AIRMODE. The value is process-wide, as
//   PX4's; Px4ControlAllocationBackend sets it before allocating (px4_stub::set_param_int).
// - Commander's failsafe code (commander/failsafe). Each object keeps the values that were staged in
//   its thread when it was created (px4_stub::stage_param), as a PX4 module reads its parameters
//   when it starts. Vehicles of one process therefore keep their own parameters.
// Keep PX4 upstream pristine: adapt it here.

#include <cstdint>

// PX4's uORB handle type, which reaches the failsafe code through this header.
typedef void* orb_advert_t;

namespace px4::params {
enum ParamId : int {
    MC_AIRMODE = 0,
    NAV_DLL_ACT,
    NAV_RCL_ACT,
    COM_RCL_EXCEPT,
    COM_DLL_EXCEPT,
    COM_RC_IN_MODE,
    GF_ACTION,
    COM_SPOOLUP_TIME,
    CBRK_FLIGHTTERM,
    COM_ACT_FAIL_ACT,
    COM_LOW_BAT_ACT,
    COM_OBL_RC_ACT,
    COM_QC_ACT,
    COM_WIND_MAX_ACT,
    COM_FLTT_LOW_ACT,
    COM_POS_LOW_ACT,
    COM_ARM_ODID,
    COM_FAIL_ACT_T,
    PARAM_COUNT
};
}  // namespace px4::params

namespace hakoniwa::drone::control_adapter::px4_stub {
int32_t& param_int_storage(int id);

inline void set_param_int(int id, int32_t value)
{
    param_int_storage(id) = value;
}

// The values the failsafe objects created next in this thread take.
inline double& staged_param(int id)
{
    thread_local double values[px4::params::PARAM_COUNT] = {};
    return values[id];
}

inline void stage_param(px4::params::ParamId id, double value)
{
    staged_param(id) = value;
}
}  // namespace hakoniwa::drone::control_adapter::px4_stub

class ModuleParams {
public:
    explicit ModuleParams(ModuleParams* /*parent*/) {}
    virtual ~ModuleParams() = default;

    ModuleParams(const ModuleParams&) = delete;
    ModuleParams& operator=(const ModuleParams&) = delete;

protected:
    virtual void updateParams() {}
};

template <int ParamIdValue>
class ParamInt {
public:
    int32_t get() const { return value_; }

private:
    int32_t value_{static_cast<int32_t>(
        hakoniwa::drone::control_adapter::px4_stub::staged_param(ParamIdValue))};
};

template <>
class ParamInt<px4::params::MC_AIRMODE> {
public:
    int32_t get() const
    {
        return hakoniwa::drone::control_adapter::px4_stub::param_int_storage(px4::params::MC_AIRMODE);
    }
};

template <int ParamIdValue>
class ParamFloat {
public:
    float get() const { return value_; }

private:
    float value_{static_cast<float>(
        hakoniwa::drone::control_adapter::px4_stub::staged_param(ParamIdValue))};
};

// PX4 writes DEFINE_PARAMETERS((ParamInt<px4::params::X>) _param_x, ...), or
// DEFINE_PARAMETERS_CUSTOM_PARENT(Parent, (ParamInt<px4::params::X>) _param_x, ...): one member each,
// up to 16.
#define HAKO_PX4_STUB_EXPAND(x) x
#define HAKO_PX4_STUB_STRIP_PARENS(...) __VA_ARGS__
#define HAKO_PX4_STUB_MEMBER(param) HAKO_PX4_STUB_STRIP_PARENS param;
#define HAKO_PX4_STUB_M1(p) HAKO_PX4_STUB_MEMBER(p)
#define HAKO_PX4_STUB_M2(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M1(__VA_ARGS__))
#define HAKO_PX4_STUB_M3(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M2(__VA_ARGS__))
#define HAKO_PX4_STUB_M4(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M3(__VA_ARGS__))
#define HAKO_PX4_STUB_M5(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M4(__VA_ARGS__))
#define HAKO_PX4_STUB_M6(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M5(__VA_ARGS__))
#define HAKO_PX4_STUB_M7(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M6(__VA_ARGS__))
#define HAKO_PX4_STUB_M8(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M7(__VA_ARGS__))
#define HAKO_PX4_STUB_M9(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M8(__VA_ARGS__))
#define HAKO_PX4_STUB_M10(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M9(__VA_ARGS__))
#define HAKO_PX4_STUB_M11(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M10(__VA_ARGS__))
#define HAKO_PX4_STUB_M12(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M11(__VA_ARGS__))
#define HAKO_PX4_STUB_M13(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M12(__VA_ARGS__))
#define HAKO_PX4_STUB_M14(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M13(__VA_ARGS__))
#define HAKO_PX4_STUB_M15(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M14(__VA_ARGS__))
#define HAKO_PX4_STUB_M16(p, ...) HAKO_PX4_STUB_MEMBER(p) HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_M15(__VA_ARGS__))
#define HAKO_PX4_STUB_PICK( \
    p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12, p13, p14, p15, p16, NAME, ...) NAME
#define DEFINE_PARAMETERS(...) \
    HAKO_PX4_STUB_EXPAND(HAKO_PX4_STUB_PICK(__VA_ARGS__, \
        HAKO_PX4_STUB_M16, HAKO_PX4_STUB_M15, HAKO_PX4_STUB_M14, HAKO_PX4_STUB_M13, \
        HAKO_PX4_STUB_M12, HAKO_PX4_STUB_M11, HAKO_PX4_STUB_M10, HAKO_PX4_STUB_M9, \
        HAKO_PX4_STUB_M8, HAKO_PX4_STUB_M7, HAKO_PX4_STUB_M6, HAKO_PX4_STUB_M5, \
        HAKO_PX4_STUB_M4, HAKO_PX4_STUB_M3, HAKO_PX4_STUB_M2, HAKO_PX4_STUB_M1, unused)(__VA_ARGS__))
#define DEFINE_PARAMETERS_CUSTOM_PARENT(parent, ...) DEFINE_PARAMETERS(__VA_ARGS__)
