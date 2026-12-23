#pragma once

// Stand-in for PX4's drivers/drv_hrt.h (it pulls in the board's timer): the time type and its
// literals. PX4's failsafe code takes the time as an argument, so no clock is provided here.

#include <cstdint>

// PX4's platform headers define these for circuit_breaker.h.
#ifndef __EXPORT
#define __EXPORT
#endif
#ifndef __BEGIN_DECLS
#define __BEGIN_DECLS extern "C" {
#define __END_DECLS }
#endif

typedef std::uint64_t hrt_abstime;

namespace time_literals {

constexpr hrt_abstime operator""_s(unsigned long long seconds) { return seconds * 1000000ULL; }
constexpr hrt_abstime operator""_ms(unsigned long long milliseconds) { return milliseconds * 1000ULL; }
constexpr hrt_abstime operator""_us(unsigned long long microseconds) { return microseconds; }

}  // namespace time_literals
