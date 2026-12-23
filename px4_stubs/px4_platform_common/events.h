#pragma once

// Stand-in for PX4's event interface (messages to the ground station). The adapter has no ground
// station: an event is dropped, and the caller reads the decision from FlightSupervisorOutput.

#include <cstddef>
#include <cstdint>

namespace events {

enum class Log : std::uint8_t { Emergency, Alert, Critical, Error, Warning, Notice, Info };
enum class LogInternal : std::uint8_t { Emergency, Alert, Critical, Error, Warning, Notice, Info };

struct LogLevels {
    LogLevels(Log) {}
    LogLevels(Log, LogInternal) {}
};

template <std::size_t N>
constexpr std::uint32_t ID(const char (&)[N])
{
    return 0;
}

template <typename... Args>
void send(std::uint32_t, const LogLevels&, const char*, Args...)
{
}

// framework.cpp casts its own enums to these and checks their size with static_assert.
namespace px4::enums {
enum class failsafe_action_t : std::uint8_t { _max = 10 };
enum class failsafe_cause_t : std::uint8_t { _max = 6 };
}  // namespace px4::enums

}  // namespace events
