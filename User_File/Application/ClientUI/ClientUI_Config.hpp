#pragma once

#include <cstdint>

namespace ClientUIDefaults
{
inline constexpr uint16_t kRobotId = 0U;
inline constexpr uint64_t kFeedbackMaxAgeUs = 100000ULL;
inline constexpr uint64_t kSnapshotMaxAgeUs = 200000ULL;
inline constexpr uint32_t kTargetMaxAgeMs = 100U;
inline constexpr uint32_t kTargetBlinkPhaseMs = 250U;
inline constexpr uint32_t kSendIntervalMs = 40U;
inline constexpr uint32_t kDynamicReaddIntervalMs = 1000U;
inline constexpr uint32_t kValueIntervalMs = 200U;
inline constexpr uint32_t kRefereeMaxAgeMs = 500U;
inline constexpr uint64_t kPowerMaxAgeUs = 100000ULL;
inline constexpr uint64_t kFireModeMaxAgeUs = 200000ULL;
inline constexpr uint32_t kRebuildIntervalMs = 5000U;
} // namespace ClientUIDefaults

#include "client_ui_config_values.hpp"
