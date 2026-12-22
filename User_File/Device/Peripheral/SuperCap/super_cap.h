#ifndef H7_SUPER_CAP_H
#define H7_SUPER_CAP_H

#include "fdcan.h"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>

namespace SuperCapProtocol
{
constexpr uint16_t kTxCanId = 0x061U;
constexpr uint16_t kRxCanId = 0x051U;
constexpr uint32_t kOnlineTimeoutMs = 100U;
constexpr uint32_t kTxPeriodMs = 100U;
constexpr uint16_t kMinPowerLimitW = 30U;
constexpr uint16_t kMaxPowerLimitW = 250U;
constexpr uint16_t kDefaultPowerLimitW = 37U;
constexpr uint16_t kDefaultEnergyBufferJ = 50U;
constexpr uint16_t kMaxEnergyBufferJ = 300U;

static_assert(sizeof(float) == 4U, "IEEE-754 single-precision float must be 4 bytes");
static_assert(std::endian::native == std::endian::little,
              "SuperCap protocol assumes little-endian MCU");

struct Struct_SuperCap_RxFrame
{
    uint8_t raw_error_code = 0U;
    uint8_t fault_mask = 0U;
    bool output_enabled = false;
    float chassis_power_w = 0.0f;
    uint16_t chassis_power_limit_w = 0U;
    uint8_t cap_energy_raw = 0U;
    float cap_energy_ratio = 0.0f;
};

inline void EncodeTx(bool enable_dcdc,
                     bool system_restart,
                     uint16_t referee_power_limit_w,
                     uint16_t referee_energy_buffer_j,
                     uint8_t bytes[8])
{
    if (bytes == nullptr)
        return;

    bytes[0] = static_cast<uint8_t>((enable_dcdc ? 0x01U : 0x00U) |
                                    (system_restart ? 0x02U : 0x00U));
    bytes[1] = static_cast<uint8_t>(referee_power_limit_w & 0xFFU);
    bytes[2] = static_cast<uint8_t>(referee_power_limit_w >> 8U);
    bytes[3] = static_cast<uint8_t>(referee_energy_buffer_j & 0xFFU);
    bytes[4] = static_cast<uint8_t>(referee_energy_buffer_j >> 8U);
    bytes[5] = 0U;
    bytes[6] = 0U;
    bytes[7] = 0U;
}

[[nodiscard]] inline bool DecodeRx(const uint8_t *bytes, size_t size, Struct_SuperCap_RxFrame &frame)
{
    if (bytes == nullptr || size != 8U)
        return false;

    const uint32_t raw_power_bits =
        static_cast<uint32_t>(bytes[1]) |
        (static_cast<uint32_t>(bytes[2]) << 8U) |
        (static_cast<uint32_t>(bytes[3]) << 16U) |
        (static_cast<uint32_t>(bytes[4]) << 24U);
    const float chassis_power = std::bit_cast<float>(raw_power_bits);
    if (!std::isfinite(chassis_power))
        return false;

    const uint8_t raw_error = bytes[0];
    frame.raw_error_code = raw_error;
    frame.fault_mask = static_cast<uint8_t>(raw_error & 0x7FU);
    frame.output_enabled = (raw_error & 0x80U) == 0U;
    frame.chassis_power_w = chassis_power;
    frame.chassis_power_limit_w =
        static_cast<uint16_t>(bytes[5]) | (static_cast<uint16_t>(bytes[6]) << 8U);
    frame.cap_energy_raw = bytes[7];
    frame.cap_energy_ratio = static_cast<float>(bytes[7]) / 255.0f;
    return true;
}

[[nodiscard]] inline bool DecodeRx(std::span<const uint8_t, 8U> bytes,
                                   Struct_SuperCap_RxFrame &frame)
{
    return DecodeRx(bytes.data(), bytes.size(), frame);
}
} // namespace SuperCapProtocol

enum Enum_SuperCap_Error : uint8_t
{
    SUPERCAP_ERROR_NONE = 0x00U,
    SUPERCAP_ERROR_UNDER_VOLTAGE = 0x01U,
    SUPERCAP_ERROR_OVER_VOLTAGE = 0x02U,
    SUPERCAP_ERROR_BUCK_BOOST = 0x04U,
    SUPERCAP_ERROR_SHORT_CIRCUIT = 0x08U,
    SUPERCAP_ERROR_HIGH_TEMPERATURE = 0x10U,
    SUPERCAP_ERROR_NO_POWER_INPUT = 0x20U,
    SUPERCAP_ERROR_CAPACITOR = 0x40U,
    SUPERCAP_ERROR_OUTPUT_DISABLED = 0x80U,
};

struct Struct_SuperCap_Snapshot
{
    uint8_t raw_error_code = 0U;
    uint8_t fault_mask = 0U;
    bool output_enabled = false;
    float chassis_power_w = 0.0f;
    uint16_t chassis_power_limit_w = 0U;
    uint8_t cap_energy_raw = 0U;
    float cap_energy_ratio = 0.0f;
    uint32_t received_ms = 0U;
    uint32_t received_tick_ms = 0U;
    uint32_t rx_sequence = 0U;
    uint32_t tx_sequence = 0U;
    uint32_t tx_fail_count = 0U;
    uint16_t last_tx_power_limit_w = 0U;
    uint16_t last_tx_energy_buffer_j = 0U;
    bool enable_dcdc_requested = false;
    bool initialized = false;
    bool online = false;
    bool valid = false;
};

// 仅供调试器观察，业务读取使用 SuperCap_GetSnapshot。
extern Struct_SuperCap_Snapshot SuperCap_Debug;

bool SuperCap_Init(FDCAN_HandleTypeDef *hfdcan);
void SuperCap_SetEnable(bool enable_dcdc);
bool SuperCap_RequestRestart(void);
bool SuperCap_SendCommand(bool enable_dcdc,
                          uint16_t referee_power_limit_w,
                          uint16_t referee_energy_buffer_j,
                          bool system_restart = false);
void SuperCap_Poll(uint16_t referee_power_limit_w,
                   uint16_t referee_energy_buffer_j,
                   bool referee_valid,
                   bool buffer_valid);
void SuperCap_UpdateDebug(void);
Struct_SuperCap_Snapshot SuperCap_GetSnapshot(void);

#endif
