#ifndef BOARD_FD_PROTOCOL_H
#define BOARD_FD_PROTOCOL_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace BoardFdProtocol
{
constexpr uint8_t kMagicVersion = 0xA2U;
constexpr uint16_t kGimbalToChassisBaseId = 0x100U;
constexpr uint16_t kChassisToGimbalBaseId = 0x140U;
constexpr uint16_t kDirectionIdMask = 0x7C0U;
constexpr uint16_t kSlotMask = 0x03FU;
constexpr uint8_t kMaxSlots = 8U;
constexpr uint8_t kHeaderBytes = 8U;
constexpr uint8_t kMaxFrameBytes = 64U;
constexpr uint8_t kMaxPayloadBytes = kMaxFrameBytes - kHeaderBytes;

/** 云台 -> 底盘固定槽位 (0x100..0x107，槽号越低硬件仲裁与软件发送优先级越高)。 */
enum GimbalToChassisSlot : uint8_t
{
    kSlotGimbalImu = 0U,
    kSlotDualYaw = 1U,
    kSlotKeyboard = 2U,
    kSlotNavigation = 3U,
    kSlotGimbalUi = 4U,
    kSlotPowerBudget = 5U,
    kSlotGimbalMotors = 6U,
    kSlotVisionTelemetry = 7U,
};

/** 底盘 -> 云台固定槽位 (0x140..0x147)。 */
enum ChassisToGimbalSlot : uint8_t
{
    kSlotRemoteChannels = 0U,
    kSlotChassisFeedback = 1U,
    kSlotBigYaw = 2U,
    kSlotRefereeCombat = 3U,
};

struct WireHeader
{
    uint8_t magic_version = kMagicVersion;
    uint8_t slot_id = 0U;
    uint8_t sequence = 0U;
    uint8_t payload_len = 0U;
    uint16_t source_age_ms = 0U;
    uint8_t schema_id = 0U;
    uint8_t crc8 = 0U;
};
static_assert(sizeof(WireHeader) == kHeaderBytes, "WireHeader must be 8 bytes");
static_assert(std::is_trivially_copyable<WireHeader>::value, "WireHeader must be trivially copyable");

struct GimbalImuPayload
{
    float yaw_rad = 0.0f;
    float yaw_speed_rad_s = 0.0f;
    float pitch_rad = 0.0f;
    float pitch_speed_rad_s = 0.0f;
    float roll_rad = 0.0f;
    uint8_t flags = 0U; // bit0=pitch_valid, bit1=rest_detected
    uint8_t reserved[3]{};
};
static_assert(sizeof(GimbalImuPayload) == 24U, "GimbalImuPayload size mismatch");
static_assert(std::is_trivially_copyable<GimbalImuPayload>::value, "trivial");

struct DualYawPayload
{
    float relative_yaw_rad = 0.0f;
    float world_speed_rad_s = 0.0f;
    uint8_t flags = 0U; // bit0=enabled, bit1=scan_active
    uint8_t reserved[3]{};
};
static_assert(sizeof(DualYawPayload) == 12U, "DualYawPayload size mismatch");
static_assert(std::is_trivially_copyable<DualYawPayload>::value, "trivial");

struct KeyboardPayload
{
    uint16_t keys = 0U;
    uint8_t flags = 0U; // bit0=permitted, bit1=follow
    uint8_t spin = 0U;
    uint8_t revision = 0U;
    uint8_t reserved[3]{};
};
static_assert(sizeof(KeyboardPayload) == 8U, "KeyboardPayload size mismatch");
static_assert(std::is_trivially_copyable<KeyboardPayload>::value, "trivial");

struct NavigationPayload
{
    float vx_m_s = 0.0f;
    float vy_m_s = 0.0f;
    float wz_rad_s = 0.0f;
};
static_assert(sizeof(NavigationPayload) == 12U, "NavigationPayload size mismatch");
static_assert(std::is_trivially_copyable<NavigationPayload>::value, "trivial");

struct GimbalUiPayload
{
    uint32_t fault_mask = 0U;
    uint16_t left_rpm = 0U;
    uint16_t right_rpm = 0U;
    uint8_t ui_flags = 0U;     // bit0=shoot_online, bit1..2=friction, bit3..4=loader, bit5..6=autoaim, bit7=target_detected
    uint8_t ui_extra = 0U;     // bit0..1=fire_mode, bit2=speed_valid
    uint8_t diag_flags = 0U;   // bit0=permitted, bit1=waiting, bit2=control_fresh, bit3=snapshot_valid
    uint8_t input_reason = 0U; // bit1..4 valid mask (0x1E)
    uint8_t reserved[4]{};
};
static_assert(sizeof(GimbalUiPayload) == 16U, "GimbalUiPayload size mismatch");
static_assert(std::is_trivially_copyable<GimbalUiPayload>::value, "trivial");

struct GimbalMotorBin
{
    int16_t current_raw = 0;
    int16_t speed_x10 = 0;
    int16_t angle_deg_x10 = 0;
    uint8_t temp_c = 0U;
    uint8_t online = 0U;
};
static_assert(sizeof(GimbalMotorBin) == 8U, "GimbalMotorBin size mismatch");

struct GimbalMotorsPayload
{
    GimbalMotorBin motors[5]{}; // 0=SmallYaw, 1=Pitch, 2=Loader, 3=FricL, 4=FricR
};
static_assert(sizeof(GimbalMotorsPayload) == 40U, "GimbalMotorsPayload size mismatch");
static_assert(std::is_trivially_copyable<GimbalMotorsPayload>::value, "trivial");

struct VisionTelemetryPayload
{
    int16_t yaw_deg_x10 = 0;         // 目标 Yaw (0.1 deg)
    int16_t pitch_deg_x10 = 0;       // 目标 Pitch (0.1 deg)
    int16_t distance_cm = -1;        // 目标距离 (cm, -1 无效)
    int16_t target_v_yaw_x100 = 0;   // 目标旋转速度 (0.01 rad/s)
    int16_t yaw_vel_x100 = 0;        // Yaw 前馈速度 (0.01 rad/s)
    int16_t pitch_vel_x100 = 0;      // Pitch 前馈速度 (0.01 rad/s)
    int16_t yaw_acc_x100 = 0;        // Yaw 前馈加速度 (0.01 rad/s²)
    int16_t pitch_acc_x100 = 0;      // Pitch 前馈加速度 (0.01 rad/s²)
    uint32_t rx_valid_frames = 0U;   // 视觉有效接收帧
    uint32_t rx_invalid_frames = 0U; // 视觉校验失败帧
    uint32_t tx_frames = 0U;         // 发给视觉的反馈帧
    uint32_t tx_drops = 0U;          // 忙/错误丢帧
    uint8_t flags = 0U;              // bit0=online, bit1=ref_valid, bit2=target_state, bit3=fire_advice
    uint8_t target_id = 0U;          // 0..9
    uint8_t feed_rate_hz = 0U;       // 射频建议
    uint8_t mode = 0U;               // 预留
};
static_assert(sizeof(VisionTelemetryPayload) == 36U, "VisionTelemetryPayload size mismatch");
static_assert(std::is_trivially_copyable<VisionTelemetryPayload>::value, "trivial");

struct PowerBudgetPayload
{
    uint16_t limit_w = 0U;
    uint16_t buffer_j = 0U;
    uint8_t flags = 0U; // bit0=valid, bit1=buffer_valid
    uint8_t reserved[3]{};
};
static_assert(sizeof(PowerBudgetPayload) == 8U, "PowerBudgetPayload size mismatch");
static_assert(std::is_trivially_copyable<PowerBudgetPayload>::value, "trivial");

struct RemoteChannelsPayload
{
    int16_t channels[16]{};
    uint8_t flags = 0U; // bit0=healthy, bit1=frame_lost, bit2=failsafe
    uint8_t reserved[3]{};
};
static_assert(sizeof(RemoteChannelsPayload) == 36U, "RemoteChannelsPayload size mismatch");
static_assert(std::is_trivially_copyable<RemoteChannelsPayload>::value, "trivial");

struct ChassisFeedbackPayload
{
    float vx_m_s = 0.0f;
    float vy_m_s = 0.0f;
    float wz_rad_s = 0.0f;
    uint8_t flags = 0U; // bit0=enabled, bit1=online
    uint8_t reserved[3]{};
};
static_assert(sizeof(ChassisFeedbackPayload) == 16U, "ChassisFeedbackPayload size mismatch");
static_assert(std::is_trivially_copyable<ChassisFeedbackPayload>::value, "trivial");

struct RefereeCombatPayload
{
    float bullet_speed_m_s = 0.0f;
    uint16_t heat_limit = 0U;
    uint16_t cooling_value = 0U;
    uint16_t barrel_heat = 0U;
    uint16_t projectile_allowance = 0U;
    uint16_t shots_fired = 0U;
    uint16_t remaining_time_s = 0U;
    uint16_t heat_age_ms = 0xFFFFU; // 0..65534 ms，0xFFFF 表示未知
    uint8_t game_progress = 0U;
    uint8_t flags = 0U; // bit0=combat_valid, bit1=bullet_speed_valid, bit2=referee_online,
                        // bit3=shots_fired_valid, bit4=remaining_time_valid
    uint8_t reserved[4]{};
};
static_assert(sizeof(RefereeCombatPayload) == 24U, "RefereeCombatPayload size mismatch");
static_assert(std::is_trivially_copyable<RefereeCombatPayload>::value, "trivial");

constexpr std::array<uint8_t, 256> BuildCrc8Table()
{
    std::array<uint8_t, 256> table{};
    for (size_t i = 0U; i < 256U; ++i)
    {
        uint8_t crc = static_cast<uint8_t>(i);
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc & 0x80U) != 0U
                      ? static_cast<uint8_t>((crc << 1U) ^ 0x07U)
                      : static_cast<uint8_t>(crc << 1U);
        }
        table[i] = crc;
    }
    return table;
}

inline constexpr std::array<uint8_t, 256> kCrc8Table = BuildCrc8Table();

inline uint8_t UpdateCrc8(uint8_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0U; i < len; ++i)
    {
        crc = kCrc8Table[static_cast<uint8_t>(crc ^ data[i])];
    }
    return crc;
}

inline uint8_t QuantizeFdLen(uint8_t raw_len)
{
    if (raw_len <= 8U) return raw_len;
    if (raw_len <= 12U) return 12U;
    if (raw_len <= 16U) return 16U;
    if (raw_len <= 20U) return 20U;
    if (raw_len <= 24U) return 24U;
    if (raw_len <= 32U) return 32U;
    if (raw_len <= 48U) return 48U;
    if (raw_len <= kMaxFrameBytes) return kMaxFrameBytes;
    return 0U;
}

enum class DecodeResult : uint8_t
{
    Ok = 0U,
    FormatError,
    CrcError,
};

inline bool EncodeFrame(uint16_t base_id,
                        uint8_t slot_id,
                        uint8_t schema_id,
                        uint8_t sequence,
                        uint16_t source_age_ms,
                        const void *payload,
                        uint8_t payload_len,
                        uint8_t out_frame[kMaxFrameBytes],
                        uint8_t &out_wire_len,
                        uint16_t &out_can_id)
{
    if (out_frame == nullptr || slot_id >= kMaxSlots || schema_id == 0U ||
        payload_len > kMaxPayloadBytes || (payload_len > 0U && payload == nullptr) ||
        (base_id & kSlotMask) != 0U)
    {
        return false;
    }
    const uint8_t raw_len = static_cast<uint8_t>(kHeaderBytes + payload_len);
    const uint8_t wire_len = QuantizeFdLen(raw_len);
    if (wire_len == 0U)
    {
        return false;
    }

    WireHeader hdr{};
    hdr.magic_version = kMagicVersion;
    hdr.slot_id = slot_id;
    hdr.sequence = sequence;
    hdr.payload_len = payload_len;
    hdr.source_age_ms = source_age_ms;
    hdr.schema_id = schema_id;
    hdr.crc8 = 0U;
    std::memcpy(out_frame, &hdr, kHeaderBytes);

    if (payload_len > 0U)
    {
        std::memcpy(out_frame + kHeaderBytes, payload, payload_len);
    }
    if (wire_len > raw_len)
    {
        std::memset(out_frame + raw_len, 0, wire_len - raw_len);
    }

    uint8_t crc = UpdateCrc8(0U, out_frame, kHeaderBytes - 1U);
    if (payload_len > 0U)
    {
        crc = UpdateCrc8(crc, out_frame + kHeaderBytes, payload_len);
    }
    out_frame[kHeaderBytes - 1U] = crc;

    out_wire_len = wire_len;
    out_can_id = static_cast<uint16_t>(base_id | slot_id);
    return true;
}

inline DecodeResult DecodeFrame(uint16_t expected_base_id,
                                uint16_t can_id,
                                const uint8_t *frame,
                                uint8_t frame_len,
                                WireHeader &out_hdr,
                                const uint8_t *&out_payload)
{
    if (frame == nullptr || (expected_base_id & kSlotMask) != 0U ||
        (can_id & kDirectionIdMask) != expected_base_id)
    {
        return DecodeResult::FormatError;
    }
    const uint8_t slot_id = static_cast<uint8_t>(can_id & kSlotMask);
    if (slot_id >= kMaxSlots || frame_len < kHeaderBytes || frame_len > kMaxFrameBytes ||
        QuantizeFdLen(frame_len) != frame_len)
    {
        return DecodeResult::FormatError;
    }

    WireHeader hdr{};
    std::memcpy(&hdr, frame, kHeaderBytes);
    if (hdr.magic_version != kMagicVersion || hdr.slot_id != slot_id ||
        hdr.schema_id == 0U || hdr.payload_len > kMaxPayloadBytes ||
        QuantizeFdLen(static_cast<uint8_t>(kHeaderBytes + hdr.payload_len)) != frame_len)
    {
        return DecodeResult::FormatError;
    }

    uint8_t crc = UpdateCrc8(0U, frame, kHeaderBytes - 1U);
    if (hdr.payload_len > 0U)
    {
        crc = UpdateCrc8(crc, frame + kHeaderBytes, hdr.payload_len);
    }
    if (crc != hdr.crc8)
    {
        return DecodeResult::CrcError;
    }

    out_hdr = hdr;
    out_payload = frame + kHeaderBytes;
    return DecodeResult::Ok;
}

template <typename T>
inline bool ExtractPayload(const WireHeader &hdr,
                           const uint8_t *payload,
                           uint8_t expected_schema_id,
                           T &out)
{
    static_assert(std::is_trivially_copyable<T>::value, "Payload must be trivially copyable");
    if (payload == nullptr || hdr.schema_id != expected_schema_id || hdr.payload_len != sizeof(T))
    {
        return false;
    }
    std::memcpy(&out, payload, sizeof(T));
    return true;
}

struct SlotSeqTracker
{
    bool has_seq = false;
    uint8_t last_seq = 0U;
    uint64_t last_rx_us = 0U;

    bool Accept(uint8_t seq, uint64_t rx_us, uint64_t reset_timeout_us)
    {
        const bool reset = !has_seq || rx_us < last_rx_us ||
                           (rx_us - last_rx_us > reset_timeout_us);
        if (rx_us >= last_rx_us)
        {
            last_rx_us = rx_us;
        }
        if (!reset)
        {
            const uint8_t dist = static_cast<uint8_t>(seq - last_seq);
            if (dist == 0U || dist >= 128U)
            {
                return false;
            }
        }
        last_seq = seq;
        has_seq = true;
        return true;
    }

    void Reset()
    {
        has_seq = false;
        last_seq = 0U;
        last_rx_us = 0U;
    }
};
} // namespace BoardFdProtocol

#endif
