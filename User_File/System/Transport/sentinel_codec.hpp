#pragma once

#include "board_fd_protocol.h"

// A2 的两个方向复用槽号。将方向、槽、载荷和 schema 一起绑定，避免误用同号槽。
namespace Sentinel
{
using namespace BoardFdProtocol;

template<uint16_t Base, uint8_t Slot, typename T, uint8_t Schema = 1U>
struct Message
{
    using Payload = T;
    static constexpr uint16_t id = Base + Slot;

    static bool Encode(const T &value, uint8_t sequence, uint16_t age_ms,
                       uint8_t (&out)[kMaxFrameBytes], uint8_t &len)
    {
        static_assert(sizeof(T) <= kMaxPayloadBytes && std::is_trivially_copyable_v<T>);
        uint16_t can_id;
        return EncodeFrame(Base, Slot, Schema, sequence, age_ms, &value, sizeof(T), out, len, can_id);
    }

    static DecodeResult Decode(uint32_t can_id, const uint8_t *data, uint32_t len,
                               WireHeader &header, T &value)
    {
        if (can_id != id || len != QuantizeFdLen(kHeaderBytes + sizeof(T)))
            return DecodeResult::FormatError;
        const uint8_t *payload = nullptr;
        const auto result = DecodeFrame(Base, id, data, static_cast<uint8_t>(len), header, payload);
        if (result != DecodeResult::Ok) return result;
        for (size_t i = kHeaderBytes + sizeof(T); i < len; ++i)
            if (data[i] != 0U) return DecodeResult::FormatError;
        return ExtractPayload(header, payload, Schema, value) ? DecodeResult::Ok : DecodeResult::FormatError;
    }
};

using GimbalImu = Message<kGimbalToChassisBaseId, kSlotGimbalImu, GimbalImuPayload>;
using DualYaw = Message<kGimbalToChassisBaseId, kSlotDualYaw, DualYawPayload>;
using Keyboard = Message<kGimbalToChassisBaseId, kSlotKeyboard, KeyboardPayload>;
using Navigation = Message<kGimbalToChassisBaseId, kSlotNavigation, NavigationPayload>;
using GimbalUi = Message<kGimbalToChassisBaseId, kSlotGimbalUi, GimbalUiPayload>;
using PowerBudget = Message<kGimbalToChassisBaseId, kSlotPowerBudget, PowerBudgetPayload>;
using GimbalMotors = Message<kGimbalToChassisBaseId, kSlotGimbalMotors, GimbalMotorsPayload>;
using VisionTelemetry = Message<kGimbalToChassisBaseId, kSlotVisionTelemetry, VisionTelemetryPayload>;
using RemoteChannels = Message<kChassisToGimbalBaseId, kSlotRemoteChannels, RemoteChannelsPayload>;
using Feedback = Message<kChassisToGimbalBaseId, kSlotChassisFeedback, ChassisFeedbackPayload>;
using BigYaw = Message<kChassisToGimbalBaseId, kSlotBigYaw, DualYawPayload>;
using RefereeCombat = Message<kChassisToGimbalBaseId, kSlotRefereeCombat, RefereeCombatPayload, 2U>;
} // namespace Sentinel
