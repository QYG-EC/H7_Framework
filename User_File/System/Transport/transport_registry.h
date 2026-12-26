#ifndef BOARD_TRANSPORT_REGISTRY_H
#define BOARD_TRANSPORT_REGISTRY_H

#include "message_center.h"
#include "transport_config.h"
#include "transport_protocol.h"

/**
 * @brief 板间 CAN 消息静态登记表。
 *
 * 新增消息步骤：
 * 1. 在 transport_protocol.h/.cpp 增加 MessageId 及 Encode/Decode；
 * 2. 在本文件新增对应的 TransportMessageTraits<Payload> 特化（名称、CAN ID、编解码、本地发布入口）；
 * 3. 在 Tools/ConfigGen/qyg_modules.py 的 TRANSPORT_MESSAGES 中登记同名条目；
 * 4. 在 Tools/Tests/test_qyg_modules.py 增加协议编解码和收发测试。
 */
template <typename Payload>
struct TransportMessageTraits;

template <>
struct TransportMessageTraits<ChassisCmd>
{
    static constexpr const char *kName = "ChassisCmd";
    static constexpr uint16_t kCanId = TransportConfig::kChassisCmdCanId;
    static_assert(kCanId == 0x141U, "fixed ChassisCmd CAN ID");

    static bool Encode(const ChassisCmd &payload, uint8_t sequence,
                       uint8_t (&bytes)[TransportProtocol::kPayloadSize])
    {
        return TransportProtocol::EncodeChassisCmd(payload, sequence, bytes);
    }

    static bool Decode(const uint8_t *bytes, uint32_t size,
                       ChassisCmd &payload, uint8_t &sequence)
    {
        return TransportProtocol::DecodeChassisCmd(bytes, size, payload, sequence);
    }

    static Topic<ChassisCmd> &LocalTopic()
    {
        return MessageCenter::Chassis_Command_Topic;
    }

    static void PublishLocal(const ChassisCmd &payload, uint64_t received_us)
    {
        MessageCenter::Chassis_Command_Topic.PublishAt(payload, received_us);
    }
};

template <>
struct TransportMessageTraits<ChassisFeedback>
{
    static constexpr const char *kName = "ChassisFeedback";
    static constexpr uint16_t kCanId = TransportConfig::kChassisFeedbackCanId;
    static_assert(kCanId == 0x222U, "fixed ChassisFeedback CAN ID");

    static bool Encode(const ChassisFeedback &payload, uint8_t sequence,
                       uint8_t (&bytes)[TransportProtocol::kPayloadSize])
    {
        return TransportProtocol::EncodeChassisFeedback(payload, sequence, bytes);
    }

    static bool Decode(const uint8_t *bytes, uint32_t size,
                       ChassisFeedback &payload, uint8_t &sequence)
    {
        return TransportProtocol::DecodeChassisFeedback(bytes, size, payload, sequence);
    }

    static Topic<ChassisFeedback> &LocalTopic()
    {
        return MessageCenter::Chassis_Feedback_Topic;
    }

    static void PublishLocal(const ChassisFeedback &payload, uint64_t received_us)
    {
        MessageCenter::Chassis_Feedback_Topic.PublishAt(payload, received_us);
    }
};

#endif
