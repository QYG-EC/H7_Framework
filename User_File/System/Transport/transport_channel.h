#ifndef BOARD_TRANSPORT_CHANNEL_H
#define BOARD_TRANSPORT_CHANNEL_H

#include <type_traits>
#include "bsp_can.h"
#include "daemon.h"
#include "stm32h7xx.h"
#include "sys_timestamp.h"
#include "transport_registry.h"

/** 零堆分配的板间 CAN 接收通道：ISR 仅复制最新帧与接收时戳，Poll 解码并校验序号与 100 ms 时效。 */
template <typename Payload, bool UseFd = false>
class TransportRxChannel
{
public:
    using Traits = TransportMessageTraits<Payload>;

    bool Init(FDCAN_HandleTypeDef *bus)
    {
        if (!initialized_)
        {
            bus_ = bus;
            initialized_ = bus_ != nullptr &&
                           BSP_CAN_RegisterFrameCallback(Traits::kCanId, bus_, UseFd, ReceiveThunk, this) &&
                           DaemonManager::Register(daemon_);
        }
        return initialized_;
    }

    bool IsOnline() const
    {
        return initialized_ && daemon_.IsOnline();
    }

    uint32_t OfflineDurationMs() const
    {
        return daemon_.OfflineDurationMs();
    }

    void Poll()
    {
        if (!initialized_)
        {
            return;
        }
        uint8_t bytes[TransportProtocol::kPayloadSize];
        uint64_t received_us = 0U;
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        const bool available = pending_;
        if (available)
        {
            for (uint8_t index = 0U; index < TransportProtocol::kPayloadSize; ++index)
            {
                bytes[index] = pending_bytes_[index];
            }
            received_us = pending_rx_us_;
            pending_ = false;
        }
        __DMB();
        __set_PRIMASK(primask);
        if (!available)
        {
            return;
        }

        const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
        if (now_us < received_us ||
            now_us - received_us > TransportProtocol::kCommandMaxAgeUs)
        {
            return;
        }

        Payload payload{};
        uint8_t sequence = 0U;
        if (!Traits::Decode(bytes, sizeof(bytes), payload, sequence))
        {
            return;
        }

        // 合法重复帧只证明链路活性；连续数据流不中断时不能重建基准并刷新旧 Topic。
        daemon_.Feed();
        if (has_sequence_ &&
            received_us - last_valid_rx_us_ > TransportProtocol::kCommandMaxAgeUs)
        {
            has_sequence_ = false;
        }
        last_valid_rx_us_ = received_us;
        if (has_sequence_ && !TransportProtocol::SequenceNewer(sequence, last_sequence_))
        {
            return;
        }
        Traits::PublishLocal(payload, received_us);
        last_sequence_ = sequence;
        has_sequence_ = true;
    }

private:
    static void ReceiveThunk(FDCAN_HandleTypeDef *bus, uint32_t id, uint8_t *data,
                             uint32_t size, void *context)
    {
        if (context != nullptr)
        {
            static_cast<TransportRxChannel *>(context)->OnReceive(bus, id, data, size);
        }
    }

    void OnReceive(FDCAN_HandleTypeDef *bus, uint32_t id, uint8_t *data, uint32_t size)
    {
        if (bus != bus_ || id != Traits::kCanId || data == nullptr ||
            size != TransportProtocol::kPayloadSize)
        {
            return;
        }
        for (uint8_t index = 0U; index < TransportProtocol::kPayloadSize; ++index)
        {
            pending_bytes_[index] = data[index];
        }
        pending_rx_us_ = SYS_Timestamp_Get_Microsecond();
        pending_ = true;
    }

    volatile uint8_t pending_bytes_[TransportProtocol::kPayloadSize]{};
    volatile uint64_t pending_rx_us_ = 0U;
    volatile bool pending_ = false;
    FDCAN_HandleTypeDef *bus_ = nullptr;
    bool initialized_ = false;
    bool has_sequence_ = false;
    uint8_t last_sequence_ = 0U;
    uint64_t last_valid_rx_us_ = 0U;
    Daemon daemon_{TransportProtocol::kCommandMaxAgeUs / 1000U};
};

/** 仅提交发送槽并递增序号，不参与对端在线状态判断。 */
template <typename Payload, bool UseFd = false>
class TransportDirectTxChannel
{
public:
    using Traits = TransportMessageTraits<Payload>;

    bool Send(FDCAN_HandleTypeDef *bus, const Payload &payload)
    {
        if (bus == nullptr)
        {
            return false;
        }
        std::conditional_t<UseFd, Struct_CAN_FD_Tx_Msg, Struct_CAN_Tx_Msg> message{};
        message.hfdcan = bus;
        message.id = Traits::kCanId;
        message.len = TransportProtocol::kPayloadSize;
        uint8_t bytes[TransportProtocol::kPayloadSize];
        if (!Traits::Encode(payload, sequence_, bytes))
        {
            return false;
        }
        for (uint8_t i = 0; i < TransportProtocol::kPayloadSize; ++i)
            message.data[i] = bytes[i];
        bool submitted;
        if constexpr (UseFd)
            submitted = CAN_Tx_PerformFd(&message);
        else
            submitted = CAN_Tx_Perform(&message);
        if (submitted)
        {
            ++sequence_;
            return true;
        }
        return false;
    }

private:
    uint8_t sequence_ = 0U;
};

/** 从本地 Topic 读取新样本并通过 CAN 发送槽提交。 */
template <typename Payload, bool UseFd = false>
class TransportTopicTxChannel
{
public:
    using Traits = TransportMessageTraits<Payload>;

    void Poll(FDCAN_HandleTypeDef *bus)
    {
        Payload payload{};
        if (!subscriber_.Read(payload))
        {
            return;
        }
        (void)tx_.Send(bus, payload);
    }

private:
    Subscriber<Payload> subscriber_{Traits::LocalTopic()};
    TransportDirectTxChannel<Payload, UseFd> tx_;
};

#endif
