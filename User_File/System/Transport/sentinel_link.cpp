#include "sentinel_link.hpp"

#include "board_transport.h"
#include "bsp_can.h"
#include "daemon.h"
#include "message_center.h"
#include "sys_timestamp.h"
#include "transport_config.h"

#include <atomic>
#include <cmath>

namespace Sentinel
{
namespace
{
constexpr uint16_t rx_ids[] = {
#if H7_A2_RX_KEYBOARD
    Keyboard::id,
#endif
#if H7_A2_RX_REMOTECHANNELS
    RemoteChannels::id,
#endif
#if H7_A2_RX_FEEDBACK
    Feedback::id,
#endif
#if H7_A2_RX_GIMBALUI
    GimbalUi::id,
#endif
    0U
};
constexpr size_t rx_count = sizeof(rx_ids) / sizeof(rx_ids[0]) - 1U;
Daemon link{100U};
bool initialized;
Stats stats{};

struct Packet
{
    uint64_t received_us;
    uint16_t id;
    uint8_t len;
    uint8_t data[kMaxFrameBytes];
};

// 单条 FDCAN 的 ISR 写，ControlTask 读。每轮只处理进入 Poll 前已收到的帧。
constexpr uint32_t capacity = 16U;
Packet ring[capacity];
std::atomic<uint32_t> head{}, tail{}, overflow{};
static_assert(std::atomic<uint32_t>::is_always_lock_free);

void Receive(FDCAN_HandleTypeDef *, uint32_t id, uint8_t *data, uint32_t len, void *)
{
    if (!data || len > kMaxFrameBytes) return;
    const auto pos = head.load(std::memory_order_relaxed);
    if (pos - tail.load(std::memory_order_acquire) >= capacity)
    {
        overflow.fetch_add(1U, std::memory_order_relaxed);
        return;
    }
    auto &p = ring[pos % capacity];
    p.received_us = SYS_Timestamp_Get_Microsecond();
    p.id = static_cast<uint16_t>(id);
    p.len = static_cast<uint8_t>(len);
    std::memcpy(p.data, data, len);
    head.store(pos + 1U, std::memory_order_release);
}

bool Valid(const KeyboardPayload &v, uint16_t age)
{
    return !(v.flags & ~3U) && v.spin <= 2U && v.revision <= 31U && age <= 200U &&
           !v.reserved[0] && !v.reserved[1] && !v.reserved[2] &&
           ((v.flags & 1U) || (!v.flags && !v.keys && !v.spin && !v.revision && !age));
}

bool Valid(const RemoteChannelsPayload &v, uint16_t)
{
    if ((v.flags & ~7U) || ((v.flags & 1U) && (v.flags & 6U)) ||
        v.reserved[0] || v.reserved[1] || v.reserved[2]) return false;
    for (const auto ch : v.channels)
        if (ch < -1024 || ch > 1023) return false;
    return true;
}

bool Valid(const ChassisFeedbackPayload &v, uint16_t)
{
    return !(v.flags & ~3U) && !v.reserved[0] && !v.reserved[1] && !v.reserved[2] &&
           std::isfinite(v.vx_m_s) && std::isfinite(v.vy_m_s) && std::isfinite(v.wz_rad_s);
}

bool Valid(const GimbalUiPayload &v, uint16_t)
{
    return !(v.ui_extra & ~7U) && !(v.diag_flags & ~15U) && !(v.input_reason & ~0x1EU) &&
           ((v.diag_flags & 12U) != 4U) && !v.reserved[0] && !v.reserved[1] && !v.reserved[2] && !v.reserved[3];
}

template<class M, uint32_t MaxAgeUs>
struct Channel
{
    typename M::Payload value{};
    SlotSeqTracker tracker{};
    uint64_t source_us{};
    uint32_t source_ms{};

    bool Fresh() const
    {
        const auto now = SYS_Timestamp_Get_Microsecond();
        return tracker.has_seq && now >= source_us && now - source_us <= MaxAgeUs;
    }

    bool Accept(const Packet &p)
    {
        WireHeader h{};
        typename M::Payload next{};
        const auto result = M::Decode(p.id, p.data, p.len, h, next);
        if (result != DecodeResult::Ok || !Valid(next, h.source_age_ms))
        {
            if (result == DecodeResult::CrcError) ++stats.crc;
            else ++stats.format;
            return false;
        }
        const uint64_t age = h.source_age_ms * 1000ULL;
        const auto now = SYS_Timestamp_Get_Microsecond();
        if (now < p.received_us || p.received_us < age || now - p.received_us + age > MaxAgeUs)
        {
            ++stats.stale;
            return false;
        }
        if (!tracker.Accept(h.sequence, p.received_us, MaxAgeUs))
        {
            ++stats.sequence;
            return false;
        }
        value = next;
        source_us = p.received_us - age;
        source_ms = HAL_GetTick() - static_cast<uint32_t>((now - source_us + 999U) / 1000U);
        ++stats.received;
        link.Feed();
        return true;
    }
};

Channel<Keyboard, 220000U> keyboard;
Channel<RemoteChannels, 200000U> remote;
Channel<Feedback, 100000U> feedback;
Channel<GimbalUi, 200000U> diagnostics;

void Dispatch(const Packet &p)
{
    switch (p.id)
    {
    case Keyboard::id: keyboard.Accept(p); break;
    case RemoteChannels::id: remote.Accept(p); break;
    case GimbalUi::id: diagnostics.Accept(p); break;
    case Feedback::id:
        if (feedback.Accept(p))
        {
            const auto &v = feedback.value;
            ChassisFeedback fb{v.vx_m_s, v.vy_m_s, v.wz_rad_s, bool(v.flags & 1U), bool(v.flags & 2U)};
            MessageCenter::Chassis_Feedback_Topic.PublishAt(fb, feedback.source_us);
        }
        break;
    }
}

template<class M>
bool Send(const typename M::Payload &value, uint16_t age, uint64_t stamp = 0U)
{
    if (!initialized || !Valid(value, age)) return false;
    static uint8_t sequence;
    Struct_CAN_FD_Tx_Msg msg{};
    msg.hfdcan = TransportConfig_Bus();
    msg.id = M::id;
    if (!M::Encode(value, sequence, age, msg.data, msg.len) ||
        !(stamp ? CAN_Tx_PerformFdStamped(&msg, stamp) : CAN_Tx_PerformFd(&msg)))
    {
        ++stats.rejected;
        return false;
    }
    ++sequence;
    ++stats.submitted;
    return true;
}
} // namespace

Stats GetStats()
{
    stats.overflow = overflow.load(std::memory_order_relaxed);
    return stats;
}

bool ReadKeyboard(KeyboardPayload &v, uint32_t &ms)
{
    if (!keyboard.Fresh()) return false;
    v = keyboard.value;
    ms = keyboard.source_ms;
    return true;
}

bool ReadRemote(RemoteChannelsPayload &v, uint32_t &ms)
{
    if (!remote.Fresh()) return false;
    v = remote.value;
    ms = remote.source_ms;
    return true;
}

bool ReadDiagnostics(GimbalUiPayload &v)
{
    if (!diagnostics.Fresh()) return false;
    v = diagnostics.value;
    return true;
}

bool SendKeyboard(const KeyboardPayload &v, uint16_t age)
{
    return H7_A2_TX_KEYBOARD && Send<Keyboard>(v, age);
}

bool SendRemote(const RemoteChannelsPayload &v, uint16_t age)
{
    return H7_A2_TX_REMOTECHANNELS && age <= 200U && Send<RemoteChannels>(v, age);
}

bool SendDiagnostics(const GimbalUiPayload &v)
{
    return H7_A2_TX_GIMBALUI && Send<GimbalUi>(v, 0U);
}
} // namespace Sentinel

bool BoardTransport_Init()
{
    using namespace Sentinel;
    if (initialized) return true;
    auto *bus = TransportConfig_Bus();
    if (!BSP_CAN_IsFdEnabled(bus)) return false;
    tail.store(head.load(std::memory_order_acquire), std::memory_order_relaxed);
    size_t n = 0U;
    for (; n < rx_count; ++n)
        if (!BSP_CAN_RegisterFrameCallback(rx_ids[n], bus, true, Receive, &stats)) break;
    if (n != rx_count || (rx_count && !DaemonManager::Register(link)))
    {
        while (n) BSP_CAN_UnregisterCallbackEx(rx_ids[--n], CAN_ID_STANDARD, bus, &stats);
        return false;
    }
    initialized = true;
    return true;
}

bool BoardTransport_IsOnline()
{
    return Sentinel::initialized && Sentinel::rx_count && Sentinel::link.IsOnline();
}

uint32_t BoardTransport_OfflineDurationMs()
{
    return Sentinel::initialized && Sentinel::rx_count ? Sentinel::link.OfflineDurationMs() : 0U;
}

void BoardTransport_Poll()
{
    using namespace Sentinel;
    if (!initialized) return;
    const auto end = head.load(std::memory_order_acquire);
    auto pos = tail.load(std::memory_order_relaxed);
    while (pos != end)
    {
        Dispatch(ring[pos % capacity]);
        tail.store(++pos, std::memory_order_release);
    }
#if H7_A2_TX_FEEDBACK
    static uint32_t sent;
    const auto fb = MessageCenter::Chassis_Feedback_Topic.ReadWithMeta();
    const auto now = SYS_Timestamp_Get_Microsecond();
    if (fb.valid && fb.sequence != sent && now >= fb.timestamp_us && now - fb.timestamp_us <= 20000U)
    {
        ChassisFeedbackPayload p{fb.data.velocity_x_m_s, fb.data.velocity_y_m_s, fb.data.angular_velocity_rad_s};
        p.flags = (fb.data.enabled ? 1U : 0U) | (fb.data.online ? 2U : 0U);
        const auto age = static_cast<uint16_t>((now - fb.timestamp_us + 999U) / 1000U);
        if (Send<Feedback>(p, age, fb.timestamp_us)) sent = fb.sequence;
    }
#endif
}
