#include "Diagnostics.hpp"
#include "Init.h"
#include "message_center.h"
#include "sys_timestamp.h"
#if H7_ROBOT_CMD
#include "RobotCmd.hpp"
#include "remote_input.hpp"
#endif
#if H7_BOARD_TRANSPORT
#include "board_transport.h"
#endif
#if H7_SENTINEL_LINK
#include "sentinel_link.hpp"
#endif
#if H7_MOD_WS2812
#include "bsp_ws2812.h"
#endif

namespace
{
constexpr uint32_t fatal = 1U, init_failed = 2U, stale = 4U, remote_lost = 8U, imu_lost = 16U;
constexpr uint32_t link_lost = 1U << 13U;
Topic<DiagnosticsState> snapshot;
bool failed;
uint8_t offline;
}

void Diagnostics_InitFailed()
{
    failed = true;
    DiagnosticsState state{};
    state.faults = init_failed;
    snapshot.Publish(state);
}

void Diagnostics_SetMotorOfflineMask(uint8_t mask) { offline = mask; }

void Diagnostics_Update()
{
    static uint64_t next;
    const auto now = SYS_Timestamp_Get_Microsecond();
    if (now < next) return;
    next = now + 10000U;
    DiagnosticsState s{};
    s.init_failures = System_Init_GetFailureMask();
    if (failed || s.init_failures) s.faults |= init_failed;
    s.offline_motors = offline;
#if H7_ROBOT_CMD
    s.armed = RobotCmd_InputArmed();
    if (!RemoteInput_IsLinkUsable()) s.faults |= remote_lost;
#endif
#if H7_MOD_IMU
    INS_State ins{};
    if (!MessageCenter::INS_State_Topic.ReadFresh(ins, 10000U)) s.faults |= imu_lost;
#endif
#if H7_BOARD_TRANSPORT && H7_TRANSPORT_RX
    if (!BoardTransport_IsOnline()) s.faults |= link_lost;
#endif
#if H7_A2_RX_KEYBOARD
    Sentinel::KeyboardPayload keyboard{};
    uint32_t source_ms;
    if (!Sentinel::ReadKeyboard(keyboard, source_ms)) s.faults |= link_lost;
#endif
#if H7_A2_RX_FEEDBACK
    ChassisFeedback fb{};
    if (!MessageCenter::Chassis_Feedback_Topic.ReadFresh(fb, 100000U)) s.faults |= link_lost;
#endif
#if H7_A2_RX_GIMBALUI
    Sentinel::GimbalUiPayload peer{};
    s.peer_valid = Sentinel::ReadDiagnostics(peer) && (peer.diag_flags & 8U);
    if (s.peer_valid) s.peer_faults = peer.fault_mask;
    else s.faults |= link_lost;
#endif
    snapshot.PublishAt(s, now);
#if H7_A2_TX_GIMBALUI
    static uint64_t next_send;
    if (now >= next_send)
    {
        Sentinel::GimbalUiPayload p{};
        p.fault_mask = s.faults;
        p.diag_flags = 12U | (s.armed ? 1U : 0U) | (now < 3000000U ? 2U : 0U);
        p.input_reason = (s.faults & remote_lost ? 2U : 0U) | (s.faults & imu_lost ? 8U : 0U);
        if (Sentinel::SendDiagnostics(p)) next_send = now + 50000U;
    }
#endif
}

DiagnosticsState Diagnostics_Read()
{
    const auto sample = snapshot.ReadWithMeta();
    auto s = sample.data;
    const auto now = SYS_Timestamp_Get_Microsecond();
    if (System_Init_GetState() == SYSTEM_INIT_FATAL) s.faults |= fatal;
    if (!sample.valid || now < sample.timestamp_us || now - sample.timestamp_us > 50000U)
    {
        s.faults |= stale;
        s.armed = s.peer_valid = false;
        s.peer_faults = 0U;
    }
    return s;
}

#if H7_MOD_WS2812
void Diagnostics_LedUpdate()
{
    const auto s = Diagnostics_Read();
    uint8_t red = 0, green = 0, blue = 0, flashes = 1;
    if (s.faults & (fatal | init_failed | stale))
    {
        red = green = blue = 38;
        flashes = s.faults & fatal ? 1 : (s.faults & init_failed ? 2 : 3);
    }
    else if (s.faults & remote_lost) red = green = 38;
    else if (s.faults & imu_lost) red = blue = 38;
    else if (s.offline_motors)
    {
        const unsigned index = __builtin_ctz(s.offline_motors);
        red = 38;
        if (index >= 4U) green = 19;
        flashes = index % 4U + 1U;
    }
    else if (s.faults & link_lost || s.peer_faults) green = blue = 38;
    else
    {
        flashes = 0;
        if (s.armed) green = 38;
        else blue = 38;
    }
    const auto phase = HAL_GetTick() % 2000U;
    const bool on = !flashes || (phase / 300U < flashes && phase % 300U < 150U);
    BSP_WS2812.Set_RGB(on ? red : 0, on ? green : 0, on ? blue : 0);
}
#endif
