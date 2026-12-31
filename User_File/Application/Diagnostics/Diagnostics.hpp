#pragma once
#include <cstdint>

struct DiagnosticsState
{
    uint32_t faults{};         // bit0..13 与 A2 云台诊断一致
    uint32_t init_failures{};  // System_Init_GetFailureMask
    uint32_t peer_faults{};
    uint8_t offline_motors{};  // bit0..3 行走，bit4..7 舵向
    bool armed{};
    bool peer_valid{};
};

// 前三个接口只由 ControlTask 调用。快照可从其他任务读取。
void Diagnostics_InitFailed();
void Diagnostics_SetMotorOfflineMask(uint8_t mask);
void Diagnostics_Update();
DiagnosticsState Diagnostics_Read();
void Diagnostics_LedUpdate();
