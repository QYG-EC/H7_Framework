#pragma once

#include "sentinel_codec.hpp"

// 与 BoardTransport_Poll 同属 ControlTask。读取保留源数据年龄，发送成功仅表示 BSP 接受。
namespace Sentinel
{
struct Stats
{
    uint32_t submitted, rejected, received, overflow, format, crc, sequence, stale;
};
Stats GetStats();
bool ReadRemote(RemoteChannelsPayload &value, uint32_t &source_ms);
bool ReadKeyboard(KeyboardPayload &value, uint32_t &source_ms);
bool ReadDiagnostics(GimbalUiPayload &value);
bool SendRemote(const RemoteChannelsPayload &value, uint16_t age_ms);
bool SendKeyboard(const KeyboardPayload &value, uint16_t age_ms);
bool SendDiagnostics(const GimbalUiPayload &value);
} // namespace Sentinel
