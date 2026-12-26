#ifndef BOARD_TRANSPORT_H
#define BOARD_TRANSPORT_H

#include "message_types.h"

/** 由 QYG 根据当前模块清单生成的板间 CAN 固定传输绑定；不是动态 Router。 */
bool BoardTransport_Init(void); ///< 回调或静态 Daemon 注册失败时返回 false；纯发送模式不注册接收回调。
bool BoardTransport_IsOnline(void); ///< 仅反映已注册接收流的活性；纯发送模式始终返回 false。
uint32_t BoardTransport_OfflineDurationMs(void); ///< 纯发送模式返回 0。
void BoardTransport_Poll(void);
void BoardTransport_SendChassis(const ChassisCmd &command); ///< 仅在 transport.send 包含 ChassisCmd 时生成实现。

#endif
