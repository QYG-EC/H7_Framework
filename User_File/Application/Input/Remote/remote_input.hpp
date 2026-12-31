#ifndef RM_REMOTE_INPUT_H
#define RM_REMOTE_INPUT_H

/** 在 RobotCmd_Init 后绑定清单指定的本地接收机或 A2 回传，失败时输入互锁保持关闭。 */
bool RemoteInput_Init(void);
/** ControlTask 先调用本函数，再运行 RobotCmd_Update。 */
void RemoteInput_Update(void);
/** 同一 ControlTask 内读取最近一次更新的收帧健康状态，独立于解锁许可。 */
bool RemoteInput_IsLinkUsable(void);

#endif // RM_REMOTE_INPUT_H
