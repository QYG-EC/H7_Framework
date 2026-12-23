#ifndef RM_VISION_INPUT_H
#define RM_VISION_INPUT_H

#include <cstdint>

/** 视觉输入适配快照：协议驱动在任务上下文提供已转换为本板 INS 坐标系的绝对目标。 */
struct VisionInputSnapshot
{
    float yaw_angle_rad = 0.0f;   // 本板 INS 坐标系绝对偏航角（rad）
    float pitch_angle_rad = 0.0f; // 本板 INS 坐标系绝对俯仰角（rad）
    uint32_t received_ms = 0U;    // 本地 HAL_GetTick 接收时间戳（ms）
    bool valid = false;           // 是否包含有效锁定目标
};

/** 清空 InputState 中的视觉瞄准输入。 */
void VisionInput_Init(void);

/** 校验并归一化视觉快照后提交至 InputState（供同一 ControlTask 上下文调用）。 */
void VisionInput_Submit(const VisionInputSnapshot &snapshot);

/** 在 ControlTask 1 kHz 周期内、RobotCmd_Update 之前调用；默认不绑定具体通信协议。 */
void VisionInput_Update(void);

#endif
