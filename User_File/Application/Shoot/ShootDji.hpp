#pragma once

#include "Shoot_Config.hpp"
#include "board_motors.h"
#include "dji_motor.h"
#include "sys_timestamp.h"

namespace ShootDji
{
/**
 * @brief 将应用 PID 参数转换为驱动配置，固定控制周期为 0.001 s。
 * @note 输出单位取决于环的位置：角度环为 rad/s，速度环为电流环目标或协议电流指令。
 */
inline PID_InitTypeDef MakePID(const ShootPidConfig& config)
{
    PID_InitTypeDef pid{};
    pid.K_P = config.kp;
    pid.K_I = config.ki;
    pid.K_D = config.kd;
    pid.I_Out_Max = config.integral_limit;
    pid.Out_Max = config.output_limit;
    pid.D_T = 0.001f;
    return pid;
}

// Control(ref...) 的返回值还包含 ready。分步提交以区分离线保护和发送槽拒绝。
inline bool Submit(Class_DJIMotor_Group& group, float first, float second = 0.0f)
{
    const uint64_t start_us = SYS_Timestamp_Get_Microsecond();
    group.SetRef(first, second);
    group.Control();
    return group.SendStamped(start_us);
}
} // namespace ShootDji
