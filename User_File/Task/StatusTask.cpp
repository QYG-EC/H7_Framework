/**
 * @file StatusTask.cpp
 * @brief 低频设备在线状态检查任务。
 * @details Low 优先级、100 Hz，osDelayUntil 阻塞等待；输入是设备 Feed 时间戳和
 *          设备请求状态，输出是在线跃迁检查及 100 Hz 设备安全/协议服务。不解析 CAN，
 *          不负责整车安全策略或电机控制算法。
 */

#include "daemon.h"
#include "rtos_monitor.hpp"
#include "cmsis_os2.h"
#if H7_HAS_DJI_MOTOR
#include "dji_motor.h"
#endif
#if H7_HAS_LK_MOTOR
#include "lk_motor.h"
#endif
#if H7_HAS_VESC_MOTOR
#include "vesc_motor.h"
#endif
#if H7_HAS_ROBSTRIDE_MOTOR
#include "robstride_motor.h"
#endif
#if H7_HAS_DM_MOTOR
#include "dmmotor.h"
#endif

#if H7_CLIENT_UI
#include "ClientUI.hpp"
#endif

extern "C" void Status_Task(void *argument)
{
    (void)argument;
#if H7_CLIENT_UI
    (void)ClientUI_Init();
#endif
    // 使用绝对唤醒时间，避免 CheckAll() 执行时间累积到任务周期中。
    uint32_t next_wake_tick = osKernelGetTickCount();

    for (;;)
    {
        // 100 Hz 统一记录跃迁；实时控制的新鲜度检查不等待此任务。
        RTOS_BEGIN(status);
        DaemonManager::CheckAll();
#if H7_HAS_DJI_MOTOR
        Class_DJIMotor::ServiceAll();
#endif
#if H7_HAS_LK_MOTOR
        Class_LKMotor::ServiceAll();
#endif
#if H7_HAS_VESC_MOTOR
        Class_VESCMotor::ServiceAll();
#endif
#if H7_HAS_ROBSTRIDE_MOTOR
        Class_RobStride_Motor::ServiceAll();
#endif
#if H7_HAS_DM_MOTOR
        Class_DMMotor::ServiceAll();
#endif
#if H7_CLIENT_UI
        ClientUI_Update();
#endif
        RTOS_END(status, 10000U);
#if H7_RTOS_MONITOR
        RtosMonitor_Poll();
#endif
        next_wake_tick += 10U;
        osDelayUntil(next_wake_tick);
    }
}
