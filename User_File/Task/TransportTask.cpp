/**
 * @file    TransportTask.cpp
 * @brief   Normal 优先级的 USB 设备服务任务（初始化 USB 栈、EricTool 遥测与 UART 透传桥接）。
 * @details 统一调用 USB_Device_Init() 启动当前清单选择的 USB 协议栈（st_usb / cherryusb），
 *          按配置周期发送 EricTool 数据并轮询 USB<->UART 透传桥接。
 *          不负责 System/Transport 的板间 CAN，也不解析遥控/裁判协议。
 * @todo    文件名与板间 Transport 易混淆，后续独立更名，本次保留任务符号。
 * @author  zzm
 * @version 1.3
 */

/* Includes ------------------------------------------------------------------*/

#include "board_config.h"
#include "bsp_usb.h"
#if H7_MOD_USB_DEBUG
#include "dvc_erictool.h"
#endif
#include "user_task.h"
#include "rtos_monitor.hpp"

/* Function prototypes -------------------------------------------------------*/

extern "C" void Transport_Task(void *argument)
{
    (void) argument;
    USB_Device_Init();

#if H7_MOD_USB_DEBUG
    const auto &hardware = BoardConfig_Get();
    EricTool_USB.Set_Port(H7_USB_ERICTOOL_PORT);
    EricTool_USB.Set_Data(hardware.usb_channels, hardware.usb_channel_count);
    const uint32_t tick_freq = osKernelGetTickFreq();
    const uint32_t erictool_period_ticks =
        (hardware.usb_period_ms * tick_freq + 999U) / 1000U;
    const uint32_t safe_erictool_period =
        erictool_period_ticks > 0U ? erictool_period_ticks : 1U;
#endif

#if H7_USB_BRIDGE_COUNT > 0
    const uint32_t bridge_step_ticks = 1U;
#if H7_MOD_USB_DEBUG
    uint32_t next_erictool_tick = osKernelGetTickCount();
#endif
    for (;;)
    {
        RTOS_BEGIN(usb);
        USB_Bridge_Poll();
#if H7_MOD_USB_DEBUG
        const uint32_t now = osKernelGetTickCount();
        if (static_cast<int32_t>(now - next_erictool_tick) >= 0)
        {
            EricTool_USB.TIM_1ms_Write_PeriodElapsedCallback();
            next_erictool_tick = now + safe_erictool_period;
        }
#endif
        RTOS_END(usb, 1000U);
        osDelay(bridge_step_ticks);
    }
#elif H7_MOD_USB_DEBUG
    for (;;)
    {
        RTOS_BEGIN(usb);
        EricTool_USB.TIM_1ms_Write_PeriodElapsedCallback();
        RTOS_END(usb, safe_erictool_period * 1000U);
        osDelay(safe_erictool_period);
    }
#else
    for (;;)
    {
        osDelay(100U);
    }
#endif
}
