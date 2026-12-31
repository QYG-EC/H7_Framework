#include "Init.h"
#include "board_config.h"

#include "SEGGER_RTT.h"
#include "bsp_adc.h"
#include "bsp_bmi088.h"
#if H7_MOD_BUZZER
#include "bsp_buzzer.h"
#endif
#include "bsp_can.h"
#include "bsp_key.h"
#include "bsp_ospi.h"
#include "bsp_power.h"
#include "bsp_spi.h"
#include "bsp_uart.h"
#include "bsp_usb.h"
#include "bsp_w25q64jv.h"
#include "bsp_ws2812.h"
#include "callback.h"
#if H7_MOD_USB_DEBUG
#include "dvc_erictool.h"
#endif
#include "sys_debug.h"
#include "sys_imu.h"
#include "sys_timestamp.h"
#include "usart.h"
#if H7_MOD_REFEREE
#include "referee_26.h"
#endif
#if H7_MOD_VTM
#include "vtm_26.h"
#endif

// 兼容既有任务的“初始化流程已结束”标志；不等同于 SYSTEM_INIT_READY。
volatile bool init_finished = false;
static volatile Enum_System_Init_State system_init_state = SYSTEM_INIT_READY;
static volatile uint32_t system_init_failure_mask = SYSTEM_INIT_FAILURE_NONE;

static void System_Init_RecordFailure(uint32_t failure,
                                      Enum_System_Init_State severity)
{
    // 保留全部失败来源，同时只允许总体严重级别单向升级。
    system_init_failure_mask |= failure;
    if (severity > system_init_state)
    {
        system_init_state = severity;
    }
}

extern "C" Enum_System_Init_State System_Init_GetState(void)
{
    return system_init_state;
}

extern "C" uint32_t System_Init_GetFailureMask(void)
{
    return system_init_failure_mask;
}


extern "C" void System_Init(void)
{
    const BoardHardware &hardware = BoardConfig_Get();
    // 重置本次诊断结果；这不是运行期热重启接口，必须在任务启动前调用。
    init_finished = false;
    system_init_state = SYSTEM_INIT_READY;
    system_init_failure_mask = SYSTEM_INIT_FAILURE_NONE;
    SEGGER_RTT_Init();
    SYS_Timestamp.Init(&htim5);
  

    size_t uart_count = 0U;
    UART_HandleTypeDef *const *uarts = BSP_UART_GetInitHandles(&uart_count);
    for (size_t i = 0U; i < uart_count; ++i)
    {
        UART_HandleTypeDef *uart = uarts[i];
#if H7_MOD_REFEREE
        if (uart == hardware.referee_uart)
        {
            // RefereeInit 自行注册接收；不先用 nullptr 回调重复启动同一 DMA。
            if (uart->hdmarx == nullptr || uart->hdmatx == nullptr || RefereeInit(uart) == nullptr)
                System_Init_RecordFailure(SYSTEM_INIT_FAILURE_REFEREE, SYSTEM_INIT_DEGRADED);
            continue;
        }
#endif
#if H7_MOD_VTM
        if (uart == hardware.vtm_uart)
        {
            if (uart->hdmarx == nullptr || VTMInit(uart) == nullptr)
                System_Init_RecordFailure(SYSTEM_INIT_FAILURE_VTM, SYSTEM_INIT_DEGRADED);
            continue;
        }
#endif
#if H7_USB_BRIDGE_COUNT > 0
        if (BSP_USB_IsBridgeUart(uart))
        {
            continue;
        }
#endif
        UART_Init(uart, nullptr);
    }
    USB_Init(nullptr);
#if H7_USB_BRIDGE_COUNT > 0
    USB_Bridge_Init();
#endif

    if (hardware.imu)
    {
        SPI_Init(BSP_IMU_SPI, IMU_SPI_Callback);
    }
    if (hardware.ws2812)
    {
        SPI_Init(BSP_WS2812_SPI, nullptr);
    }
    if (hardware.flash)
    {
        OSPI_Init(&hospi2, OSPI2_Polling_Callback, OSPI2_Rx_Callback, OSPI2_Tx_Callback);
    }

    if (HAL_TIM_Base_Start_IT(&htim4) != HAL_OK)
    {
        System_Init_RecordFailure(SYSTEM_INIT_FAILURE_TIM4, SYSTEM_INIT_FATAL);
    }
    if (HAL_TIM_Base_Start_IT(&htim5) != HAL_OK)
    {
        System_Init_RecordFailure(SYSTEM_INIT_FAILURE_TIM5, SYSTEM_INIT_FATAL);
    }
    if (system_init_state == SYSTEM_INIT_FATAL)
    {
        // TIM4/TIM5 是控制调度与统一时间戳的基础，失败时不继续启动设备链路。
        init_finished = true;
        return;
    }
    bool bmi088_initialized = false;
    if (hardware.imu)
    {
        bmi088_initialized = System_IMU_Configure() && BSP_BMI088.Init();
        if (!bmi088_initialized)
        {
            System_Init_RecordFailure(SYSTEM_INIT_FAILURE_BMI088,
                                      SYSTEM_INIT_DEGRADED);
        }
    }
    if (hardware.ws2812)
    {
        BSP_WS2812.Init(hardware.ws2812_rgb[0], hardware.ws2812_rgb[1], hardware.ws2812_rgb[2]);
    }
#if H7_MOD_BUZZER
    if (hardware.buzzer && !BSP_Buzzer.Init(hardware.buzzer_hz, 0.0f))
    {
        System_Init_RecordFailure(SYSTEM_INIT_FAILURE_BUZZER, SYSTEM_INIT_DEGRADED);
    }
#endif
    if (hardware.key)
    {
        BSP_Key.Init();
    }
    if (hardware.flash &&
        !BSP_W25Q64JV.Init(hardware.flash_memory_mapped ? W25Q64JV_Mode_MemoryMapped : W25Q64JV_Mode_Normal,
                           hardware.flash_timeout_ms))
    {
        System_Init_RecordFailure(SYSTEM_INIT_FAILURE_W25Q64,
                                  SYSTEM_INIT_DEGRADED);
    }
    if (hardware.adc && !ADC_Init(&hadc1, 1))
    {
        System_Init_RecordFailure(SYSTEM_INIT_FAILURE_ADC1,
                                  SYSTEM_INIT_DEGRADED);
    }
    if (hardware.power)
    {
        BSP_Power.Init(hardware.dc24_0, hardware.dc24_1, hardware.dc5,
                       hardware.adc_vref_v, hardware.adc_divider_ratio);
    }
#if H7_MOD_USB_DEBUG
    if (hardware.usb_debug)
    {
        EricTool_USB.Init();
    }
#endif
    if (bmi088_initialized)
    {
        // 只有完整通过芯片 ID 与配置回读后才允许启动 FIFO/姿态数据链路。
        BSP_BMI088.BMI088_Gyro.Start_FIFO_Acquisition();
    }
    
    init_finished = true;
}
