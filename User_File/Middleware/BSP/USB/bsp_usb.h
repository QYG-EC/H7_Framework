/**
 * @file bsp_usb.h
 * @brief BSP: Unified multi-stack USB CDC transport (none / ST USB / CherryUSB)
 * @version 0.2
 * @date 2026-12-30
 */

#ifndef BSP_USB_H
#define BSP_USB_H

/* Includes ------------------------------------------------------------------*/

#include "usb_generated.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Exported macros -----------------------------------------------------------*/

#define USB_BUFFER_SIZE 512U
#define USB_CDC_FS_MPS 64U
#define USB_MAX_PORTS 4U

#if H7_USB_STACK_ST
#include "usbd_def.h"
#else
#ifndef USBD_OK
#define USBD_OK 0U
#endif
#ifndef USBD_BUSY
#define USBD_BUSY 1U
#endif
#ifndef USBD_FAIL
#define USBD_FAIL 2U
#endif
#endif

/* Exported types ------------------------------------------------------------*/

typedef void (*USB_Callback)(uint8_t *Buffer, uint16_t Length);

struct Struct_USB_Manage_Object
{
    USB_Callback Callback_Function;

    uint8_t Rx_Buffer_0[USB_BUFFER_SIZE] __attribute__((aligned(32)));
    uint8_t Rx_Buffer_1[USB_BUFFER_SIZE] __attribute__((aligned(32)));
    uint8_t *Rx_Buffer_Active;
    uint8_t *Rx_Buffer_Ready;

    // CDC 异步发送期间由 BSP 持有，直至传输（含 ZLP）结束。
    uint8_t Tx_Buffer[USB_BUFFER_SIZE] __attribute__((aligned(32)));

    uint64_t Rx_Timestamp;
};

typedef struct Struct_USB_Port_Stats
{
    uint32_t rx_bytes;
    uint32_t rx_dropped_packets;
    uint32_t rx_errors;
    uint32_t tx_submitted;
    uint32_t tx_completed;
    uint32_t tx_busy_drops;
    uint32_t tx_errors;
} Struct_USB_Port_Stats;

/* Exported function declarations --------------------------------------------*/

// 由 Transport_Task 初始化 USB 协议栈，可重复调用（幂等）。
void USB_Device_Init(void);

// 统一 OTG_HS 中断分发入口，由 stm32h7xx_it.c 调用，具体实现按所选协议栈链接。
void BSP_USB_OTG_HS_IRQHandler(void);

// 可在设备初始化前注册。回调在 USB ISR 中运行，缓冲区仅在本次回调期间有效。
void USB_Port_RegisterCallback(uint8_t Port, USB_Callback Callback_Function);

// 任务上下文复制并提交 1..USB_BUFFER_SIZE 字节；忙时立即返回 USBD_BUSY。
uint8_t USB_Port_Transmit(uint8_t Port, const uint8_t *Data, uint16_t Length);

bool USB_Port_IsConfigured(void);
uint8_t USB_Port_Count(void);
Struct_USB_Port_Stats USB_Port_GetStats(uint8_t Port);

// 兼容单口旧接口（固定操作逻辑端口 0）。
void USB_Init(USB_Callback Callback_Function);
uint8_t USB_Transmit_Data(uint8_t *Data, uint16_t Length);

// 供 ST USB usbd_cdc_if.c 调用的接收钩子（仅 st_usb 后端有效）。
void USB_ReceiveCallback(uint8_t *Buffer, uint16_t Size);

// USB CDC <-> UART 透传桥接服务（由 QYG 按清单 uart_bridge 端口自动启用）。
void USB_Bridge_Init(void);
void USB_Bridge_Poll(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_USB_H */

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
