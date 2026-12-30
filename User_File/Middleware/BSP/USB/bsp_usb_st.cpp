/**
 * @file bsp_usb_st.cpp
 * @brief BSP: ST USB Device Library (single CDC-ACM) backend
 */

#include "bsp_usb.h"

#include "stm32h7xx_hal.h"
#include "sys_critical.h"
#include "sys_timestamp.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

#include <string.h>

extern volatile bool init_finished;
extern PCD_HandleTypeDef hpcd_USB_OTG_HS;
extern USBD_HandleTypeDef hUsbDeviceHS;
extern uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];

__attribute__((section(".dma_buffer"), aligned(32)))
static Struct_USB_Manage_Object usb0_manage;

namespace
{
bool device_started = false;
bool tx_submitting = false;
Struct_USB_Port_Stats port0_stats{};
} // namespace

void BSP_USB_OTG_HS_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd_USB_OTG_HS);
}

void USB_Device_Init(void)
{
    uint32_t primask = SYS_Enter_Critical();
    if (device_started)
    {
        SYS_Exit_Critical(primask);
        return;
    }
    device_started = true;
    SYS_Exit_Critical(primask);

    MX_USB_DEVICE_Init();
}

void USB_Port_RegisterCallback(uint8_t Port, USB_Callback Callback_Function)
{
    if (Port != 0U)
    {
        return;
    }

    const uint32_t primask = SYS_Enter_Critical();
    usb0_manage.Callback_Function = Callback_Function;
    if (hUsbDeviceHS.pClassData == nullptr)
    {
        // CDC 枚举时挂接 UserRxBufferHS，后续由接收回调轮换缓冲。
        usb0_manage.Rx_Buffer_Active = UserRxBufferHS;
        usb0_manage.Rx_Buffer_Ready = usb0_manage.Rx_Buffer_1;
        usb0_manage.Rx_Timestamp = 0U;
    }
    SYS_Exit_Critical(primask);
}

uint8_t USB_Port_Transmit(uint8_t Port, const uint8_t *Data, uint16_t Length)
{
    if (Port != 0U || Data == nullptr || Length == 0U || Length > USB_BUFFER_SIZE)
    {
        if (Port == 0U)
        {
            const uint32_t primask = SYS_Enter_Critical();
            ++port0_stats.tx_errors;
            SYS_Exit_Critical(primask);
        }
        return USBD_FAIL;
    }

    uint32_t primask = SYS_Enter_Critical();
    const auto *hcdc = static_cast<const USBD_CDC_HandleTypeDef *>(hUsbDeviceHS.pClassData);
    if (hcdc == nullptr || hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED)
    {
        ++port0_stats.tx_errors;
        SYS_Exit_Critical(primask);
        return USBD_FAIL;
    }
    if (tx_submitting || hcdc->TxState != 0U)
    {
        ++port0_stats.tx_busy_drops;
        SYS_Exit_Critical(primask);
        return USBD_BUSY;
    }
    tx_submitting = true;
    SYS_Exit_Critical(primask);

    memcpy(usb0_manage.Tx_Buffer, Data, Length);
    const uint8_t result = CDC_Transmit_HS(usb0_manage.Tx_Buffer, Length);

    primask = SYS_Enter_Critical();
    tx_submitting = false;
    if (result == USBD_OK)
    {
        ++port0_stats.tx_submitted;
        ++port0_stats.tx_completed;
    }
    else if (result == USBD_BUSY)
    {
        ++port0_stats.tx_busy_drops;
    }
    else
    {
        ++port0_stats.tx_errors;
    }
    SYS_Exit_Critical(primask);
    return result;
}

bool USB_Port_IsConfigured(void)
{
    const uint32_t primask = SYS_Enter_Critical();
    const bool ready = hUsbDeviceHS.pClassData != nullptr &&
                       hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED;
    SYS_Exit_Critical(primask);
    return ready;
}

uint8_t USB_Port_Count(void)
{
    return static_cast<uint8_t>(H7_USB_PORT_COUNT);
}

Struct_USB_Port_Stats USB_Port_GetStats(uint8_t Port)
{
    if (Port != 0U)
    {
        return {};
    }
    const uint32_t primask = SYS_Enter_Critical();
    const Struct_USB_Port_Stats stats = port0_stats;
    SYS_Exit_Critical(primask);
    return stats;
}

void USB_Init(USB_Callback Callback_Function)
{
    USB_Port_RegisterCallback(0U, Callback_Function);
}

uint8_t USB_Transmit_Data(uint8_t *Data, uint16_t Length)
{
    return USB_Port_Transmit(0U, Data, Length);
}

void USB_ReceiveCallback(uint8_t *Buffer, uint16_t Size)
{
    if (!init_finished || Buffer == nullptr || Size > USB_BUFFER_SIZE)
    {
        if (Buffer == nullptr || Size > USB_BUFFER_SIZE)
        {
            ++port0_stats.rx_errors;
        }
        else
        {
            ++port0_stats.rx_dropped_packets;
        }
        usb0_manage.Rx_Buffer_Active = UserRxBufferHS;
        USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
        USBD_CDC_ReceivePacket(&hUsbDeviceHS);
        return;
    }

    // 重新枚举时 CDC_Init_HS 会换回 UserRxBufferHS，不能依赖旧 Active 指针。
    usb0_manage.Rx_Buffer_Ready = Buffer;
    if (Buffer == usb0_manage.Rx_Buffer_0)
    {
        usb0_manage.Rx_Buffer_Active = usb0_manage.Rx_Buffer_1;
    }
    else
    {
        usb0_manage.Rx_Buffer_Active = usb0_manage.Rx_Buffer_0;
    }

    usb0_manage.Rx_Timestamp = SYS_Timestamp.Get_Current_Timestamp();

    USBD_CDC_SetRxBuffer(&hUsbDeviceHS, usb0_manage.Rx_Buffer_Active);
    USBD_CDC_ReceivePacket(&hUsbDeviceHS);

    port0_stats.rx_bytes += Size;
    if (usb0_manage.Callback_Function != nullptr)
    {
        usb0_manage.Callback_Function(usb0_manage.Rx_Buffer_Ready, Size);
    }
    else
    {
        ++port0_stats.rx_dropped_packets;
    }
}
