/**
 * @file bsp_usb_none.cpp
 * @brief BSP: Disabled USB backend (zero USB stack footprint)
 */

#include "bsp_usb.h"

void BSP_USB_OTG_HS_IRQHandler(void)
{
}

void USB_Device_Init(void)
{
}

void USB_Port_RegisterCallback(uint8_t Port, USB_Callback Callback_Function)
{
    (void) Port;
    (void) Callback_Function;
}

uint8_t USB_Port_Transmit(uint8_t Port, const uint8_t *Data, uint16_t Length)
{
    (void) Port;
    (void) Data;
    (void) Length;
    return USBD_FAIL;
}

bool USB_Port_IsConfigured(void)
{
    return false;
}

uint8_t USB_Port_Count(void)
{
    return 0U;
}

Struct_USB_Port_Stats USB_Port_GetStats(uint8_t Port)
{
    (void) Port;
    return {};
}

void USB_Init(USB_Callback Callback_Function)
{
    (void) Callback_Function;
}

uint8_t USB_Transmit_Data(uint8_t *Data, uint16_t Length)
{
    (void) Data;
    (void) Length;
    return USBD_FAIL;
}

void USB_ReceiveCallback(uint8_t *Buffer, uint16_t Size)
{
    (void) Buffer;
    (void) Size;
}
