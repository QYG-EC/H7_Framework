/**
 * @file bsp_usb_bridge.cpp
 * @brief BSP: USB CDC <-> hardware UART transparent bridge (non-blocking ISR ring buffers)
 */

#include "bsp_usb.h"
#include "bsp_uart.h"
#include "stm32h7xx.h"

#include <stddef.h>
#include <stdint.h>

#if H7_USB_BRIDGE_COUNT > 0

namespace
{
constexpr uint16_t kRingSize = 512U;
static_assert((kRingSize & (kRingSize - 1U)) == 0U, "Ring size must be a power of two");

struct SpscRing
{
    uint8_t buf[kRingSize]{};
    volatile uint16_t head = 0U;
    volatile uint16_t tail = 0U;
    volatile uint32_t dropped = 0U;

    void PushFromIsr(const uint8_t *data, uint16_t len)
    {
        uint16_t h = head;
        const uint16_t t = tail;
        for (uint16_t i = 0U; i < len; ++i)
        {
            const uint16_t next = static_cast<uint16_t>((h + 1U) & (kRingSize - 1U));
            if (next == t)
            {
                dropped += static_cast<uint32_t>(len - i);
                break;
            }
            buf[h] = data[i];
            h = next;
        }
        __DMB();
        head = h;
    }

    uint16_t PeekChunk(uint8_t *dst, uint16_t max_len) const
    {
        const uint16_t h = head;
        __DMB();
        uint16_t t = tail;
        uint16_t copied = 0U;
        while (t != h && copied < max_len)
        {
            dst[copied++] = buf[t];
            t = static_cast<uint16_t>((t + 1U) & (kRingSize - 1U));
        }
        return copied;
    }

    void Consume(uint16_t count)
    {
        const uint16_t t = static_cast<uint16_t>((tail + count) & (kRingSize - 1U));
        __DMB();
        tail = t;
    }
};

struct BridgeChannel
{
    uint8_t usb_port = 0U;
    UART_HandleTypeDef *uart = nullptr;
    SpscRing usb_to_uart;
    SpscRing uart_to_usb;
    uint8_t tx_stage[USB_BUFFER_SIZE]{};
};

BridgeChannel bridges[H7_USB_BRIDGE_COUNT];
bool bridges_initialized = false;

template <uint8_t Index>
void OnUsbRx(uint8_t *data, uint16_t len)
{
    if (data == nullptr || len == 0U)
    {
        return;
    }
    bridges[Index].usb_to_uart.PushFromIsr(data, len);
}

template <uint8_t Index>
void OnUartRx(uint8_t *data, uint16_t len)
{
    if (data == nullptr || len == 0U)
    {
        return;
    }
    bridges[Index].uart_to_usb.PushFromIsr(data, len);
}

constexpr USB_Callback kUsbCallbacks[USB_MAX_PORTS] = {
    OnUsbRx<0>,
#if H7_USB_BRIDGE_COUNT > 1
    OnUsbRx<1>,
#else
    nullptr,
#endif
#if H7_USB_BRIDGE_COUNT > 2
    OnUsbRx<2>,
#else
    nullptr,
#endif
#if H7_USB_BRIDGE_COUNT > 3
    OnUsbRx<3>,
#else
    nullptr,
#endif
};

constexpr UART_Callback kUartCallbacks[USB_MAX_PORTS] = {
    OnUartRx<0>,
#if H7_USB_BRIDGE_COUNT > 1
    OnUartRx<1>,
#else
    nullptr,
#endif
#if H7_USB_BRIDGE_COUNT > 2
    OnUartRx<2>,
#else
    nullptr,
#endif
#if H7_USB_BRIDGE_COUNT > 3
    OnUartRx<3>,
#else
    nullptr,
#endif
};
} // namespace

void USB_Bridge_Init(void)
{
    if (bridges_initialized)
    {
        return;
    }
    size_t count = 0U;
    const Struct_USB_Bridge_Binding *bindings = BSP_USB_GetBridges(&count);
    for (size_t i = 0U; i < count && i < H7_USB_BRIDGE_COUNT; ++i)
    {
        bridges[i].usb_port = bindings[i].usb_port;
        bridges[i].uart = bindings[i].uart;
        if (bridges[i].uart != nullptr)
        {
            UART_Init(bridges[i].uart, kUartCallbacks[i]);
        }
        USB_Port_RegisterCallback(bridges[i].usb_port, kUsbCallbacks[i]);
    }
    bridges_initialized = true;
}

void USB_Bridge_Poll(void)
{
    if (!bridges_initialized)
    {
        return;
    }

    for (uint8_t i = 0U; i < H7_USB_BRIDGE_COUNT; ++i)
    {
        auto &ch = bridges[i];
        if (ch.uart != nullptr)
        {
            const uint16_t to_uart = ch.usb_to_uart.PeekChunk(ch.tx_stage, UART_BUFFER_SIZE);
            if (to_uart > 0U && UART_Transmit_Data(ch.uart, ch.tx_stage, to_uart) == HAL_OK)
            {
                ch.usb_to_uart.Consume(to_uart);
            }
        }
        if (USB_Port_IsConfigured())
        {
            const uint16_t to_usb = ch.uart_to_usb.PeekChunk(ch.tx_stage, USB_BUFFER_SIZE);
            if (to_usb > 0U && USB_Port_Transmit(ch.usb_port, ch.tx_stage, to_usb) == USBD_OK)
            {
                ch.uart_to_usb.Consume(to_usb);
            }
        }
    }
}

#else

void USB_Bridge_Init(void)
{
}

void USB_Bridge_Poll(void)
{
}

#endif
