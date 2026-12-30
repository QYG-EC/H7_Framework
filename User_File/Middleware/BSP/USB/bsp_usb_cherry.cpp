/**
 * @file bsp_usb_cherry.cpp
 * @brief BSP: CherryUSB multi-port CDC-ACM composite backend
 */

#include "bsp_usb.h"

#include "stm32h7xx.h"
#include "sys_critical.h"
#include "sys_timestamp.h"
#include "usbd_cdc_acm.h"

// BSP 的发送接口接受任意字节缓冲，沿用标准 memcpy。
#define CONFIG_USB_MEMCPY_DISABLE
#include "usbd_core.h"

#include <string.h>

extern volatile bool init_finished;

extern "C" {
void BSP_USB_DWC2_UseEmbeddedFs(void);
void USBD_IRQHandler(uint8_t busid);
const struct usb_descriptor *BSP_USB_CherryGetDescriptors(void);
char *BSP_USB_CherrySerialBuffer(void);
}

static_assert(H7_USB_PORT_COUNT >= 1U && H7_USB_PORT_COUNT <= USB_MAX_PORTS,
              "CherryUSB backend requires 1..4 CDC-ACM ports");

USB_NOCACHE_RAM_SECTION static Struct_USB_Manage_Object usb_manage_objects[H7_USB_PORT_COUNT];

namespace
{
constexpr uint8_t kUsbBus = 0U;
constexpr cdc_line_coding kDefaultLineCoding{115200U, 0U, 0U, 8U};

struct Struct_USB_Port_State
{
    Struct_USB_Manage_Object *manage = nullptr;
    uint8_t ctrl_intf = 0U;
    uint8_t out_ep = 0U;
    uint8_t in_ep = 0U;
    bool tx_busy = false;
    bool tx_copying = false;
    cdc_line_coding line_coding = kDefaultLineCoding;
    bool dtr = false;
    bool rts = false;
    Struct_USB_Port_Stats stats{};
};

Struct_USB_Port_State ports[H7_USB_PORT_COUNT];
usbd_interface interfaces[H7_USB_PORT_COUNT * 2U];
usbd_endpoint endpoints[H7_USB_PORT_COUNT * 2U];
bool ports_prepared = false;
bool device_started = false;
bool configured = false;
uint32_t config_gen = 0U;

Struct_USB_Port_State *PortByInterface(uint8_t intf)
{
    for (uint8_t i = 0U; i < H7_USB_PORT_COUNT; ++i)
    {
        if (ports[i].ctrl_intf == intf)
        {
            return &ports[i];
        }
    }
    return nullptr;
}

Struct_USB_Port_State *PortByOutEp(uint8_t ep)
{
    for (uint8_t i = 0U; i < H7_USB_PORT_COUNT; ++i)
    {
        if (ports[i].out_ep == ep)
        {
            return &ports[i];
        }
    }
    return nullptr;
}

Struct_USB_Port_State *PortByInEp(uint8_t ep)
{
    for (uint8_t i = 0U; i < H7_USB_PORT_COUNT; ++i)
    {
        if (ports[i].in_ep == ep)
        {
            return &ports[i];
        }
    }
    return nullptr;
}

// .dma_buffer 为 NOLOAD，首次使用前初始化管理状态。调用方持有临界区。
void PreparePorts()
{
    if (ports_prepared)
    {
        return;
    }

    for (uint8_t i = 0U; i < H7_USB_PORT_COUNT; ++i)
    {
        auto &port = ports[i];
        port.manage = &usb_manage_objects[i];
        port.ctrl_intf = static_cast<uint8_t>(i * 2U);
        port.out_ep = static_cast<uint8_t>(0x01U + i * 2U);
        port.in_ep = static_cast<uint8_t>(0x81U + i * 2U);
        port.tx_busy = false;
        port.tx_copying = false;
        port.line_coding = kDefaultLineCoding;
        port.dtr = false;
        port.rts = false;
        port.stats = {};

        port.manage->Callback_Function = nullptr;
        port.manage->Rx_Buffer_Active = port.manage->Rx_Buffer_0;
        port.manage->Rx_Buffer_Ready = port.manage->Rx_Buffer_1;
        port.manage->Rx_Timestamp = 0U;
    }
    ports_prepared = true;
}

bool IsConfigured()
{
    // CherryUSB 对 SET_CONFIGURATION(0) 只更新内部状态，不发事件。
    return configured && usb_device_is_configured(kUsbBus);
}

void StartRead(uint8_t busid, Struct_USB_Port_State &port)
{
    if (usbd_ep_start_read(busid, port.out_ep, port.manage->Rx_Buffer_Active, USB_CDC_FS_MPS) != 0)
    {
        ++port.stats.rx_errors;
    }
}

void BulkOut(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    if (!IsConfigured())
    {
        return;
    }

    auto *port = PortByOutEp(ep);
    if (port == nullptr)
    {
        return;
    }
    auto &manage = *port->manage;
    manage.Rx_Buffer_Ready = manage.Rx_Buffer_Active;
    manage.Rx_Buffer_Active =
        (manage.Rx_Buffer_Ready == manage.Rx_Buffer_0) ? manage.Rx_Buffer_1 : manage.Rx_Buffer_0;
    StartRead(busid, *port);

    if (nbytes == 0U)
    {
        return;
    }
    if (nbytes > USB_CDC_FS_MPS)
    {
        ++port->stats.rx_errors;
        return;
    }

    port->stats.rx_bytes += nbytes;
    const uint32_t primask = SYS_Enter_Critical();
    const USB_Callback callback = init_finished ? manage.Callback_Function : nullptr;
    SYS_Exit_Critical(primask);
    if (callback == nullptr)
    {
        ++port->stats.rx_dropped_packets;
        return;
    }

    manage.Rx_Timestamp = SYS_Timestamp.Get_Current_Timestamp();
    callback(manage.Rx_Buffer_Ready, static_cast<uint16_t>(nbytes));
}

void BulkIn(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    auto *port = PortByInEp(ep);
    if (port == nullptr || !IsConfigured() || !port->tx_busy || port->tx_copying)
    {
        return;
    }

    if (nbytes > 0U && (nbytes % USB_CDC_FS_MPS) == 0U)
    {
        if (usbd_ep_start_write(busid, ep, nullptr, 0U) == 0)
        {
            return;
        }
        ++port->stats.tx_errors;
    }
    else
    {
        ++port->stats.tx_completed;
    }
    port->tx_busy = false;
}

void DeviceEvent(uint8_t busid, uint8_t event)
{
    if (event != USBD_EVENT_CONFIGURED && event != USBD_EVENT_RESET &&
        event != USBD_EVENT_DISCONNECTED && event != USBD_EVENT_DEINIT)
    {
        return;
    }

    configured = (event == USBD_EVENT_CONFIGURED);
    ++config_gen;
    for (uint8_t i = 0U; i < H7_USB_PORT_COUNT; ++i)
    {
        auto &port = ports[i];
        port.tx_busy = false;
        if (configured)
        {
            port.manage->Rx_Buffer_Active = port.manage->Rx_Buffer_0;
            port.manage->Rx_Buffer_Ready = port.manage->Rx_Buffer_1;
            StartRead(busid, port);
        }
        else
        {
            port.line_coding = kDefaultLineCoding;
            port.dtr = false;
            port.rts = false;
            port.manage->Rx_Timestamp = 0U;
        }
    }
}
} // namespace

void BSP_USB_OTG_HS_IRQHandler(void)
{
    USBD_IRQHandler(kUsbBus);
}

void USB_Device_Init(void)
{
    uint32_t primask = SYS_Enter_Critical();
    if (device_started)
    {
        SYS_Exit_Critical(primask);
        return;
    }
    PreparePorts();
    device_started = true;
    SYS_Exit_Critical(primask);

    constexpr char hex[] = "0123456789ABCDEF";
    char *serial_number = BSP_USB_CherrySerialBuffer();
    const auto *uid = reinterpret_cast<const volatile uint32_t *>(UID_BASE);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        const uint32_t word = uid[i];
        for (unsigned digit = 0U; digit < 8U; ++digit)
        {
            serial_number[8U * i + digit] = hex[(word >> (28U - 4U * digit)) & 0xFU];
        }
    }
    serial_number[24] = '\0';

    usbd_desc_register(kUsbBus, BSP_USB_CherryGetDescriptors());
    for (uint8_t i = 0U; i < H7_USB_PORT_COUNT * 2U; ++i)
    {
        usbd_add_interface(kUsbBus,
                           (i % 2U == 0U) ? usbd_cdc_acm_init_intf(kUsbBus, &interfaces[i])
                                          : &interfaces[i]);
    }
    for (uint8_t i = 0U; i < H7_USB_PORT_COUNT; ++i)
    {
        endpoints[i * 2U] = {ports[i].out_ep, BulkOut};
        endpoints[i * 2U + 1U] = {ports[i].in_ep, BulkIn};
        usbd_add_endpoint(kUsbBus, &endpoints[i * 2U]);
        usbd_add_endpoint(kUsbBus, &endpoints[i * 2U + 1U]);
    }

    if (usbd_initialize(kUsbBus, USB_OTG_HS_PERIPH_BASE, DeviceEvent) == 0)
    {
        primask = SYS_Enter_Critical();
        BSP_USB_DWC2_UseEmbeddedFs();
        SYS_Exit_Critical(primask);
    }
    else
    {
        usbd_deinitialize(kUsbBus);
        primask = SYS_Enter_Critical();
        device_started = false;
        SYS_Exit_Critical(primask);
    }
}

void USB_Port_RegisterCallback(uint8_t Port, USB_Callback Callback_Function)
{
    if (Port >= H7_USB_PORT_COUNT)
    {
        return;
    }

    const uint32_t primask = SYS_Enter_Critical();
    PreparePorts();
    ports[Port].manage->Callback_Function = Callback_Function;
    SYS_Exit_Critical(primask);
}

uint8_t USB_Port_Transmit(uint8_t Port, const uint8_t *Data, uint16_t Length)
{
    if (Port >= H7_USB_PORT_COUNT)
    {
        return USBD_FAIL;
    }

    auto &port = ports[Port];
    uint32_t primask = SYS_Enter_Critical();
    if (Data == nullptr || Length == 0U || Length > USB_BUFFER_SIZE || !IsConfigured())
    {
        ++port.stats.tx_errors;
        SYS_Exit_Critical(primask);
        return USBD_FAIL;
    }
    if (port.tx_busy || port.tx_copying)
    {
        ++port.stats.tx_busy_drops;
        SYS_Exit_Critical(primask);
        return USBD_BUSY;
    }
    port.tx_busy = true;
    port.tx_copying = true;
    const uint32_t submit_gen = config_gen;
    SYS_Exit_Critical(primask);

    memcpy(port.manage->Tx_Buffer, Data, Length);

    // Reset 可以清除在途状态，但只有复制者能释放缓冲区的复制所有权。
    // DWC2 启动发送会读改写多路共用的 DIEPEMPMSK，必须在临界区内提交。
    primask = SYS_Enter_Critical();
    port.tx_copying = false;
    if (!IsConfigured() || submit_gen != config_gen ||
        usbd_ep_start_write(kUsbBus, port.in_ep, port.manage->Tx_Buffer, Length) != 0)
    {
        port.tx_busy = false;
        ++port.stats.tx_errors;
        SYS_Exit_Critical(primask);
        return USBD_FAIL;
    }
    ++port.stats.tx_submitted;
    SYS_Exit_Critical(primask);
    return USBD_OK;
}

bool USB_Port_IsConfigured(void)
{
    const uint32_t primask = SYS_Enter_Critical();
    const bool ready = IsConfigured();
    SYS_Exit_Critical(primask);
    return ready;
}

uint8_t USB_Port_Count(void)
{
    return static_cast<uint8_t>(H7_USB_PORT_COUNT);
}

Struct_USB_Port_Stats USB_Port_GetStats(uint8_t Port)
{
    if (Port >= H7_USB_PORT_COUNT)
    {
        return {};
    }

    const uint32_t primask = SYS_Enter_Critical();
    const Struct_USB_Port_Stats stats = ports[Port].stats;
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
    (void) Buffer;
    (void) Size;
}

void usbd_cdc_acm_set_line_coding(uint8_t, uint8_t intf, struct cdc_line_coding *line_coding)
{
    if (auto *port = PortByInterface(intf))
    {
        port->line_coding = *line_coding;
    }
}

void usbd_cdc_acm_get_line_coding(uint8_t, uint8_t intf, struct cdc_line_coding *line_coding)
{
    const auto *port = PortByInterface(intf);
    *line_coding = (port != nullptr) ? port->line_coding : kDefaultLineCoding;
}

void usbd_cdc_acm_set_dtr(uint8_t, uint8_t intf, bool dtr)
{
    if (auto *port = PortByInterface(intf))
    {
        port->dtr = dtr;
    }
}

void usbd_cdc_acm_set_rts(uint8_t, uint8_t intf, bool rts)
{
    if (auto *port = PortByInterface(intf))
    {
        port->rts = rts;
    }
}
