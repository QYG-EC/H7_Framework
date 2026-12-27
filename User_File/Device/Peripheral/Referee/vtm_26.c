#include "vtm_26.h"
#include "cmsis_os.h"
#include <string.h>
#include "bsp_uart.h"
#include "crc_ref.h"
#include "referee_daemon.h"
#include "referee_uart.h"
#include "sys_critical.h"

#ifndef H7_VTM_TYPE_NEW
#if H7_REFEREE_PROTOCOL >= 2027
#define H7_VTM_TYPE_NEW 1
#else
#define H7_VTM_TYPE_NEW 0
#endif
#endif

#if H7_REFEREE_PROTOCOL >= 2027 && !H7_VTM_TYPE_NEW
#error "Legacy VTM (115200) is only supported for referee protocols before RM2027"
#endif

#define VTM_UART_BAUDRATE (H7_VTM_TYPE_NEW ? 921600U : 115200U)

#define RC_FRAME_LEN 21u        // 遥控数据帧固定长度(字节)
_Static_assert(sizeof(RC_ctrl_t) == RC_FRAME_LEN, "VTM RC frame layout");

static UART_HandleTypeDef *vtm_uart; // 图传串口实例
static vtm_info_t vtm_info;						// 图传数据
static uint8_t vtm_has_valid_frame;

#define VTM_KEYBOARD_ID 0x0304U
#define VTM_KEYBOARD_SIZE 12U
static uint8_t stream[UART_BUFFER_SIZE];
static uint16_t stream_used;
static Struct_VTM_Keyboard_Snapshot keyboard_snapshot;
static bool keyboard_received;
static Struct_VTM_Keyboard_Snapshot keyboard_queue[VTM_KEYBOARD_QUEUE_SIZE];
static uint8_t keyboard_count;
static uint32_t keyboard_overflow_count;
#if H7_REFEREE_PROTOCOL == 2027
static Struct_VTM_Custom_Snapshot custom_snapshot;
static bool custom_received;
#endif

static uint16_t DecodeLittleU16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static void DecodeKeyboard(const uint8_t *frame)
{
    const uint8_t *data = frame + LEN_HEADER + LEN_CMDID;
    if (data[6] > 1U || data[7] > 1U)
        return;

    Struct_VTM_Keyboard_Snapshot next = {0};
    next.mouse_x = (int16_t)DecodeLittleU16(data);
    next.mouse_y = (int16_t)DecodeLittleU16(data + 2U);
    next.mouse_z = (int16_t)DecodeLittleU16(data + 4U);
    next.mouse_left = data[6];
    next.mouse_right = data[7];
    next.keyboard = DecodeLittleU16(data + 8U);
    next.frame_sequence = frame[3];
    next.received_ms = HAL_GetTick();
    next.sequence = keyboard_snapshot.sequence + 1U;
    keyboard_snapshot = next;
    keyboard_received = true;
    if (keyboard_count == VTM_KEYBOARD_QUEUE_SIZE)
    {
        // 不向消费者交付残缺序列，调用方检查累计溢出次数。
        keyboard_count = 0U;
        ++keyboard_overflow_count;
    }
    else
        keyboard_queue[keyboard_count++] = next;
}

/** 保留跨 DMA 回调的半帧。每次内层循环要么消耗字节，要么等待更多数据。 */
static void VTMReadData(uint8_t *buff, uint16_t length)
{
    if (buff == NULL)
        return;
    for (uint16_t i = 0U; i < length; ++i)
    {
        stream[stream_used++] = buff[i];
        uint16_t offset = 0U;
        while (offset < stream_used)
        {
            uint8_t *frame = stream + offset;
            const uint16_t remaining = stream_used - offset;
            uint32_t expected = 0U;
#if H7_VTM_TYPE_NEW
            if (frame[0] == RC_SOF1)
            {
                if (remaining < 2U)
                    break;
                if (frame[1] == RC_SOF2)
                    expected = RC_FRAME_LEN;
            }
            else if (frame[0] == REFEREE_SOF)
#else
            if (frame[0] == REFEREE_SOF)
#endif
            {
                if (remaining < LEN_HEADER)
                    break;
                if (Verify_CRC8_Check_Sum(frame, LEN_HEADER))
                    expected = DecodeLittleU16(frame + DATA_LENGTH) + LEN_HEADER + LEN_CMDID + LEN_TAIL;
            }
            if (expected == 0U || expected > sizeof(stream))
            {
                ++offset;
                continue;
            }
            if (remaining < expected)
                break;
            if (!Verify_CRC16_Check_Sum(frame, expected))
            {
                ++offset;
                continue;
            }

#if H7_VTM_TYPE_NEW
            if (frame[0] == RC_SOF1)
                memcpy(&vtm_info.rc_ctrl, frame, sizeof(RC_ctrl_t));
            else
#endif
            {
                const uint16_t command = DecodeLittleU16(frame + LEN_HEADER);
#if H7_REFEREE_PROTOCOL == 2027
                if (command == ID_robot_custom_data_3)
                {
                    if (expected != DATA_Offset + LEN_robot_custom_data_3 + LEN_TAIL)
                    {
                        offset += expected;
                        continue;
                    }
                    memcpy(&custom_snapshot.payload, frame + DATA_Offset, sizeof(custom_snapshot.payload));
                    custom_snapshot.frame_sequence = frame[SEQ];
                    custom_snapshot.received_ms = HAL_GetTick();
                    custom_received = true;
                }
#endif
                memcpy(&vtm_info.FrameHeader, frame, LEN_HEADER);
                vtm_info.CmdID = command;
                if (vtm_info.CmdID == VTM_KEYBOARD_ID &&
                    expected == LEN_HEADER + LEN_CMDID + VTM_KEYBOARD_SIZE + LEN_TAIL)
                    DecodeKeyboard(frame);
            }
            vtm_has_valid_frame = 1U;
            if (vtm_uart != NULL)
                VTMDaemonFeed();
            offset += expected;
        }
        if (offset != 0U)
        {
            stream_used -= offset;
            if (stream_used != 0U)
                memmove(stream, stream + offset, stream_used);
        }
    }
}

static void VTMRxCallback(uint8_t *buffer, uint16_t length)
{
    VTMReadData(buffer, length);
}

vtm_info_t *VTMInit(UART_HandleTypeDef *vtm_usart_handle)
{
    if (vtm_usart_handle == NULL)
        return NULL;

    if (!RefereeConfigureUart(vtm_usart_handle, VTM_UART_BAUDRATE))
        return NULL;
#if H7_REFEREE_PROTOCOL == 2027
    custom_received = false;
#endif
    if (!VTMDaemonRegister())
    {
        vtm_uart = NULL;
        return NULL;
    }
    memset(&vtm_info, 0, sizeof(vtm_info));
    vtm_has_valid_frame = 0U;
    stream_used = 0U;
    keyboard_received = false;
    keyboard_count = 0U;
    keyboard_overflow_count = 0U;
    memset(&keyboard_snapshot, 0, sizeof(keyboard_snapshot));
    vtm_uart = vtm_usart_handle;

    // vtm_info默认为全0,上电如果没连图传串口线会导致底盘乱跑
    // 所以初始化为摇杆归中
    vtm_info.rc_ctrl.rc.bit.stick_RH = 1024;
    vtm_info.rc_ctrl.rc.bit.stick_RV = 1024;
    vtm_info.rc_ctrl.rc.bit.stick_LV = 1024;
    vtm_info.rc_ctrl.rc.bit.stick_LH = 1024;
    vtm_info.rc_ctrl.rc.bit.dial = 1024;

    UART_Init(vtm_usart_handle, VTMRxCallback);
    return &vtm_info;
}

void VTMSend(uint8_t *send, uint16_t tx_len)
{
    if (vtm_uart != NULL && UART_Transmit_Data(vtm_uart, send, tx_len) == HAL_OK)
        osDelay(115);
}

void VTMReceiveData(uint8_t *data, uint16_t length)
{
    VTMReadData(data, length);
}

#if H7_REFEREE_PROTOCOL == 2027
bool VTMReadCustomSnapshot(Struct_VTM_Custom_Snapshot *snapshot)
{
    if (snapshot == NULL)
        return false;
    const uint32_t mask = SYS_Enter_Critical();
    const bool valid = custom_received;
    if (valid)
        *snapshot = custom_snapshot;
    SYS_Exit_Critical(mask);
    return valid;
}
#endif

bool VTMReadKeyboardSnapshot(Struct_VTM_Keyboard_Snapshot *snapshot)
{
    if (snapshot == NULL)
        return false;
    const uint32_t mask = SYS_Enter_Critical();
    const bool valid = keyboard_received;
    if (valid)
        *snapshot = keyboard_snapshot;
    SYS_Exit_Critical(mask);
    return valid;
}

void VTMTakeKeyboardBatch(Struct_VTM_Keyboard_Batch *batch)
{
    if (batch == NULL)
        return;
    const uint32_t mask = SYS_Enter_Critical();
    batch->received = keyboard_received;
    batch->latest = keyboard_snapshot;
    batch->overflow_count = keyboard_overflow_count;
    batch->count = keyboard_count;
    memcpy(batch->frames, keyboard_queue, keyboard_count * sizeof(keyboard_queue[0]));
    keyboard_count = 0U;
    SYS_Exit_Critical(mask);
}

uint8_t VTMIsEnabled(void) { return vtm_uart != NULL; }
uint8_t VTMIsOnline(void)
{
    return VTMIsEnabled() && vtm_has_valid_frame && VTMDaemonIsOnline();
}
uint8_t VTMIsDataValid(void) { return VTMIsOnline(); }
uint8_t VTMIsHealthy(void) { return VTMIsEnabled() && VTMIsDataValid(); }
