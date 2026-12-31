/**
 ******************************************************************************
 * @file    bsp_can.c
 * @brief   板级支持包：CAN 总线驱动实现
 * @details 提供接收回调分发、插入队列和多 ID 周期缓冲。
 * @author  zzm
 * @date    2026-05-18
 * @version v2.1
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_can.h"
#include "cmsis_os2.h"
#include "sys_critical.h"
#include "sys_timestamp.h"
#include "FreeRTOS.h"

#include <string.h>

/* -1 保留 CubeMX 配置，0 强制 Classic，1 启用 64 字节 FD 无变速。 */
#ifndef H7_CAN1_FD
#define H7_CAN1_FD (-1)
#endif
#ifndef H7_CAN2_FD
#define H7_CAN2_FD (-1)
#endif
#ifndef H7_CAN3_FD
#define H7_CAN3_FD (-1)
#endif

#ifndef H7_CAN1_EXTENDED
#define H7_CAN1_EXTENDED 0
#endif
#ifndef H7_CAN2_EXTENDED
#define H7_CAN2_EXTENDED 0
#endif
#ifndef H7_CAN3_EXTENDED
#define H7_CAN3_EXTENDED 0
#endif

/* Private macros ------------------------------------------------------------*/

/** 最多允许注册的接收回调数量。 */
#define MAX_CAN_CALLBACKS  (16)

/** 周期发送槽总数；每个不同的 (FDCAN, CAN ID) 占用一个槽。 */
#define CAN_TX_SLOT_COUNT  (32)

/** 插入发送队列能够缓存的消息数量。 */
#define CAN_TX_QUEUE_DEPTH (16)
#define CAN_BUS_COUNT (3)
#define CAN_TX_HW_BUFFER_COUNT (32U)
#define CAN_BUS_RECOVERY_INTERVAL_US (100000U)
#define CAN_ALL_IDS (0xFFFFFFFFU)

/* Private types -------------------------------------------------------------*/

/**
 * @brief 一项 CAN 接收回调注册记录。
 * @note hfdcan、帧类型和 ID 共同组成唯一键。
 */
typedef struct
{
    uint32_t ID;                 /*!< 要监听的 ID。 */
    Enum_CAN_Id_Type id_type;
    uint32_t mask;
    int8_t fd_filter;            /*!< -1 接收两种格式，0 仅 Classic，1 仅 FD。 */
    FDCAN_HandleTypeDef *hfdcan; /*!< 要监听的 FDCAN 总线。 */
    CAN_RxCallback_t func;       /*!< 收到匹配报文时调用的函数。 */
    uint8_t is_used;             /*!< 该注册项是否已经启用。 */
    void *context;               /*!< 原样传回回调的设备实例或用户数据。 */
} CAN_CallbackEntry_t;

/**
 * @brief 一个周期发送槽。
 * @note 普通槽按 (FDCAN, 帧类型, ID)，owner 槽按 (FDCAN, 帧类型, owner)。
 */
typedef struct
{
    Struct_CAN_Tx_Msg message;  /*!< Classic 整帧；FD 只用总线、ID、类型和长度。 */
    uint8_t fd_data[FDCAN_FD_MAX_PAYLOAD];
    bool is_fd;
    bool brs;
    const void *owner;          /*!< NULL 使用 ID 键，否则使用固定设备所有者键。 */
    uint64_t timestamp_us;      /*!< 最近一次发布时间。 */
    uint32_t version;           /*!< 发布版本；每次更新消息时递增。 */
    uint32_t sent_version;      /*!< 最近一次成功写入硬件 FIFO 或已作废的版本。 */
    uint32_t motion_generation; /*!< 指定键被停用/清槽时递增。 */
    uint8_t is_used;            /*!< 该槽是否已经分配给某个发送键。 */
} Struct_CAN_Tx_Slot;

typedef struct
{
    Struct_CAN_Tx_Msg message;
    uint64_t timestamp_us;
    uint32_t bus_generation;
    uint32_t stop_generation;
    const Struct_CAN_Tx_Slot *motion_slot;
    uint32_t motion_generation;
} CAN_Queued_Tx_t;

#define CAN_TX_QUEUE_WORDS (CAN_TX_QUEUE_DEPTH * ((sizeof(CAN_Queued_Tx_t) + 3U) / 4U))

/* Private variables ---------------------------------------------------------*/

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

static CAN_CallbackEntry_t Can_RxCallbacks[MAX_CAN_CALLBACKS];
static Struct_CAN_Tx_Slot Can_TxSlots[CAN_TX_SLOT_COUNT];
static uint16_t Can_TxRoundRobin;

static osMessageQueueId_t Can_TxQueue[CAN_BUS_COUNT];
static StaticQueue_t Can_TxQueueControl[CAN_BUS_COUNT];
static uint32_t Can_TxQueueStorage[CAN_BUS_COUNT][CAN_TX_QUEUE_WORDS];
static CAN_Queued_Tx_t Can_TxPendingMessage[CAN_BUS_COUNT];
static uint8_t Can_TxPending[CAN_BUS_COUNT];
static Struct_CAN_Tx_Stats Can_TxStats;
static uint64_t Can_LastRecovery[CAN_BUS_COUNT];
static uint32_t Can_BusGeneration[CAN_BUS_COUNT];
static uint32_t Can_StopGeneration;
static uint64_t Can_StopTimestampUs;
static uint32_t Can_TxMotionBuffers[CAN_BUS_COUNT];
static uint64_t Can_TxHwTimestampUs[CAN_BUS_COUNT][CAN_TX_HW_BUFFER_COUNT];
static uint32_t Can_TxHwMotionId[CAN_BUS_COUNT][CAN_TX_HW_BUFFER_COUNT];
static Enum_CAN_Id_Type Can_TxHwMotionIdType[CAN_BUS_COUNT][CAN_TX_HW_BUFFER_COUNT];
static const void *Can_TxHwMotionOwner[CAN_BUS_COUNT][CAN_TX_HW_BUFFER_COUNT];

static void BSP_CAN_SaturatingIncrement(uint32_t *counter)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (*counter != UINT32_MAX)
    {
        (*counter)++;
    }
    __DMB();
    __set_PRIMASK(primask);
}

/* Private function declarations ---------------------------------------------*/

static bool BSP_CAN_HandleIsValid(FDCAN_HandleTypeDef *hfdcan);
static uint8_t BSP_CAN_BusIndex(FDCAN_HandleTypeDef *hfdcan);
static bool BSP_CAN_MessageIsValid(const Struct_CAN_Tx_Msg *message);
static uint32_t BSP_CAN_EnterCritical(void);
static void BSP_CAN_ExitCritical(uint32_t primask);
static void BSP_CAN_ConfigBus(FDCAN_HandleTypeDef *hfdcan, int fd_mode);

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 判断 FDCAN 句柄是否属于 BSP 管理的三条总线。
 * @param hfdcan 待检查的 FDCAN 句柄。
 * @return true 是有效句柄；false 不是有效句柄。
 */
static bool BSP_CAN_HandleIsValid(FDCAN_HandleTypeDef *hfdcan)
{
    return hfdcan == &hfdcan1 ||
           hfdcan == &hfdcan2 ||
           hfdcan == &hfdcan3;
}

bool BSP_CAN_IsFdEnabled(FDCAN_HandleTypeDef *hfdcan)
{
    return BSP_CAN_HandleIsValid(hfdcan) &&
           (hfdcan->Init.FrameFormat == FDCAN_FRAME_FD_NO_BRS ||
            hfdcan->Init.FrameFormat == FDCAN_FRAME_FD_BRS);
}

// 本工程 HAL 的 DataLength 是未移位的 DLC，元素容量以包含两字头的 32 位字数表示。
static const uint8_t Can_DlcBytes[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

static uint8_t BSP_CAN_FdDlc(uint8_t length)
{
    for (uint8_t dlc = 0U; dlc < 16U; ++dlc)
    {
        if (length <= Can_DlcBytes[dlc])
            return dlc;
    }
    return 0U;
}

uint8_t BSP_CAN_QuantizeFdLen(uint8_t raw_len)
{
    return Can_DlcBytes[BSP_CAN_FdDlc(raw_len)];
}

static uint8_t BSP_CAN_BusIndex(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == &hfdcan1) return 0U;
    if (hfdcan == &hfdcan2) return 1U;
    return 2U;
}

bool BSP_CAN_ExtendedEnabled(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == &hfdcan1) return H7_CAN1_EXTENDED != 0;
    if (hfdcan == &hfdcan2) return H7_CAN2_EXTENDED != 0;
    if (hfdcan == &hfdcan3) return H7_CAN3_EXTENDED != 0;
    return false;
}

static bool BSP_CAN_IdIsValid(FDCAN_HandleTypeDef *hfdcan,
                              uint32_t id, Enum_CAN_Id_Type id_type)
{
    if (!BSP_CAN_HandleIsValid(hfdcan)) return false;
    if (id_type == CAN_ID_STANDARD) return id <= 0x7FFU;
    return id_type == CAN_ID_EXTENDED && id <= 0x1FFFFFFFU &&
           BSP_CAN_ExtendedEnabled(hfdcan);
}

/**
 * @brief 检查发送消息是否满足当前 Classic CAN 发送接口的要求。
 * @param message 待检查的发送消息。
 * @return true 消息有效；false 消息为空、总线无效、ID 越界或长度无效。
 */
static bool BSP_CAN_MessageIsValid(const Struct_CAN_Tx_Msg *message)
{
    return message != NULL &&
           BSP_CAN_IdIsValid(message->hfdcan, message->id, message->id_type) &&
           message->len > 0 &&
           message->len <= FDCAN_MAX_PAYLOAD;
}

/**
 * @brief 关闭中断并进入用于保护 CAN 共享数据的临界区。
 * @return 进入临界区前的 PRIMASK，用于恢复原来的中断状态。
 * @note 必须与 BSP_CAN_ExitCritical 成对调用。
 */
static uint32_t BSP_CAN_EnterCritical(void)
{
    return SYS_Enter_Critical();
}

/**
 * @brief 退出临界区，并恢复进入前的中断状态。
 * @param primask BSP_CAN_EnterCritical 返回的原始 PRIMASK。
 */
static void BSP_CAN_ExitCritical(uint32_t primask)
{
    SYS_Exit_Critical(primask);
}

/**
 * @brief 配置并启动一条 FDCAN 总线的接收功能。
 * @param hfdcan 要配置的 FDCAN 总线句柄。
 * @details 标准数据帧进入 RX FIFO0；仅开启扩展帧的总线接收扩展数据帧，
 *          随后启用 FIFO0 新消息中断并启动外设。
 */
static void BSP_CAN_ConfigBus(FDCAN_HandleTypeDef *hfdcan, int fd_mode)
{
    // 三路 MX 初始化完成后、滤波和 Start 之前应用清单；沿用原时序、偏移和 FIFO 数量。
    if (fd_mode >= 0)
    {
        hfdcan->Init.FrameFormat = fd_mode ? FDCAN_FRAME_FD_NO_BRS : FDCAN_FRAME_CLASSIC;
        if (fd_mode)
        {
            hfdcan->Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_64;
            hfdcan->Init.TxElmtSize = FDCAN_DATA_BYTES_64;
        }
        if (HAL_FDCAN_Init(hfdcan) != HAL_OK)
        {
            Error_Handler();
            return;
        }
    }
    FDCAN_FilterTypeDef filter = {0};

    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0x000;
    filter.FilterID2 = 0x000;

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                     FDCAN_REJECT,
                                     BSP_CAN_ExtendedEnabled(hfdcan) ?
                                         FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_ActivateNotification(hfdcan,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                       0) != HAL_OK ||
        HAL_FDCAN_Start(hfdcan) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
 * @brief 初始化 CAN BSP 使用的软件资源并启动三条 FDCAN 总线。
 * @details 清空周期发送槽和待重试插入消息，复位轮询位置，
 *          并在首次调用时创建插入发送队列。
 * @note 消息队列创建失败时调用 Error_Handler。
 */
void BSP_CAN_ConfigInit(void)
{
    uint8_t bus;
    memset(Can_TxSlots, 0, sizeof(Can_TxSlots));
    Can_TxRoundRobin = 0;
    memset(Can_TxPendingMessage, 0, sizeof(Can_TxPendingMessage));
    memset(Can_TxPending, 0, sizeof(Can_TxPending));
    memset(&Can_TxStats, 0, sizeof(Can_TxStats));
    memset(Can_LastRecovery, 0, sizeof(Can_LastRecovery));
    memset(Can_BusGeneration, 0, sizeof(Can_BusGeneration));
    Can_StopGeneration = 0U;
    Can_StopTimestampUs = 0U;
    memset(Can_TxMotionBuffers, 0, sizeof(Can_TxMotionBuffers));
    memset(Can_TxHwTimestampUs, 0, sizeof(Can_TxHwTimestampUs));
    memset(Can_TxHwMotionId, 0, sizeof(Can_TxHwMotionId));
    memset(Can_TxHwMotionIdType, 0, sizeof(Can_TxHwMotionIdType));
    memset(Can_TxHwMotionOwner, 0, sizeof(Can_TxHwMotionOwner));

    for (bus = 0U; bus < CAN_BUS_COUNT; ++bus)
    {
        if (Can_TxQueue[bus] == NULL)
        {
            const osMessageQueueAttr_t attr = {
                .cb_mem = &Can_TxQueueControl[bus],
                .cb_size = sizeof(Can_TxQueueControl[bus]),
                .mq_mem = Can_TxQueueStorage[bus],
                .mq_size = sizeof(Can_TxQueueStorage[bus])
            };
            Can_TxQueue[bus] = osMessageQueueNew(CAN_TX_QUEUE_DEPTH,
                                                 sizeof(CAN_Queued_Tx_t),
                                                 &attr);
        }
        if (Can_TxQueue[bus] == NULL)
        {
            Error_Handler();
        }
    }

    BSP_CAN_ConfigBus(&hfdcan1, H7_CAN1_FD);
    BSP_CAN_ConfigBus(&hfdcan2, H7_CAN2_FD);
    BSP_CAN_ConfigBus(&hfdcan3, H7_CAN3_FD);
}

/**
 * @brief 按 (FDCAN 句柄, CAN ID) 注册接收回调。
 * @param can_id 要监听的标准帧 ID。
 * @param hfdcan 要监听的 FDCAN 总线句柄。
 * @param callback 收到匹配报文时调用的函数。
 * @param context 原样传回 callback 的设备实例或用户数据。
 * @return true 注册成功；false 注册表已满或相同键已经存在。
 * @note 注册过程在临界区内完成，可以避免接收中断看到尚未填写完整的表项。
 */
bool BSP_CAN_RegisterCallback(uint32_t can_id,
                              FDCAN_HandleTypeDef *hfdcan,
                              CAN_RxCallback_t callback,
                              void *context)
{
    return BSP_CAN_RegisterCallbackEx(can_id, CAN_ID_STANDARD, hfdcan, callback, context);
}

bool BSP_CAN_RegisterCallbackEx(uint32_t can_id, Enum_CAN_Id_Type id_type,
                                FDCAN_HandleTypeDef *hfdcan,
                                CAN_RxCallback_t callback, void *context)
{
    return BSP_CAN_RegisterMaskedCallback(can_id,
        id_type == CAN_ID_STANDARD ? 0x7FFU : 0x1FFFFFFFU,
        id_type, hfdcan, callback, context);
}

static bool BSP_CAN_RegisterFiltered(uint32_t can_id, uint32_t mask, Enum_CAN_Id_Type id_type,
                                     FDCAN_HandleTypeDef *hfdcan, CAN_RxCallback_t callback,
                                     void *context, int8_t fd_filter)
{
    uint32_t primask;
    uint16_t index;
    int16_t free_index = -1;

    if (callback == NULL || !BSP_CAN_IdIsValid(hfdcan, can_id, id_type) ||
        !BSP_CAN_IdIsValid(hfdcan, mask, id_type) || mask == 0U || (can_id & ~mask) != 0U)
        return false;
    primask = BSP_CAN_EnterCritical();
    for (index = 0; index < MAX_CAN_CALLBACKS; index++)
    {
        if (Can_RxCallbacks[index].is_used != 0)
        {
            if (Can_RxCallbacks[index].hfdcan == hfdcan &&
                ((Can_RxCallbacks[index].ID ^ can_id) & Can_RxCallbacks[index].mask & mask) == 0U &&
                Can_RxCallbacks[index].id_type == id_type)
            {
                BSP_CAN_ExitCritical(primask);
                return false;
            }
        }
        else if (free_index < 0)
        {
            free_index = (int16_t)index;
        }
    }

    if (free_index < 0)
    {
        BSP_CAN_ExitCritical(primask);
        return false;
    }

    index = (uint16_t)free_index;
    Can_RxCallbacks[index].ID = can_id;
    Can_RxCallbacks[index].mask = mask;
    Can_RxCallbacks[index].fd_filter = fd_filter;
    Can_RxCallbacks[index].id_type = id_type;
    Can_RxCallbacks[index].hfdcan = hfdcan;
    Can_RxCallbacks[index].func = callback;
    Can_RxCallbacks[index].context = context;

    /* 最后启用表项，保证接收中断只会读取已经填写完整的内容。 */
    Can_RxCallbacks[index].is_used = 1;

    BSP_CAN_ExitCritical(primask);
    return true;
}

bool BSP_CAN_RegisterMaskedCallback(uint32_t can_id, uint32_t mask, Enum_CAN_Id_Type id_type,
                                    FDCAN_HandleTypeDef *hfdcan,
                                    CAN_RxCallback_t callback, void *context)
{
    return BSP_CAN_RegisterFiltered(can_id, mask, id_type, hfdcan, callback, context, -1);
}

bool BSP_CAN_RegisterFrameCallback(uint32_t can_id, FDCAN_HandleTypeDef *hfdcan, bool fd,
                                   CAN_RxCallback_t callback, void *context)
{
    if (fd && !BSP_CAN_IsFdEnabled(hfdcan)) return false;
    return BSP_CAN_RegisterFiltered(can_id, 0x7FFU, CAN_ID_STANDARD, hfdcan, callback, context, fd ? 1 : 0);
}

void BSP_CAN_UnregisterCallbackEx(uint32_t can_id, Enum_CAN_Id_Type id_type,
                                  FDCAN_HandleTypeDef *hfdcan, void *context)
{
    const uint32_t primask = BSP_CAN_EnterCritical();
    for (uint16_t index = 0; index < MAX_CAN_CALLBACKS; ++index)
    {
        CAN_CallbackEntry_t *entry = &Can_RxCallbacks[index];
        if (entry->is_used && entry->hfdcan == hfdcan && entry->ID == can_id &&
            entry->id_type == id_type && entry->context == context &&
            entry->mask == (id_type == CAN_ID_STANDARD ? 0x7FFU : 0x1FFFFFFFU))
        {
            memset(entry, 0, sizeof(*entry));
            break;
        }
    }
    BSP_CAN_ExitCritical(primask);
}

/**
 * @brief HAL 的 FDCAN RX FIFO0 中断回调入口。
 * @param hfdcan 触发本次中断的 FDCAN 总线句柄。
 * @param RxFifo0ITs FIFO0 中断事件标志。
 * @details 函数处理进入时 FIFO0 已有的帧，并按完整键分发给已注册回调。
 * @note 用户回调在中断上下文中执行，不应阻塞。
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx_header;
    /* 当前 HAL 按 DLC 表复制，Classic DLC 9..15 也可能复制 12..64 字节。
     * 必须先容纳 HAL 的最大写入，再按 Classic 语义向设备层提供最多 8 字节。 */
    uint8_t rx_data[FDCAN_FD_MAX_PAYLOAD];
    uint32_t rx_length;
    uint16_t index;

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0)
    {
        return;
    }

    /* 只处理进入 ISR 时已有的帧，持续流量不能无限延长中断。 */
    uint32_t remaining = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0);
    while (remaining-- > 0)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan,
                                   FDCAN_RX_FIFO0,
                                   &rx_header,
                                   rx_data) != HAL_OK)
        {
            break;
        }

        const Enum_CAN_Id_Type id_type = rx_header.IdType == FDCAN_STANDARD_ID ?
                                          CAN_ID_STANDARD : CAN_ID_EXTENDED;
        if ((rx_header.IdType != FDCAN_STANDARD_ID && rx_header.IdType != FDCAN_EXTENDED_ID) ||
            !BSP_CAN_IdIsValid(hfdcan, rx_header.Identifier, id_type) ||
            rx_header.RxFrameType != FDCAN_DATA_FRAME ||
            rx_header.DataLength >= 16U)
        {
            continue;
        }
        if (rx_header.FDFormat == FDCAN_FD_CAN && BSP_CAN_IsFdEnabled(hfdcan))
        {
            rx_length = Can_DlcBytes[rx_header.DataLength];
            if (hfdcan->Init.RxFifo0ElmtSize < 2U + (rx_length + 3U) / 4U)
                continue;
        }
        else if (rx_header.FDFormat == FDCAN_CLASSIC_CAN)
        {
            rx_length = rx_header.DataLength <= FDCAN_MAX_PAYLOAD ?
                        rx_header.DataLength : FDCAN_MAX_PAYLOAD;
        }
        else
        {
            continue;
        }

        for (index = 0; index < MAX_CAN_CALLBACKS; index++)
        {
            if (Can_RxCallbacks[index].is_used != 0 &&
                Can_RxCallbacks[index].hfdcan == hfdcan &&
                Can_RxCallbacks[index].ID == (rx_header.Identifier & Can_RxCallbacks[index].mask) &&
                Can_RxCallbacks[index].id_type == id_type &&
                (Can_RxCallbacks[index].fd_filter < 0 ||
                 Can_RxCallbacks[index].fd_filter == (rx_header.FDFormat == FDCAN_FD_CAN)))
            {
                Can_RxCallbacks[index].func(hfdcan,
                                            rx_header.Identifier,
                                            rx_data,
                                            rx_length,
                                            Can_RxCallbacks[index].context);
                break;
            }
        }
    }
}

/* 调用方持有临界区；按 (总线, 帧类型, owner/ID) 查找或分配槽位。 */
static Struct_CAN_Tx_Slot *BSP_CAN_GetOrAllocSlot(const Struct_CAN_Tx_Msg *tx_msg, const void *owner, bool is_fd)
{
    int16_t free_index = -1;
    for (uint16_t index = 0; index < CAN_TX_SLOT_COUNT; index++)
    {
        Struct_CAN_Tx_Slot *slot = &Can_TxSlots[index];
        if (slot->is_used != 0)
        {
            if (slot->message.hfdcan == tx_msg->hfdcan &&
                slot->message.id_type == tx_msg->id_type &&
                slot->is_fd == is_fd && slot->owner == owner &&
                (owner != NULL || slot->message.id == tx_msg->id))
            {
                return slot;
            }
        }
        else if (free_index < 0)
        {
            free_index = (int16_t)index;
        }
    }

    if (free_index < 0)
    {
        return NULL;
    }

    Struct_CAN_Tx_Slot *slot = &Can_TxSlots[free_index];
    memset(slot, 0, sizeof(*slot));
    slot->message.hfdcan = tx_msg->hfdcan;
    slot->message.id_type = tx_msg->id_type;
    slot->message.id = tx_msg->id;
    slot->owner = owner;
    slot->is_fd = is_fd;
    slot->is_used = 1U;
    return slot;
}

static uint32_t BSP_CAN_GetHardwareRequests(const FDCAN_GlobalTypeDef *instance)
{
    return instance->TXBRP & ~instance->TXBCR;
}

static bool BSP_CAN_Submit(const Struct_CAN_Tx_Msg *tx_msg, bool motion, const void *owner)
{
    if (!BSP_CAN_MessageIsValid(tx_msg))
    {
        return false;
    }
    const uint8_t bus = BSP_CAN_BusIndex(tx_msg->hfdcan);
    if (Can_TxQueue[bus] == NULL)
    {
        return false;
    }

    const uint32_t primask = BSP_CAN_EnterCritical();
    const Struct_CAN_Tx_Slot *slot = motion ? BSP_CAN_GetOrAllocSlot(tx_msg, owner, false) : NULL;
    if (motion && slot == NULL)
    {
        BSP_CAN_SaturatingIncrement(&Can_TxStats.periodic_slot_full_count);
        BSP_CAN_ExitCritical(primask);
        return false;
    }
    CAN_Queued_Tx_t queued = {0};
    queued.message = *tx_msg;
    memset(&queued.message.data[tx_msg->len], 0, FDCAN_MAX_PAYLOAD - tx_msg->len);
    queued.timestamp_us = SYS_Timestamp_Get_Microsecond();
    queued.bus_generation = Can_BusGeneration[bus];
    queued.stop_generation = Can_StopGeneration;
    queued.motion_slot = slot;
    queued.motion_generation = motion ? slot->motion_generation : 0U;
    BSP_CAN_ExitCritical(primask);

    if (osMessageQueuePut(Can_TxQueue[bus], &queued, 0, 0) != osOK)
    {
        BSP_CAN_SaturatingIncrement(&Can_TxStats.submit_queue_full_count);
        return false;
    }
    return true;
}

/**
 * @brief 将一帧消息复制到插入发送队列。
 * @param tx_msg 要提交的完整 CAN 消息。
 * @return true 入队成功；false 消息无效、队列未创建或队列已满。
 * @note 超时时间为零，本函数不会等待空闲队列位置。
 */
bool CAN_Tx_Submit(const Struct_CAN_Tx_Msg *tx_msg)
{
    return BSP_CAN_Submit(tx_msg, false, NULL);
}

bool CAN_Tx_SubmitMotion(const Struct_CAN_Tx_Msg *tx_msg)
{
    return BSP_CAN_Submit(tx_msg, true, NULL);
}

bool CAN_Tx_SubmitMotionOwned(const Struct_CAN_Tx_Msg *tx_msg, const void *owner)
{
    return owner != NULL && BSP_CAN_Submit(tx_msg, true, owner);
}

/**
 * @brief 发布某个 (FDCAN 句柄, 帧类型, ID/owner) 的最新周期发送数据。
 */
static bool BSP_CAN_Perform(const Struct_CAN_Tx_Msg *tx_msg, const void *owner,
                            bool stamped, uint64_t timestamp_us, const Struct_CAN_FD_Tx_Msg *fd)
{
    Struct_CAN_Tx_Slot *slot;
    uint32_t primask;
    if (fd == NULL && !BSP_CAN_MessageIsValid(tx_msg))
        return false;
    const uint8_t bus = BSP_CAN_BusIndex(tx_msg->hfdcan);

    primask = BSP_CAN_EnterCritical();
    if (stamped && ((Can_StopGeneration != 0U && timestamp_us <= Can_StopTimestampUs) ||
                    (Can_LastRecovery[bus] != 0U && timestamp_us <= Can_LastRecovery[bus])))
    {
        BSP_CAN_ExitCritical(primask);
        return false;
    }

    slot = BSP_CAN_GetOrAllocSlot(tx_msg, owner, fd != NULL);
    if (slot == NULL)
    {
        BSP_CAN_SaturatingIncrement(&Can_TxStats.periodic_slot_full_count);
        BSP_CAN_ExitCritical(primask);
        return false;
    }

    /* 原位替换整帧，owner 槽切换模式时不会遗留旧 ID 的待发送目标。 */
    slot->message = *tx_msg;
    if (fd != NULL)
    {
        slot->brs = fd->brs;
        memcpy(slot->fd_data, fd->data, fd->len);
        memset(slot->fd_data + fd->len, 0, tx_msg->len - fd->len);
    }
    else
    {
        memset(&slot->message.data[tx_msg->len], 0, FDCAN_MAX_PAYLOAD - tx_msg->len);
    }
    slot->owner = owner;
    slot->timestamp_us = stamped ? timestamp_us : SYS_Timestamp_Get_Microsecond();
    slot->version++;

    BSP_CAN_ExitCritical(primask);
    return true;
}

bool CAN_Tx_Perform(const Struct_CAN_Tx_Msg *tx_msg)
{
    return BSP_CAN_Perform(tx_msg, NULL, false, 0U, NULL);
}

bool CAN_Tx_PerformStamped(const Struct_CAN_Tx_Msg *tx_msg, uint64_t timestamp_us)
{
    return BSP_CAN_Perform(tx_msg, NULL, true, timestamp_us, NULL);
}

bool CAN_Tx_PerformOwned(const Struct_CAN_Tx_Msg *tx_msg, const void *owner)
{
    return owner != NULL && BSP_CAN_Perform(tx_msg, owner, false, 0U, NULL);
}

static bool BSP_CAN_PerformFd(const Struct_CAN_FD_Tx_Msg *fd, bool stamped, uint64_t timestamp_us)
{
    if (fd == NULL || !BSP_CAN_IsFdEnabled(fd->hfdcan) ||
        !BSP_CAN_IdIsValid(fd->hfdcan, fd->id, fd->id_type) ||
        (fd->brs && fd->hfdcan->Init.FrameFormat != FDCAN_FRAME_FD_BRS))
        return false;
    const uint8_t length = BSP_CAN_QuantizeFdLen(fd->len);
    if (length == 0U || fd->hfdcan->Init.TxElmtSize < 2U + (length + 3U) / 4U)
        return false;
    const Struct_CAN_Tx_Msg key = {
        .hfdcan = fd->hfdcan, .id = fd->id, .len = length, .id_type = fd->id_type
    };
    return BSP_CAN_Perform(&key, NULL, stamped, timestamp_us, fd);
}

bool CAN_Tx_PerformFd(const Struct_CAN_FD_Tx_Msg *tx_msg)
{
    return BSP_CAN_PerformFd(tx_msg, false, 0U);
}

bool CAN_Tx_PerformFdStamped(const Struct_CAN_FD_Tx_Msg *tx_msg, uint64_t timestamp_us)
{
    return BSP_CAN_PerformFd(tx_msg, true, timestamp_us);
}

/**
 * @brief 尝试把一帧消息写入对应 FDCAN 的硬件发送 FIFO。
 * @note 调用方持有临界区，使硬件入队与缓冲时间戳/运动标记登记保持原子性。
 */
static bool BSP_CAN_SendMsg(const Struct_CAN_Tx_Msg *message, uint64_t timestamp_us,
                            const Struct_CAN_Tx_Slot *slot)
{
    FDCAN_TxHeaderTypeDef tx_header = {0};
    const bool fd = slot != NULL && slot->is_fd;
    if (!fd && !BSP_CAN_MessageIsValid(message))
        return false;
    if ((message->hfdcan->Instance->PSR & FDCAN_PSR_BO) != 0U ||
        (message->hfdcan->Instance->CCCR & FDCAN_CCCR_INIT) != 0U)
    {
        return false;
    }
    if (HAL_FDCAN_GetTxFifoFreeLevel(message->hfdcan) == 0)
    {
        BSP_CAN_SaturatingIncrement(&Can_TxStats.hardware_fifo_full_count);
        return false;
    }

    tx_header.Identifier = message->id;
    tx_header.IdType = message->id_type == CAN_ID_STANDARD ? FDCAN_STANDARD_ID : FDCAN_EXTENDED_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = fd ? BSP_CAN_FdDlc(message->len) : message->len;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = fd && slot->brs ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    tx_header.FDFormat = fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;

    if (HAL_FDCAN_AddMessageToTxFifoQ(message->hfdcan,
                                      &tx_header,
                                      fd ? slot->fd_data : message->data) != HAL_OK)
    {
        BSP_CAN_SaturatingIncrement(&Can_TxStats.hal_send_error_count);
        return false;
    }

    const uint32_t buffer = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(message->hfdcan);
    if (buffer != 0U)
    {
        const uint32_t index = POSITION_VAL(buffer);
        if (index < CAN_TX_HW_BUFFER_COUNT)
        {
            const uint8_t bus = BSP_CAN_BusIndex(message->hfdcan);
            Can_TxHwTimestampUs[bus][index] = timestamp_us;
            Can_TxMotionBuffers[bus] &= ~buffer;
            if (slot != NULL)
            {
                Can_TxHwMotionId[bus][index] = message->id;
                Can_TxHwMotionIdType[bus][index] = message->id_type;
                Can_TxHwMotionOwner[bus][index] = slot->owner;
                Can_TxMotionBuffers[bus] |= buffer;
            }
        }
    }
    return true;
}

/* 调用方持有临界区；match_owner=true 时按 (hfdcan, id_type, owner) 匹配，否则按 ID 匹配。 */
static void BSP_CAN_DiscardSlotsInternal(FDCAN_HandleTypeDef *hfdcan,
                                         Enum_CAN_Id_Type id_type,
                                         uint32_t id,
                                         bool match_owner,
                                         const void *owner)
{
    for (uint16_t i = 0; i < CAN_TX_SLOT_COUNT; i++)
    {
        Struct_CAN_Tx_Slot *slot = &Can_TxSlots[i];
        if (slot->is_used == 0U)
        {
            continue;
        }
        if (hfdcan != NULL && slot->message.hfdcan != hfdcan)
        {
            continue;
        }
        if (match_owner)
        {
            if (slot->owner != owner || slot->message.id_type != id_type)
            {
                continue;
            }
        }
        else if (id != CAN_ALL_IDS)
        {
            if (slot->owner != NULL || slot->message.id_type != id_type || slot->message.id != id)
            {
                continue;
            }
        }
        slot->sent_version = slot->version;
        slot->motion_generation++;
    }

    FDCAN_HandleTypeDef *buses[CAN_BUS_COUNT] = {&hfdcan1, &hfdcan2, &hfdcan3};
    for (uint8_t bus = 0U; bus < CAN_BUS_COUNT; ++bus)
    {
        if (hfdcan != NULL && buses[bus] != hfdcan)
        {
            continue;
        }
        FDCAN_GlobalTypeDef *instance = buses[bus]->Instance;
        /* 仅按硬件实际挂起位 TXBRP 收缩标记，不因写入 TXBCR 而提前清除，
         * 确保 Bus-Off 恢复能继续等待尚未完成取消的运动帧。 */
        Can_TxMotionBuffers[bus] &= instance->TXBRP;
        uint32_t active_motion = Can_TxMotionBuffers[bus] & BSP_CAN_GetHardwareRequests(instance);
        uint32_t cancel = 0U;
        while (active_motion != 0U)
        {
            const uint32_t index = POSITION_VAL(active_motion);
            const uint32_t buffer = 1UL << index;
            bool matched = false;
            if (match_owner)
            {
                matched = Can_TxHwMotionOwner[bus][index] == owner &&
                          Can_TxHwMotionIdType[bus][index] == id_type;
            }
            else if (id == CAN_ALL_IDS)
            {
                matched = true;
            }
            else
            {
                matched = Can_TxHwMotionOwner[bus][index] == NULL &&
                          Can_TxHwMotionIdType[bus][index] == id_type &&
                          Can_TxHwMotionId[bus][index] == id;
            }
            if (matched)
            {
                cancel |= buffer;
            }
            active_motion &= ~buffer;
        }
        if (cancel != 0U)
        {
            instance->TXBCR = cancel;
        }
    }
}

void BSP_CAN_DiscardPendingSlots(void)
{
    const uint32_t primask = BSP_CAN_EnterCritical();
    Can_StopGeneration++;
    Can_StopTimestampUs = SYS_Timestamp_Get_Microsecond();
    BSP_CAN_DiscardSlotsInternal(NULL, CAN_ID_STANDARD, CAN_ALL_IDS, false, NULL);
    BSP_CAN_ExitCritical(primask);
}

void BSP_CAN_DiscardPendingSlotEx(FDCAN_HandleTypeDef *hfdcan, Enum_CAN_Id_Type id_type, uint32_t id)
{
    if (!BSP_CAN_IdIsValid(hfdcan, id, id_type))
    {
        return;
    }
    const uint32_t primask = BSP_CAN_EnterCritical();
    BSP_CAN_DiscardSlotsInternal(hfdcan, id_type, id, false, NULL);
    BSP_CAN_ExitCritical(primask);
}

void BSP_CAN_DiscardPendingSlot(FDCAN_HandleTypeDef *hfdcan, uint32_t id)
{
    BSP_CAN_DiscardPendingSlotEx(hfdcan, CAN_ID_STANDARD, id);
}

void BSP_CAN_DiscardPendingOwned(FDCAN_HandleTypeDef *hfdcan, Enum_CAN_Id_Type id_type, const void *owner)
{
    if (!BSP_CAN_HandleIsValid(hfdcan) || owner == NULL)
    {
        return;
    }
    const uint32_t primask = BSP_CAN_EnterCritical();
    BSP_CAN_DiscardSlotsInternal(hfdcan, id_type, CAN_ALL_IDS, true, owner);
    BSP_CAN_ExitCritical(primask);
}

static void BSP_CAN_ExpireHardwareRequests(uint8_t bus, FDCAN_GlobalTypeDef *instance, uint64_t now)
{
    /* 仅取消超时的运动/使能帧硬件缓冲，避免误取消已入硬件 FIFO 的失能等管理命令。 */
    uint32_t active_motion = Can_TxMotionBuffers[bus] & BSP_CAN_GetHardwareRequests(instance);
    Can_TxMotionBuffers[bus] &= instance->TXBRP;
    uint32_t cancel = 0U;
    while (active_motion != 0U)
    {
        const uint32_t index = POSITION_VAL(active_motion);
        const uint32_t buffer = 1UL << index;
        if (now - Can_TxHwTimestampUs[bus][index] > CAN_TX_SLOT_MAX_AGE_US)
        {
            cancel |= buffer;
        }
        active_motion &= ~buffer;
    }
    if (cancel != 0U)
    {
        instance->TXBCR = cancel;
    }
}

void BSP_CAN_Recover(void)
{
    FDCAN_HandleTypeDef *buses[CAN_BUS_COUNT] = {&hfdcan1, &hfdcan2, &hfdcan3};
    const uint64_t now = SYS_Timestamp_Get_Microsecond();
    for (uint8_t index = 0U; index < CAN_BUS_COUNT; ++index)
    {
        FDCAN_GlobalTypeDef *instance = buses[index]->Instance;
        const uint32_t primask = BSP_CAN_EnterCritical();
        if ((instance->PSR & FDCAN_PSR_BO) != 0U &&
            (instance->CCCR & FDCAN_CCCR_INIT) != 0U &&
            now - Can_LastRecovery[index] >= CAN_BUS_RECOVERY_INTERVAL_US)
        {
            /* 仅取消并等待硬件中的运动/使能帧缓冲（TXBRP 对应位清零）；
             * 保留已进入硬件 FIFO 的失能等非运动管理帧，待总线恢复后继续发出。 */
            const uint32_t hw_motion_pending = instance->TXBRP & Can_TxMotionBuffers[index];
            if (hw_motion_pending != 0U)
            {
                const uint32_t uncancelled = hw_motion_pending & ~instance->TXBCR;
                if (uncancelled != 0U)
                {
                    instance->TXBCR = uncancelled;
                }
            }
            else
            {
                BSP_CAN_DiscardSlotsInternal(buses[index], CAN_ID_STANDARD, CAN_ALL_IDS, false, NULL);
                Can_BusGeneration[index]++;
                /* 仅作废待重试的运动/使能帧；保留失能等非运动管理命令待恢复后发送。 */
                if (Can_TxPending[index] != 0U && Can_TxPendingMessage[index].motion_slot != NULL)
                {
                    Can_TxPending[index] = 0U;
                }
                Can_TxMotionBuffers[index] = 0U;
                Can_LastRecovery[index] = now;
                CLEAR_BIT(instance->CCCR, FDCAN_CCCR_INIT);
            }
        }
        else
        {
            BSP_CAN_ExpireHardwareRequests(index, instance, now);
        }
        BSP_CAN_ExitCritical(primask);
    }
}

void BSP_CAN_GetTxStats(Struct_CAN_Tx_Stats *stats)
{
    uint32_t primask;
    if (stats == NULL)
    {
        return;
    }
    primask = BSP_CAN_EnterCritical();
    *stats = Can_TxStats;
    BSP_CAN_ExitCritical(primask);
}

/**
 * @brief 每条总线最多发送一帧插入消息。
 * @details 每条总线各自保留一帧待重试消息；失败不阻塞其他总线。
 *          超时或跨总线恢复/清槽的帧直接作废。
 * @note 只能由同一个 CAN 发送任务调用，不支持并发或重入。
 */
void BSP_CAN_SendAsync(void)
{
    uint8_t bus;
    for (bus = 0U; bus < CAN_BUS_COUNT; ++bus)
    {
        if (Can_TxPending[bus] == 0U)
        {
            if (osMessageQueueGet(Can_TxQueue[bus],
                                  &Can_TxPendingMessage[bus],
                                  NULL,
                                  0) != osOK)
            {
                continue;
            }
            Can_TxPending[bus] = 1U;
        }

        const uint32_t primask = BSP_CAN_EnterCritical();
        const CAN_Queued_Tx_t *pending = &Can_TxPendingMessage[bus];
        const Struct_CAN_Tx_Slot *slot = pending->motion_slot;
        /* 仅对运动/使能帧（slot != NULL）应用超时、Bus-Off 和清槽作废；
         * 失能、停机等管理命令（slot == NULL）保留重试，不得静默丢弃。 */
        const bool stale =
            slot != NULL &&
            (pending->bus_generation != Can_BusGeneration[bus] ||
             pending->stop_generation != Can_StopGeneration ||
             pending->motion_generation != slot->motion_generation ||
             SYS_Timestamp_Get_Microsecond() - pending->timestamp_us > CAN_TX_SLOT_MAX_AGE_US);
        if (stale ||
            BSP_CAN_SendMsg(&pending->message, pending->timestamp_us, slot))
        {
            Can_TxPending[bus] = 0U;
        }
        BSP_CAN_ExitCritical(primask);
    }
}

/**
 * @brief 轮询周期槽，并发送每个槽尚未处理的最新版本。
 * @return true 所有待处理槽均已成功写入硬件 FIFO 或已作废；
 *         false 至少有一个待处理槽本轮发送失败。
 */
bool BSP_CAN_SendPer(void)
{
    Struct_CAN_Tx_Slot *slot;
    uint32_t primask;
    uint16_t start_index = Can_TxRoundRobin;
    uint16_t scan_count;
    uint16_t slot_index;
    bool result = true;

    for (scan_count = 0; scan_count < CAN_TX_SLOT_COUNT; scan_count++)
    {
        slot_index = (uint16_t)((start_index + scan_count) % CAN_TX_SLOT_COUNT);

        primask = BSP_CAN_EnterCritical();
        slot = &Can_TxSlots[slot_index];
        if (slot->is_used == 0U || slot->version == slot->sent_version)
        {
            BSP_CAN_ExitCritical(primask);
            continue;
        }

        const uint32_t version = slot->version;
        const bool expired =
            SYS_Timestamp_Get_Microsecond() - slot->timestamp_us > CAN_TX_SLOT_MAX_AGE_US;
        if (expired ||
            BSP_CAN_SendMsg(&slot->message, slot->timestamp_us, slot))
        {
            slot->sent_version = version;
            Can_TxRoundRobin = (uint16_t)((slot_index + 1) % CAN_TX_SLOT_COUNT);
        }
        else
        {
            result = false;
        }
        BSP_CAN_ExitCritical(primask);
    }

    return result;
}
