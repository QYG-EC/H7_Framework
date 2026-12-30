/**
 * @file bsp_w25q64jv.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief W25Q64JV 外部 Flash 器件层驱动
 * @version 0.1
 * @date 2025-10-15 0.1 新建文档
 * @date 2026-06-02 0.2 迁移至 H7_BSP: 改短名 include
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_w25q64jv.h"
#include "sys_critical.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Class_W25Q64JV BSP_W25Q64JV;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化 W25Q64JV，轮询 JEDEC ID 直到芯片就绪
 *
 * @param __Flash_Mode 工作模式（Normal / MemoryMapped）
 * @param __Timeout_Ms 非擦除操作的自动轮询超时 (ms)
 */
bool Class_W25Q64JV::Init(const Enum_W25Q64JV_Mode &__Flash_Mode, uint32_t __Timeout_Ms)
{
    Initialized = false;
    Auto_Polling_Pending = false;
    Busy_Flag = false;
    Write_Enable_Activated_Flag = false;
    OSPI_Manage_Object = &OSPI2_Manage_Object;
    Flash_Mode = __Flash_Mode;
    Default_Auto_Polling_Timeout = static_cast<uint64_t>(__Timeout_Ms) * 1000U;
    Current_Auto_Polling_Timeout = Default_Auto_Polling_Timeout;
    Recovery_State = RECOVERY_NONE;
    Last_Fault_Sequence = OSPI_Manage_Object->Fault_Sequence;

    OSPI_HandleTypeDef *hospi = OSPI_Manage_Object->OSPI_Handler;
    if (hospi == nullptr)
    {
        return false;
    }

    // JEDEC ID 只有 3 字节，用阻塞收包等待实际完成，启动阶段无需 DMA 回调。
    Command = COMMAND_DEFAULT_CONFIG;
    Command.DataMode = HAL_OSPI_DATA_1_LINE;
    Command.NbData = 3;
    bool id_valid = false;
    for (uint8_t attempt = 0; attempt < 5 && !id_valid; attempt++)
    {
        if (attempt > 0)
        {
            Namespace_SYS_Timestamp::Delay_Millisecond(1);
            if (!OSPI_Recover(hospi))
            {
                continue;
            }
        }

        uint8_t id[3];
        if (OSPI_Command(hospi, &Command) != HAL_OK ||
            HAL_OSPI_Receive(hospi, id, hospi->Timeout) != HAL_OK)
        {
            // 超时可能需要异步中止；下次探测前确认控制器已空闲。
            (void)OSPI_Recover(hospi);
            continue;
        }
        id_valid = id[0] == 0xef && id[1] == 0x40 && id[2] == 0x17;
    }
    if (!id_valid)
    {
        return false;
    }

    if (__Flash_Mode == W25Q64JV_Mode_MemoryMapped)
    {
        // 配置内存映射模式（Quad I/O 快速读）
        Command = COMMAND_DEFAULT_CONFIG;
        Command.Instruction = W25Q64JV_Command_FAST_READ_QUAD_IO;
        Command.AddressMode = HAL_OSPI_ADDRESS_4_LINES;
        Command.DataMode = HAL_OSPI_DATA_4_LINES;
        Command.DummyCycles = 6;
        Command.NbData = 1U; // HAL 要求 COMMON_CFG 的数据长度非零，映射读取由总线访问决定长度。
        if (OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command) != HAL_OK)
        {
            return false;
        }
        Namespace_SYS_Timestamp::Delay_Millisecond(100);

        OSPI_MemoryMappedTypeDef tmp_config = {0};
        if (HAL_OSPI_MemoryMapped(OSPI_Manage_Object->OSPI_Handler, &tmp_config) != HAL_OK)
        {
            return false;
        }
    }
    Initialized = true;
    return true;
}

bool Class_W25Q64JV::Claim_Sequence()
{
    const osThreadId_t caller = __get_IPSR() == 0 ? osThreadGetId() : nullptr;
    const uint32_t mask = SYS_Enter_Critical();
    const bool claimed = caller != nullptr && Sequence_Owner == nullptr && Initialized &&
                         Flash_Mode == W25Q64JV_Mode_Normal && !Is_Busy();
    if (claimed)
        Sequence_Owner = caller;
    SYS_Exit_Critical(mask);
    return claimed;
}

void Class_W25Q64JV::Release_Sequence()
{
    const uint32_t mask = SYS_Enter_Critical();
    Sequence_Owner = nullptr;
    SYS_Exit_Critical(mask);
}

bool Class_W25Q64JV::Start_Transfer()
{
    const osThreadId_t caller = __get_IPSR() == 0 ? osThreadGetId() : nullptr;
    const uint32_t mask = SYS_Enter_Critical();
    const bool accepted = Initialized && Flash_Mode == W25Q64JV_Mode_Normal && !Is_Busy() &&
                          (Sequence_Owner == nullptr || Sequence_Owner == caller);
    if (accepted)
    {
        Last_Fault_Sequence = OSPI_Manage_Object->Fault_Sequence;
        Busy_Timestamp = SYS_Timestamp.Get_Current_Timestamp();
        Busy_Flag = true;
    }
    SYS_Exit_Critical(mask);
    return accepted;
}

/**
 * @brief 在 RTOS 中启用 Quad 模式（设置 SR2 QE 位）
 *        走标准 DMA + 回调链，调用前确保 RTOS 已启动
 *
 */
void Class_W25Q64JV::Enable_Quad_Mode()
{
    if (!Claim_Sequence())
        return;
    Enable_Quad_Mode_Claimed();
    Release_Sequence();
}

void Class_W25Q64JV::Enable_Quad_Mode_Claimed()
{
    // 发送 66h / 99h 软件复位序列。
    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_ENABLE_RESET;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return;
    }
    Command.Instruction = W25Q64JV_Command_RESET_DEVICE;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return;
    }
    // W25Q64JV 软件复位 tRST 约 30 us。
    Namespace_SYS_Timestamp::Delay_Microsecond(50);

    if (!Set_Write_Enable() || !Wait_Ready() || !Write_Enable_Activated_Flag || !Start_Transfer())
    {
        return;
    }

    // 写 SR2 后走与页编程相同的 DMA 完成和 WIP 轮询路径。
    OSPI_Manage_Object->Tx_Buffer[0] = 0x02;
    Current_Instruction = W25Q64JV_Command_WRITE_STATUS_REGISTER_2;
    Current_Auto_Polling_Timeout = Default_Auto_Polling_Timeout;

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_WRITE_STATUS_REGISTER_2;
    Command.DataMode = HAL_OSPI_DATA_1_LINE;
    Command.NbData = 1;

    if (!Check_Transfer_Status(OSPI_Command_Transmit_Data(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return;
    }
    Wait_Ready();
}

/**
 * @brief OSPI 自动轮询完成回调（WIP bit 清零，操作已结束）
 *
 */
void Class_W25Q64JV::OSPI_StatusMatchCallback()
{
    if (!Initialized || !Busy_Flag || Recovery_State == RECOVERY_DRAINING)
    {
        return;
    }
    Recovery_State = RECOVERY_NONE;
    Auto_Polling_Pending = false;
    Write_Enable_Activated_Flag = false;

    if (Current_Instruction == W25Q64JV_Command_WRITE_ENABLE)
    {
        Write_Enable_Activated_Flag = true;
    }
    Busy_Flag = false;
}

/**
 * @brief OSPI 接收完成回调，登记 WIP 轮询请求
 *
 */
void Class_W25Q64JV::OSPI_RxCallback()
{
    if (Initialized && Busy_Flag && Recovery_State == RECOVERY_NONE)
        Auto_Polling_Pending = true;
}

/**
 * @brief OSPI 发送完成回调，登记 WIP 轮询请求
 *
 */
void Class_W25Q64JV::OSPI_TxCallback()
{
    if (Initialized && Busy_Flag && Recovery_State == RECOVERY_NONE)
        Auto_Polling_Pending = true;
}

/**
 * @brief 1ms 任务服务，续接自动轮询并检测超时
 *
 */
void Class_W25Q64JV::TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback()
{
    if (!Initialized)
        return;

    OSPI_HandleTypeDef *bus = OSPI_Manage_Object->OSPI_Handler;
    uint32_t primask = SYS_Enter_Critical();
    const uint32_t faults = OSPI_Manage_Object->Fault_Sequence;
    const bool failed = faults != Last_Fault_Sequence;
    Last_Fault_Sequence = faults;
    if (!Busy_Flag)
    {
        SYS_Exit_Critical(primask);
        return;
    }
    const uint64_t now = SYS_Timestamp.Get_Current_Timestamp();
    if (Recovery_State != RECOVERY_DRAINING &&
        (failed || now - Busy_Timestamp > Current_Auto_Polling_Timeout))
    {
        if (Recovery_State == RECOVERY_NONE)
            Auto_Polling_Error_Count = Auto_Polling_Error_Count + 1U;
        Recovery_State = RECOVERY_DRAINING;
        Write_Enable_Activated_Flag = false;
    }
    const bool draining = Recovery_State == RECOVERY_DRAINING;
    const bool pending = Auto_Polling_Pending;
    Auto_Polling_Pending = false;
    SYS_Exit_Critical(primask);

    if (!draining)
    {
        if (pending)
            Auto_Polling_With_Timeout();
        return;
    }

    if (!OSPI_Recover(bus))
        return;

    // 单纯读取未改变 Flash。写擦中止后，还须等芯片本身退出忙状态。
    if (Current_Instruction == W25Q64JV_Command_FAST_READ_QUAD_IO)
    {
        Recovery_State = RECOVERY_NONE;
        Busy_Flag = false;
        return;
    }
    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_READ_STATUS_REGISTER_1;
    Command.DataMode = HAL_OSPI_DATA_1_LINE;
    Command.NbData = 1;
    if (OSPI_Command(bus, &Command) != HAL_OK)
        return;
    OSPI_AutoPollingTypeDef cfg = AUTO_POLLING_DEFAULT_CONFIG;
    Current_Instruction = W25Q64JV_Command_READ_STATUS_REGISTER_1;
    Busy_Timestamp = now;
    Current_Auto_Polling_Timeout = Default_Auto_Polling_Timeout;
    Recovery_State = RECOVERY_WAIT_FLASH;
    if (OSPI_Auto_Polling(bus, &cfg) != HAL_OK)
        Recovery_State = RECOVERY_DRAINING;
}

/**
 * @brief 带超时保护的自动轮询（读 SR1，等待 WIP=0）
 *
 */
bool Class_W25Q64JV::Auto_Polling_With_Timeout()
{
    OSPI_Manage_Object->Auto_Polling_Timestamp = SYS_Timestamp.Get_Current_Timestamp();
    Busy_Timestamp = SYS_Timestamp.Get_Current_Timestamp();

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_READ_STATUS_REGISTER_1;
    Command.DataMode = HAL_OSPI_DATA_1_LINE;
    Command.NbData = 1;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command), true))
    {
        return false;
    }

    OSPI_AutoPollingTypeDef tmp_config = AUTO_POLLING_DEFAULT_CONFIG;
    return Check_Transfer_Status(OSPI_Auto_Polling(OSPI_Manage_Object->OSPI_Handler, &tmp_config), true);
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
