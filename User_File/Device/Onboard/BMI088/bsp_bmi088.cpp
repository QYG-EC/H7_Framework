/**
 * @file bsp_bmi088.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief BMI088组件之加速度计, 内含加热电阻
 * @version 0.1
 * @date 2025-08-26 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_bmi088.h"
#include "sys_critical.h"


extern "C" { extern osThreadId_t BMI088TaskHandle; }

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Class_BMI088 BSP_BMI088;

/* Private function declarations ---------------------------------------------*/

static float Matrix_Determinant_3x3(const Class_Matrix_f32<3, 3> &matrix)
{
    return matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]) -
           matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]) +
           matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
}

static bool BMI088_Status_Update_Matches(const Struct_BMI088_Status &Status, const Struct_BMI088_Status &Shadow_Status)
{
    return Status.Update_Flag &&
           Shadow_Status.Update_Flag &&
           (Status.Update_Timestamp == Shadow_Status.Update_Timestamp) &&
           (Status.Update_Ready_Timestamp == Shadow_Status.Update_Ready_Timestamp);
}

static uint64_t BMI088_Status_Get_Update_Ready_Timestamp(const Struct_BMI088_Status &Status)
{
    if (Status.Update_Ready_Timestamp != 0)
    {
        return Status.Update_Ready_Timestamp;
    }
    return Status.Ready_Timestamp;
}

static void BMI088_Status_Clear_Update_If_Matches(Struct_BMI088_Status &Status, const Struct_BMI088_Status &Shadow_Status)
{
    const uint32_t primask = SYS_Enter_Critical();
    if (BMI088_Status_Update_Matches(Status, Shadow_Status))
    {
        Status.Update_Flag = false;
    }
    SYS_Exit_Critical(primask);
}

static bool BMI088_Status_Begin_Transfer(Struct_BMI088_Status &Status,
                                         uint64_t &Transfer_Ready_Timestamp)
{
    const uint32_t primask = SYS_Enter_Critical();
    if (!Status.Ready_Flag || Status.Transfering_Flag)
    {
        SYS_Exit_Critical(primask);
        return false;
    }

    Transfer_Ready_Timestamp = Status.Ready_Timestamp;
    Status.Transfer_Ready_Timestamp = Transfer_Ready_Timestamp;
    Status.Transfer_Start_Timestamp_Low32 = 0U;
    Status.Transfer_Timeout_Armed = false;
    Status.Transfering_Flag = true;
    Status.Ready_Flag = false;
    SYS_Exit_Critical(primask);
    return true;
}

static void BMI088_Status_Arm_Transfer_Timeout(
    Struct_BMI088_Status &Status, const uint64_t &Transfer_Ready_Timestamp,
    const uint64_t &Transfer_Start_Timestamp)
{
    const uint32_t primask = SYS_Enter_Critical();
    if (Status.Transfering_Flag &&
        Status.Transfer_Ready_Timestamp == Transfer_Ready_Timestamp)
    {
        Status.Transfer_Start_Timestamp_Low32 =
            static_cast<uint32_t>(Transfer_Start_Timestamp);
        Status.Transfer_Timeout_Armed = true;
    }
    SYS_Exit_Critical(primask);
}

static void BMI088_Status_Mark_Ready_If_Clear(
    Struct_BMI088_Status &Status, const uint64_t &Ready_Timestamp);

static void BMI088_Status_Mark_Ready(Struct_BMI088_Status &Status,
                                     const uint64_t &Ready_Timestamp)
{
    const uint32_t primask = SYS_Enter_Critical();
    Status.Ready_Timestamp = Ready_Timestamp;
    Status.Ready_Flag = true;
    SYS_Exit_Critical(primask);
}

static void BMI088_Status_Restore_Ready_After_Start_Failure(
    Struct_BMI088_Status &Status, const uint64_t &Transfer_Ready_Timestamp)
{
    const uint32_t primask = SYS_Enter_Critical();
    Status.Transfering_Flag = false;
    Status.Transfer_Start_Timestamp_Low32 = 0U;
    Status.Transfer_Timeout_Armed = false;
    Status.Transfer_Ready_Timestamp = 0U;
    if (!Status.Ready_Flag)
    {
        Status.Ready_Timestamp = Transfer_Ready_Timestamp;
        Status.Ready_Flag = true;
    }
    SYS_Exit_Critical(primask);
}

static bool BMI088_Status_Restore_Ready_On_Timeout(Struct_BMI088_Status &Status,
                                                   const uint32_t &Now_Timestamp_Low32,
                                                   const uint32_t &Timeout,
                                                   SPI_HandleTypeDef *SPI_Handler)
{
    const uint32_t primask = SYS_Enter_Critical();
    const uint32_t elapsed_us = static_cast<uint32_t>(
        Now_Timestamp_Low32 - Status.Transfer_Start_Timestamp_Low32);
    const bool timed_out = Status.Transfering_Flag && Status.Transfer_Timeout_Armed &&
                           elapsed_us >= Timeout;
    if (timed_out)
    {
        SPI_Capture_Timeout_Snapshot(SPI_Handler, elapsed_us);
        const uint64_t transfer_ready_timestamp = Status.Transfer_Ready_Timestamp;
        Status.Transfering_Flag = false;
        Status.Transfer_Start_Timestamp_Low32 = 0U;
        Status.Transfer_Timeout_Armed = false;
        Status.Transfer_Ready_Timestamp = 0U;
        if (!Status.Ready_Flag)
        {
            Status.Ready_Timestamp = transfer_ready_timestamp;
            Status.Ready_Flag = true;
        }
    }
    SYS_Exit_Critical(primask);
    return timed_out;
}

static void BMI088_Status_Restore_Ready_On_Recovery(Struct_BMI088_Status &Status)
{
    const uint32_t primask = SYS_Enter_Critical();
    if (Status.Transfering_Flag && !Status.Ready_Flag)
    {
        Status.Ready_Timestamp = Status.Transfer_Ready_Timestamp;
        Status.Ready_Flag = true;
    }
    Status.Transfering_Flag = false;
    Status.Transfer_Start_Timestamp_Low32 = 0U;
    Status.Transfer_Timeout_Armed = false;
    Status.Transfer_Ready_Timestamp = 0U;
    SYS_Exit_Critical(primask);
}

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 设置BMI088内部VQF的初始化参数
 *
 * @param __Config VQF配置
 * @note 只接受初始化前的配置，避免运行中修改采样周期或滤波参数破坏内部状态。
 */
void Class_BMI088::Set_VQF_Config(const Struct_BMI088_VQF_Config &__Config)
{
    if (Init_Finished_Flag)
    {
        return;
    }
    VQF_Config = __Config;
}

bool Class_BMI088::Set_Calibration(const Struct_BMI088_Calibration &calibration)
{
    if (Init_Finished_Flag)
    {
        return false;
    }

    const Class_Matrix_f32<3, 3> accel_affine(calibration.Accel_Affine);
    const Class_Matrix_f32<3, 1> accel_bias_g(calibration.Accel_Bias_G);
    const Class_Matrix_f32<3, 1> gyro_offset(calibration.Gyro_Zero_Offset);
    if (!accel_affine.Is_Finite() || !accel_bias_g.Is_Finite() || !gyro_offset.Is_Finite())
    {
        return false;
    }

    const float det = Matrix_Determinant_3x3(accel_affine);
    if (!isfinite(det) || det <= 1.0e-6f)
    {
        return false;
    }

    Calibration = calibration;
    Update_Sensor_Transform_Cache();
    return true;
}

bool Class_BMI088::Set_Mount_Rotation(const Class_Matrix_f32<3, 3> &rotation_matrix)
{
    if (Init_Finished_Flag || !rotation_matrix.Is_Finite())
    {
        return false;
    }

    const float det = Matrix_Determinant_3x3(rotation_matrix);
    if (!isfinite(det) || fabsf(det - 1.0f) > 1.0e-3f)
    {
        return false;
    }

    const Class_Matrix_f32<3, 3> ortho =
        rotation_matrix.Get_Transpose() * rotation_matrix;
    for (uint32_t row = 0; row < 3; row++)
    {
        for (uint32_t col = 0; col < 3; col++)
        {
            const float expected = row == col ? 1.0f : 0.0f;
            if (fabsf(ortho[row][col] - expected) > 1.0e-3f)
            {
                return false;
            }
        }
    }

    Matrix_Mount_Rotation = rotation_matrix;
    Update_Sensor_Transform_Cache();
    return true;
}

void Class_BMI088::Update_Sensor_Transform_Cache()
{
    const Class_Matrix_f32<3, 3> accel_affine(Calibration.Accel_Affine);
    const Class_Matrix_f32<3, 1> accel_bias_g(Calibration.Accel_Bias_G);
    Matrix_Accel_Transform = Matrix_Mount_Rotation * accel_affine;
    Vector_Accel_Bias_Body_G = Matrix_Mount_Rotation * accel_bias_g;
    Vector_Gyro_Zero_Offset = Class_Matrix_f32<3, 1>(Calibration.Gyro_Zero_Offset);
}

/**
 * @brief 初始化BMI088
 *
 */
bool Class_BMI088::Init()
{
    SPI_Manage_Object = BSP_SPI_GetManageObject(BSP_IMU_SPI);
    if (!SPI_Manage_Object) return false;
    Init_Finished_Flag = false;

    const bool accel_initialized = BMI088_Accel.Init(true);
    const bool gyro_initialized = BMI088_Gyro.Init();
    if (!accel_initialized || !gyro_initialized)
    {
        return false;
    }
    Filter_VQF.Init(VQF_Config.Parameter,
                    VQF_Config.Gyro_D_T,
                    VQF_Config.Accel_D_T);

    Init_Finished_Flag = true;
    return true;
}

void Class_BMI088::SPI_RxCpltCallback()
{
    if (SPI_Manage_Object->Activate_GPIOx == BMI088_ACCEL__SPI_CS_GPIO_Port && SPI_Manage_Object->Activate_GPIO_Pin == BMI088_ACCEL__SPI_CS_Pin)
    {
        if (Init_Finished_Flag)
        {
            Struct_BMI088_Status *completed_status = nullptr;
            if (SPI_Manage_Object->Rx_Buffer_Length == 6U)
            {
                completed_status = &Accel_Status;
            }
            else if (SPI_Manage_Object->Rx_Buffer_Length == 2U)
            {
                completed_status = &Temperature_Status;
            }
            if (completed_status == nullptr || !completed_status->Transfering_Flag ||
                completed_status->Transfer_Ready_Timestamp == 0U)
            {
                SPI_Manage_Object->Callback_Anomaly_Count = SPI_Manage_Object->Callback_Anomaly_Count + 1U;
                return;
            }
        }

        BMI088_Accel.SPI_RxCpltCallback();

        if (Init_Finished_Flag)
        {
            if (SPI_Manage_Object->Rx_Buffer_Length == 6)
            {
                Accel_Status.Transfering_Flag = false;
                Accel_Status.Update_Flag = true;
                Accel_Status.Update_Timestamp = SYS_Timestamp.Get_Now_Microsecond();
                Accel_Status.Update_Ready_Timestamp = Accel_Status.Transfer_Ready_Timestamp;
                Accel_Status.Transfer_Ready_Timestamp = 0U;
                Accel_Status.Transfer_Start_Timestamp_Low32 = 0U;
                Accel_Status.Transfer_Timeout_Armed = false;
            }
            else if (SPI_Manage_Object->Rx_Buffer_Length == 2)
            {
                Temperature_Status.Transfering_Flag = false;
                Temperature_Status.Transfer_Ready_Timestamp = 0U;
                Temperature_Status.Transfer_Start_Timestamp_Low32 = 0U;
                Temperature_Status.Transfer_Timeout_Armed = false;
            }
        }
    }
    else if (SPI_Manage_Object->Activate_GPIOx == BMI088_GYRO__SPI_CS_GPIO_Port && SPI_Manage_Object->Activate_GPIO_Pin == BMI088_GYRO__SPI_CS_Pin)
    {
        if (Init_Finished_Flag &&
            (!Gyro_Status.Transfering_Flag ||
             Gyro_Status.Transfer_Ready_Timestamp == 0U))
        {
            SPI_Manage_Object->Callback_Anomaly_Count = SPI_Manage_Object->Callback_Anomaly_Count + 1U;
            return;
        }

        const uint64_t gyro_ready_timestamp =
            Gyro_Status.Transfer_Ready_Timestamp;
        const uint8_t gyro_result =
            BMI088_Gyro.SPI_RxCallback(gyro_ready_timestamp);

        if (Init_Finished_Flag)
        {
            Gyro_Status.Transfering_Flag = false;
            Gyro_Status.Transfer_Ready_Timestamp = 0U;
            Gyro_Status.Transfer_Start_Timestamp_Low32 = 0U;
            Gyro_Status.Transfer_Timeout_Armed = false;

            if ((gyro_result &
                 BMI088_GYRO_SPI_RESULT_FOLLOWUP_REQUIRED) != 0U)
            {
                BMI088_Status_Mark_Ready_If_Clear(
                    Gyro_Status, SYS_Timestamp.Get_Now_Microsecond());
                osThreadFlagsSet(BMI088TaskHandle, 0x0002);
            }
            if ((gyro_result &
                 BMI088_GYRO_SPI_RESULT_SAMPLES_QUEUED) != 0U)
            {
                osThreadFlagsSet(BMI088TaskHandle, 0x0001);
            }
        }
    }

    // 不再从 SPI 回调中发起新传输（DMA-in-DMA 竞态），由 EXTI/慢周期统一发起
}

/**
 * @brief EXTI中断回调函数
 *
 * @param GPIO_Pin 中断引脚
 */
void Class_BMI088::EXTI_Flag_Callback(uint16_t GPIO_Pin)
{
    if (!Init_Finished_Flag) return;

    uint64_t now_timestamp = SYS_Timestamp.Get_Now_Microsecond();

    // 记录当前传感器数据就绪
    if (GPIO_Pin == BMI088_ACCEL__INTERRUPT_Pin)
    {
        BMI088_Status_Mark_Ready(Accel_Status, now_timestamp);
    }
    else if (GPIO_Pin == BMI088_GYRO__INTERRUPT_Pin)
    {
        BMI088_Gyro.Notify_FIFO_Interrupt(now_timestamp);
        BMI088_Status_Mark_Ready(Gyro_Status, now_timestamp);
    }

    BMI088_Service_Transfer();
}

/**
 * @brief 由 TIM1msTask 每 128 ms 请求温度采样并更新加热 PID，不执行姿态解算。
 *
 */
void Class_BMI088::TIM_128ms_Calculate_PeriodElapsedCallback()
{
    if (!Init_Finished_Flag) return;
    uint64_t now_timestamp = SYS_Timestamp.Get_Now_Microsecond();

    BMI088_Status_Mark_Ready(Temperature_Status, now_timestamp);
    BMI088_Service_Transfer(true);
    BMI088_Accel.TIM_128ms_Heater_PID_PeriodElapsedCallback();
}

void Class_BMI088::TIM_1ms_Service_PeriodElapsedCallback()
{
    if (!Init_Finished_Flag) return;
    const uint64_t now_timestamp = SYS_Timestamp.Get_Now_Microsecond();
    if ((now_timestamp - BMI088_Gyro.Get_FIFO_Last_Interrupt_Timestamp_Us()) >= 2000U &&
        (now_timestamp - Gyro_FIFO_Last_Fallback_Poll_Timestamp) >= 1000U)
    {
        Gyro_FIFO_Last_Fallback_Poll_Timestamp = now_timestamp;
        BMI088_Status_Mark_Ready_If_Clear(Gyro_Status, now_timestamp);
    }
    BMI088_Service_Transfer(true);
}

void Class_BMI088::BMI088_Recover_SPI(uint8_t __Reason)
{
    SPI_Recovery_Counter++;
    // 重试沿用首次触发原因，避免同一帧超时被重复计数。
    if (__Reason != BMI088_SPI_RECOVERY_NONE)
    {
        SPI_Recovery_Last_Reason = __Reason;
    }
    if ((__Reason & (BMI088_SPI_RECOVERY_ACCEL_TIMEOUT |
                     BMI088_SPI_RECOVERY_GYRO_TIMEOUT |
                     BMI088_SPI_RECOVERY_TEMPERATURE_TIMEOUT)) != 0U)
    {
        SPI_Transfer_Timeout_Counter++;
    }
    if ((__Reason & BMI088_SPI_RECOVERY_ACCEL_TIMEOUT) != 0U)
    {
        SPI_Accel_Timeout_Counter++;
    }
    if ((__Reason & BMI088_SPI_RECOVERY_GYRO_TIMEOUT) != 0U)
    {
        SPI_Gyro_Timeout_Counter++;
    }
    if ((__Reason & BMI088_SPI_RECOVERY_TEMPERATURE_TIMEOUT) != 0U)
    {
        SPI_Temperature_Timeout_Counter++;
    }
    SPI_Recovery_Pending_Reason = BMI088_SPI_RECOVERY_NONE;

    BMI088_Status_Restore_Ready_On_Recovery(Accel_Status);
    BMI088_Status_Restore_Ready_On_Recovery(Gyro_Status);
    BMI088_Status_Restore_Ready_On_Recovery(Temperature_Status);

    if (SPI_Manage_Object == nullptr || SPI_Manage_Object->SPI_Handler == nullptr)
    {
        return;
    }

    const bool recovered = SPI_Recover(SPI_Manage_Object->SPI_Handler);
    const uint32_t primask = SYS_Enter_Critical();
    BMI088_Gyro.Reset_Transfer_State();
    SYS_Exit_Critical(primask);
    if (recovered)
    {
        SPI_Recovery_Pending_Retry = false;
    }
    else
    {
        SPI_Recovery_Last_Attempt_Low32 =
            static_cast<uint32_t>(SYS_Timestamp.Get_Now_Microsecond());
        SPI_Recovery_Pending_Retry = true;
    }
}

void Class_BMI088::BMI088_Service_Transfer(const bool &Allow_Recovery)
{
    const uint32_t primask = SYS_Enter_Critical();
    if (Transfer_Service_Active)
    {
        SYS_Exit_Critical(primask);
        return;
    }
    Transfer_Service_Active = true;
    SYS_Exit_Critical(primask);

    BMI088_Service_Transfer_Locked(Allow_Recovery);

    const uint32_t unlock_primask = SYS_Enter_Critical();
    Transfer_Service_Active = false;
    SYS_Exit_Critical(unlock_primask);
}

void Class_BMI088::BMI088_Service_Transfer_Locked(const bool &Allow_Recovery)
{
    if (!Init_Finished_Flag)
    {
        return;
    }

    if (Allow_Recovery)
    {
        const uint32_t now_timestamp_low32 =
            static_cast<uint32_t>(SYS_Timestamp.Get_Now_Microsecond());
        if (SPI_Recovery_Pending_Retry)
        {
            if (now_timestamp_low32 - SPI_Recovery_Last_Attempt_Low32 >= RECOVERY_RETRY_INTERVAL_US)
            {
                BMI088_Recover_SPI(BMI088_SPI_RECOVERY_NONE);
            }
            return;
        }
        uint8_t recovery_reason = SPI_Recovery_Pending_Reason;
        SPI_HandleTypeDef *spi_handler = SPI_Manage_Object != nullptr
                                             ? SPI_Manage_Object->SPI_Handler
                                             : nullptr;
        if (BMI088_Status_Restore_Ready_On_Timeout(Accel_Status, now_timestamp_low32,
                                                   TRANSFERING_TIMEOUT,
                                                   spi_handler))
        {
            recovery_reason |= BMI088_SPI_RECOVERY_ACCEL_TIMEOUT;
        }
        if (BMI088_Status_Restore_Ready_On_Timeout(Gyro_Status, now_timestamp_low32,
                                                   TRANSFERING_TIMEOUT,
                                                   spi_handler))
        {
            recovery_reason |= BMI088_SPI_RECOVERY_GYRO_TIMEOUT;
        }
        if (BMI088_Status_Restore_Ready_On_Timeout(Temperature_Status, now_timestamp_low32,
                                                   TRANSFERING_TIMEOUT,
                                                   spi_handler))
        {
            recovery_reason |= BMI088_SPI_RECOVERY_TEMPERATURE_TIMEOUT;
        }

        const bool spi_error = (SPI_Manage_Object != nullptr) &&
                               SPI_Has_Error(SPI_Manage_Object->SPI_Handler);
        if (spi_error)
        {
            recovery_reason |= BMI088_SPI_RECOVERY_HAL_ERROR;
        }
        if (recovery_reason != BMI088_SPI_RECOVERY_NONE)
        {
            BMI088_Recover_SPI(recovery_reason);
            return;
        }
    }
    else if (SPI_Recovery_Pending_Retry || SPI_Recovery_Pending_Reason != BMI088_SPI_RECOVERY_NONE)
    {
        return;
    }

    if (Accel_Status.Transfering_Flag || Gyro_Status.Transfering_Flag || Temperature_Status.Transfering_Flag)
    {
        return;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        uint8_t index = (Transfer_Priority_Index + i) % 3;

        if (index == 0 && Accel_Status.Ready_Flag)
        {
            uint64_t transfer_ready_timestamp = 0U;
            if (!BMI088_Status_Begin_Transfer(Accel_Status, transfer_ready_timestamp))
            {
                continue;
            }
            uint8_t status = BMI088_Accel.SPI_Request_Accel();
            if (status == HAL_OK)
            {
                BMI088_Status_Arm_Transfer_Timeout(
                    Accel_Status, transfer_ready_timestamp,
                    SYS_Timestamp.Get_Now_Microsecond());
                Transfer_Priority_Index = 1;
            }
            else
            {
                BMI088_Status_Restore_Ready_After_Start_Failure(
                    Accel_Status, transfer_ready_timestamp);
                SPI_Recovery_Pending_Reason |= BMI088_SPI_RECOVERY_ACCEL_START_FAILURE;
                if (Allow_Recovery)
                {
                    BMI088_Recover_SPI(SPI_Recovery_Pending_Reason);
                }
            }
            return;
        }
        else if (index == 1 && Gyro_Status.Ready_Flag)
        {
            uint64_t transfer_ready_timestamp = 0U;
            if (!BMI088_Status_Begin_Transfer(Gyro_Status, transfer_ready_timestamp))
            {
                continue;
            }
            uint8_t status = BMI088_Gyro.SPI_Request_Gyro();
            if (status == HAL_OK)
            {
                BMI088_Status_Arm_Transfer_Timeout(
                    Gyro_Status, transfer_ready_timestamp,
                    SYS_Timestamp.Get_Now_Microsecond());
                Transfer_Priority_Index = 2;
            }
            else
            {
                BMI088_Status_Restore_Ready_After_Start_Failure(
                    Gyro_Status, transfer_ready_timestamp);
                SPI_Recovery_Pending_Reason |= BMI088_SPI_RECOVERY_GYRO_START_FAILURE;
                if (Allow_Recovery)
                {
                    BMI088_Recover_SPI(SPI_Recovery_Pending_Reason);
                }
            }
            return;
        }
        else if (index == 2 && Temperature_Status.Ready_Flag)
        {
            uint64_t transfer_ready_timestamp = 0U;
            if (!BMI088_Status_Begin_Transfer(Temperature_Status, transfer_ready_timestamp))
            {
                continue;
            }
            uint8_t status = BMI088_Accel.SPI_Request_Temperature();
            if (status == HAL_OK)
            {
                BMI088_Status_Arm_Transfer_Timeout(
                    Temperature_Status, transfer_ready_timestamp,
                    SYS_Timestamp.Get_Now_Microsecond());
                Transfer_Priority_Index = 0;
            }
            else
            {
                BMI088_Status_Restore_Ready_After_Start_Failure(
                    Temperature_Status, transfer_ready_timestamp);
                SPI_Recovery_Pending_Reason |= BMI088_SPI_RECOVERY_TEMPERATURE_START_FAILURE;
                if (Allow_Recovery)
                {
                    BMI088_Recover_SPI(SPI_Recovery_Pending_Reason);
                }
            }
            return;
        }
    }
}

/**
 * @brief 使用VQF处理一帧BMI088数据
 */
void Class_BMI088::Calculate()
{
    if (!Init_Finished_Flag) return;
    const uint64_t calculate_start_timestamp = SYS_Timestamp.Get_Now_Microsecond();
    Struct_BMI088_Gyro_Sample gyro_sample = {};
    if (!BMI088_Gyro.Pop_Sample(gyro_sample))
    {
        return;
    }

    if (!Accel_Observation_Pending)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_BMI088_Status accel_status_snapshot = Accel_Status;
        const Class_Matrix_f32<3, 1> accel_snapshot = BMI088_Accel.Get_Raw_Accel();
        const bool accel_valid_snapshot = BMI088_Accel.Get_Valid_Flag();
        SYS_Exit_Critical(primask);

        if (accel_status_snapshot.Update_Flag)
        {
            const uint64_t accel_timestamp =
                BMI088_Status_Get_Update_Ready_Timestamp(accel_status_snapshot);
            const uint64_t accel_interval =
                static_cast<uint64_t>(VQF_Config.Accel_D_T * 1000000.0f);
            if (Pending_Accel_Timestamp == 0U ||
                accel_timestamp / accel_interval !=
                    Pending_Accel_Timestamp / accel_interval)
            {
                Vector_Pending_Accel = accel_snapshot;
                Pending_Accel_Timestamp = accel_timestamp;
                Pending_Accel_Valid = accel_valid_snapshot;
                Accel_Observation_Pending = true;
            }
            BMI088_Status_Clear_Update_If_Matches(Accel_Status, accel_status_snapshot);
        }
    }

    const Class_Matrix_f32<3, 1> raw_accel =
        Accel_Observation_Pending ? Vector_Pending_Accel
                                  : BMI088_Accel.Get_Raw_Accel();
    Vector_Original_Accel =
        Matrix_Accel_Transform * raw_accel +
        Vector_Accel_Bias_Body_G * GRAVITY_ACCELERATION;
    Vector_Original_Gyro[0][0] = gyro_sample.Gyro_Rad_S[0];
    Vector_Original_Gyro[1][0] = gyro_sample.Gyro_Rad_S[1];
    Vector_Original_Gyro[2][0] = gyro_sample.Gyro_Rad_S[2];

    const bool gyro_valid = gyro_sample.Valid != 0U;
    Vector_Fixed_Corrected_Gyro =
        gyro_valid
            ? Matrix_Mount_Rotation * (Vector_Original_Gyro + Vector_Gyro_Zero_Offset)
            : Matrix_Mount_Rotation * Vector_Original_Gyro;
    Accel_Norm = Vector_Original_Accel.Get_Modulus();

    if (VQF_Pre_Timestamp == 0U)
    {
        D_T = VQF_Config.Gyro_D_T;
        VQF_Pre_Timestamp = gyro_sample.Timestamp_Us;
    }
    else if (gyro_sample.Timestamp_Us <= VQF_Pre_Timestamp)
    {
        Timestamp_Anomaly_Counter++;
        return;
    }
    else
    {
        D_T = static_cast<float>(gyro_sample.Timestamp_Us - VQF_Pre_Timestamp) /
              1000000.0f;
        VQF_Pre_Timestamp = gyro_sample.Timestamp_Us;
        if (D_T > D_T_TIMEOUT_THRESHOLD)
        {
            Sensor_Ready_Gap_Counter++;
            Filter_VQF.Reset();
            VQF_Reset_Counter++;
            D_T = VQF_Config.Gyro_D_T;
        }
    }

    if (gyro_valid)
    {
        Filter_VQF.Update_Gyro(Vector_Fixed_Corrected_Gyro);
    }

    if (Accel_Observation_Pending &&
        Pending_Accel_Timestamp <= gyro_sample.Timestamp_Us)
    {
        if (Pending_Accel_Valid &&
            !Basic_Math_Is_Invalid_Float(Accel_Norm) &&
            Accel_Norm > 1.0e-6f)
        {
            Filter_VQF.Update_Accel(Vector_Original_Accel);
            Set_Accel_Update_Result(true, BMI088_ACCEL_REJECT_NONE);
        }
        else
        {
            Set_Accel_Update_Result(false, BMI088_ACCEL_REJECT_INVALID);
        }
        Accel_Observation_Pending = false;
    }

    const Class_Quaternion_f32 quaternion = Filter_VQF.Get_Quaternion_6D();
    const Class_Matrix_f32<3, 1> euler_angle = quaternion.Get_Euler_Angle();
    const Class_Matrix_f32<3, 3> rotation_matrix = quaternion.Get_Rotation_Matrix();
    const Class_Matrix_f32<4, 1> axis_angle = quaternion.Get_Axis_Angle();

    const Class_Matrix_f32<3, 1> vector_gravity_body =
        rotation_matrix.Get_Transpose() *
        (-Namespace_ALG_Matrix::Axis_Z_3d() * GRAVITY_ACCELERATION);
    const Class_Matrix_f32<3, 1> accel_body = Vector_Original_Accel + vector_gravity_body;
    const Class_Matrix_f32<3, 1> accel_world = rotation_matrix * accel_body;
    const Class_Matrix_f32<3, 1> gyro_body = Filter_VQF.Get_Last_Corrected_Gyro();
    const Class_Matrix_f32<3, 1> gyro_world = rotation_matrix * gyro_body;
    const uint64_t calc_time_us = SYS_Timestamp.Get_Now_Microsecond() -
                                  calculate_start_timestamp;

    const uint32_t primask = SYS_Enter_Critical();
    Quarternion = quaternion;
    Vector_Euler_Angle = euler_angle;
    Matrix_Rotation = rotation_matrix;
    Vector_Axis_Angle = axis_angle;
    Vector_Accel_Body = accel_body;
    Vector_Accel = accel_world;
    Vector_Gyro_Body = gyro_body;
    Vector_Gyro = gyro_world;
    Calculating_Time = calc_time_us;
    SYS_Exit_Critical(primask);
}

/**
 * @brief 定时器周期中断回调函数
 *
 */
static void BMI088_Status_Mark_Ready_If_Clear(
    Struct_BMI088_Status &Status, const uint64_t &Ready_Timestamp)
{
    const uint32_t primask = SYS_Enter_Critical();
    if (!Status.Ready_Flag)
    {
        Status.Ready_Timestamp = Ready_Timestamp;
        Status.Ready_Flag = true;
    }
    SYS_Exit_Critical(primask);
}

void Class_BMI088::Set_Accel_Update_Result(const bool &__Accepted, const uint8_t &__Reject_Reason)
{
    Accel_Update_Result = (__Accepted ? 1U : 0U) | (static_cast<uint32_t>(__Reject_Reason) << 8U);
    Accel_Update_Attempt_Counter++;
    if (!__Accepted)
    {
        Accel_Update_Rejected_Counter++;
    }
}
#ifdef __cplusplus
extern "C" {
#endif

void BMI088_TIM_128ms_Calculate_PeriodElapsedCallback()
{
    BSP_BMI088.TIM_128ms_Calculate_PeriodElapsedCallback();
}

void BMI088_TIM_1ms_Service_PeriodElapsedCallback()
{
    BSP_BMI088.TIM_1ms_Service_PeriodElapsedCallback();
}

#ifdef __cplusplus
}
#endif
/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
