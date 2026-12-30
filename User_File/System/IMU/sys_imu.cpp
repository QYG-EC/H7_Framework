/**
 * @file sys_imu.cpp
 * @author zzm
 * @brief IMU系统级参数配置与状态发布
 * @version 1.0
 * @date 2026-08-12
 */

/* Includes ------------------------------------------------------------------*/

#include "sys_imu.h"

#include "board_config.h"
#include "bsp_bmi088.h"
#include "message_center.h"
#include "daemon.h"
#include <cmath>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

static Publisher<INS_State> INS_State_Publisher(MessageCenter::INS_State_Topic);
// INS 按约 1 kHz 输出；30 ms 用于链路诊断，云台控制仍单独要求 10 ms 新鲜度。
static Daemon ins_daemon{30U};
static bool ins_registered;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 设置BMI088使用的VQF姿态与零偏估计参数
 *
 * @details
 * 此处只选择整机参数并交给BMI088，不包含传感器操作或算法实现。
 * 参数在BSP_BMI088.Init()中用于初始化VQF，因此必须先配置、后初始化。
 */
bool System_IMU_Configure()
{
    ins_registered = DaemonManager::Register(ins_daemon);
    if (!ins_registered) { return false; }
    const auto &hardware = BoardConfig_Get();
    Struct_BMI088_VQF_Config config;

    // VQF 更新周期：陀螺仪按 2 kHz 逐帧积分；加速度计硬件 1600 Hz ODR，任务侧抽取至 250 Hz 修正重力方向。
    config.Gyro_D_T = 0.0005f;
    config.Accel_D_T = 0.004f;

    // 加速度修正时间常数越大，Pitch/Roll越平滑，但收敛到重力方向越慢。
    config.Parameter.Tau_Accel = hardware.imu_tau_accel_s;

    // 运动和静止零偏估计可分别启用：运动时缓慢跟踪，静止确认后提高可信度。
    config.Parameter.Motion_Bias_Estimation_Enable = hardware.imu_motion_bias;
    config.Parameter.Rest_Bias_Estimation_Enable = hardware.imu_rest_bias;

    // 初始零偏不确定度。数值越大，启动阶段允许零偏估计更快调整。
    config.Parameter.Bias_Sigma_Init_Deg_S = 0.5f;

    // 零偏遗忘时间越长，长期估计越稳定，但温漂变化后的重新收敛越慢。
    config.Parameter.Bias_Forgetting_Time = 100.0f;

    // 限制零偏估计和残差的最大幅度，避免真实转动被误当作零偏。
    config.Parameter.Bias_Clip_Deg_S = hardware.imu_bias_clip_deg_s;

    // 运动状态下的零偏观测噪声；越小越信任运动过程中的估计。
    config.Parameter.Bias_Sigma_Motion_Deg_S = 0.1f;

    // 降低运动时重力轴方向零偏的观测权重，越小越保守。
    config.Parameter.Bias_Vertical_Forgetting_Factor = 0.0001f;

    // 静止状态下的零偏观测噪声；小于运动值，使静止零偏更新更可信。
    config.Parameter.Bias_Sigma_Rest_Deg_S = 0.03f;

    // 陀螺仪和加速度计连续满足静止条件达到设定时间后，才进入静止零偏估计。
    config.Parameter.Rest_Min_Time = hardware.imu_rest_min_s;

    // 静止检测低通时间常数，抑制瞬时振动导致的状态反复切换。
    config.Parameter.Rest_Filter_Tau = hardware.imu_rest_filter_s;

    // 静止门限分别用于角速度残差 (deg/s) 和加速度残差 (m/s²)。
    config.Parameter.Rest_Threshold_Gyro_Deg_S = hardware.imu_rest_gyro_deg_s;
    config.Parameter.Rest_Threshold_Accel = hardware.imu_rest_accel_m_s2;

    BSP_BMI088.Set_VQF_Config(config);
    return true;
}

bool System_IMU_IsOnline()
{
    return ins_registered && ins_daemon.IsOnline();
}

/**
 * @brief 将 BMI088/VQF 最新输出转换为与传感器无关的 INS 状态。
 * @details
 * 此函数位于原有 FIFO、SPI DMA 和姿态解算链路之后，只负责整理并发布结果；
 * Application 因而只依赖 INS_State，不直接依赖 BMI088 设备对象。
 */
void System_IMU_Publish_State()
{
    if (!ins_registered || !BSP_BMI088.Is_Initialized())
    {
        return;
    }
    const Class_Matrix_f32<3, 1> euler = BSP_BMI088.Get_Euler_Angle();
    const Class_Matrix_f32<3, 1> gyro_body = BSP_BMI088.Get_Gyro_Body();
    const INS_State ins_state = {
        .yaw_rad = euler.Data[0],
        .pitch_rad = euler.Data[1],
        .roll_rad = euler.Data[2],
        .gyro_x_rad_s = gyro_body.Data[0],
        .gyro_y_rad_s = gyro_body.Data[1],
        .gyro_z_rad_s = gyro_body.Data[2],
    };
    if (!std::isfinite(ins_state.yaw_rad) || !std::isfinite(ins_state.pitch_rad) ||
        !std::isfinite(ins_state.roll_rad) || !std::isfinite(ins_state.gyro_x_rad_s) ||
        !std::isfinite(ins_state.gyro_y_rad_s) || !std::isfinite(ins_state.gyro_z_rad_s))
    {
        return;
    }
    /* 高频姿态使用静态 Topic，避免动态队列进入 1 kHz 闭环路径。 */
    ins_daemon.Feed();
    INS_State_Publisher.Publish(ins_state);
}
