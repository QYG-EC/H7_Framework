#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

#include "../physical_units.h"

#include <cstdint>

// 底盘机构与控制参数；总线归属由 BoardConfig 提供。
struct ChassisPidConfig
{
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float output_limit;
    float d_filter_cutoff_hz = 0.0f; // D 支路一阶 IIR 低通截止频率，Hz；0 关闭。
};

// 轮序：0 左前 (+L,+W)、1 右前 (+L,-W)、2 左后 (-L,+W)、3 右后 (-L,-W)。
// 几何量、方向、舵向绝对零位与 PID 均须实车标定。
struct ChassisConfig
{
    bool calibration_confirmed = false; // 确认接线、零位、方向及控制量范围后再改为 true 允许输出。
    float half_length_m = 0.369f / 2.0f; // 几何中心到轮模块的纵向距离，m，须大于零。
    float half_width_m = 0.369f / 2.0f; // 几何中心到轮模块的横向距离，m，须大于零。
    float wheel_radius_m = 0.058f; // 有效滚动半径，m，用于线速度与轮轴 rad/s 换算。
    float wheel_gear_ratio = 19.0f; // 行走 M3508 减速比。
    float steer_gear_ratio = 1.0f; // 舵向 GM6020 1:1 直驱；单圈绝对零位不支持多圈减速机构。
    uint8_t wheel_motor_id[4] = {1U, 2U, 3U, 4U}; // M3508 电机编号 1~4，对应 0x200 四个槽位。
    uint8_t steer_motor_id[4] = {1U, 2U, 3U, 4U}; // GM6020 电机编号 1~4，对应电流模式 0x1FE 四个槽位。
    bool wheel_reverse[4] = {}; // 先按正转前进核对各行走轮逻辑方向。
    bool steer_reverse[4] = {}; // 先按逆时针为正核对各舵向电机逻辑方向。
    // 在确认 reverse 后，记录各轮朝向车体 +X 时的舵向输出轴单圈角度，用 DegToRad(...) 填入。
    float steer_offset_rad[4] = {
        DegToRad(0.0f), DegToRad(0.0f),
        DegToRad(0.0f), DegToRad(0.0f)};
    float max_translation_m_s = 3.5f; // 平移目标合速度上限，m/s。
    float translation_accel_m_s2 = 5.0f; // 平移各分量加速斜率，m/s²。
    float translation_decel_m_s2 = 10.0f; // 平移各分量减速斜率，m/s²；换向前先减至零。
    float max_rotation_rad_s = 10.0f; // 底盘旋转目标角速度上限，rad/s。
    float stop_speed_m_s = 0.001f; // 单轮目标线速度低于此值时，行走目标清零并保持舵角。
    float feedback_alpha = 0.032258f; // 每个 1 ms 控制周期的一阶低通平滑权重。
    float compensation_deadband_rad = 0.05f; // 非 ROTATE 模式下小于此值的舵角误差不参与 cos³ 衰减。

    // M3508 参考换算：S = 16384 / (20 A * 0.30 N·m/A)，输出限幅 ±8192（±10 A 电流指令）。
    static constexpr float wheel_torque_to_current_raw = 16384.0f / (20.0f * 0.30f);
    // 行走速度环输出电流原始指令；舵角环输出 rad/s；舵向速度环输出 GM6020 电流原始指令。
    // 以下为示范参考初值，实车启用前须按 rad / rad/s 反馈重新整定。
    ChassisPidConfig wheel_speed_pid{0.5f * wheel_torque_to_current_raw,
                                     0.001f * wheel_torque_to_current_raw / 0.001f,
                                     0.1f * wheel_torque_to_current_raw * 0.001f,
                                     0.5f * wheel_torque_to_current_raw,
                                     8192.0f,
                                     0.0f};
    // 舵速目标上限取 GM6020 在 24 V 下的空载规格 320 rpm（约 33.51 rad/s）。
    ChassisPidConfig steer_angle_pid{60.0f, 0.0f, 0.0f, 0.0f,
                                     320.0f * (2.0f * kPiRad / 60.0f),
                                     0.0f};
    ChassisPidConfig steer_speed_pid{770.0f, 450.0f, 0.0f, 1500.0f, 9000.0f, 0.0f};
};

// 默认 calibration_confirmed = false，避免未标定固件直接驱动实车输出。
constexpr ChassisConfig kChassisConfig{};
constexpr uint64_t kChassisCommandMaxAgeUs = 100000U;

#endif
