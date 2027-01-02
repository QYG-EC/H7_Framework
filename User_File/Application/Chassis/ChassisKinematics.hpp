#pragma once

struct ChassisConfig;

struct ChassisVelocity
{
    float vx_m_s = 0.0f;
    float vy_m_s = 0.0f;
    float wz_rad_s = 0.0f;
};

// 轮序为左前、右前、左后、右后。角度与速度均为输出轴 SI 单位。
void Chassis_CalculateTargets(const ChassisConfig& config, const ChassisVelocity& velocity,
                              bool rotating, const float current_angle_rad[4],
                              float wheel_target_rad_s[4], float steer_target_rad[4]);
void Chassis_ProjectTranslation(const ChassisConfig& config, const ChassisVelocity& velocity,
                                const float steer_target[4], float wheel_target[4]);
ChassisVelocity Chassis_EstimateVelocity(const ChassisConfig& config,
                                         const float wheel_speed_rad_s[4],
                                         const float steer_angle_rad[4]);
