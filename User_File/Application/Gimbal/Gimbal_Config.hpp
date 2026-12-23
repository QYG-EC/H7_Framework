#pragma once

#include "board_config.h"
#include "fdcan.h"
#include "physical_units.hpp"

#include <cstdint>

enum class GimbalGyroAxis : uint8_t
{
    X,
    Y,
    Z
};

struct Struct_Gimbal_Motor_Config
{
    FDCAN_HandleTypeDef* bus = nullptr;
    uint8_t id = 0x03U;
    uint16_t feedback_id = 0x005U;
    bool reverse = false;
    float position_max = 3.14f;
    float velocity_max = 30.0f;
    float torque_max = 10.0f;
};

struct Struct_Gimbal_Config
{
    Struct_Gimbal_Motor_Config yaw{};
    Struct_Gimbal_Motor_Config pitch{.id = 0x09U, .feedback_id = 0x019U};
    GimbalGyroAxis yaw_gyro_axis = GimbalGyroAxis::Z;
    GimbalGyroAxis pitch_gyro_axis = GimbalGyroAxis::Y;
    float yaw_gyro_sign = 1.0f;
    float pitch_gyro_sign = 1.0f;
    float yaw_angle_kp = 8.0f;
    float yaw_speed_limit = 15.0f;
    float yaw_speed_kp = 0.0f;
    float yaw_speed_ki = 0.0f;
    float yaw_speed_kd = 0.0f;
    float yaw_integral_limit = 0.0f;
    float yaw_torque_limit = 10.0f;
    float pitch_kp = 20.0f;
    float pitch_kd = 1.0f;
    float pitch_min = ConfigDegToRad(-40.0);
    float pitch_max = ConfigDegToRad(15.0);
    float pitch_speed_limit = 1.0f;
    float pitch_motor_per_imu = 1.0f;
};

#include "gimbal_config_values.hpp"

inline constexpr Struct_Gimbal_Config kGimbalConfig = Make_Gimbal_Config();

inline Struct_Gimbal_Config Gimbal_Default_Config()
{
    Struct_Gimbal_Config config = kGimbalConfig;
    config.yaw.bus = BoardConfig_Get().gimbal_yaw_bus;
    config.pitch.bus = BoardConfig_Get().gimbal_pitch_bus;
    return config;
}
