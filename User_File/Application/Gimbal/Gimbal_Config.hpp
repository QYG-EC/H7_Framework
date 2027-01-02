#pragma once

#include "board_motors.h"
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
    BoardMotorBinding wiring{};
    bool reverse = false;
    float position_max = 3.14f;
    float velocity_max = 30.0f;
    float torque_max = 10.0f;
    float rs_position_max_rad = 0.0f;
    float rs_current_limit_a = 0.0f;
    float rs_torque_limit_nm = 0.0f;
    uint16_t rs_timeout_ms = 0U;
};

struct Struct_Gimbal_Config
{
    Struct_Gimbal_Motor_Config yaw{};
    Struct_Gimbal_Motor_Config pitch{};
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
#if H7_HAS_APP_MOTOR_GIMBAL_YAW
    config.yaw.wiring = AppMotors::gimbal_yaw();
#endif
#if H7_HAS_APP_MOTOR_GIMBAL_PITCH
    config.pitch.wiring = AppMotors::gimbal_pitch();
#endif
    return config;
}
