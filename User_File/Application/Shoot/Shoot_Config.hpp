#pragma once

#include "physical_units.hpp"

#include <cstdint>

struct ShootPidConfig
{
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float integral_limit = 0.0f;
    float output_limit = 0.0f;
};

struct ShootConfig
{
    float default_friction_speed_rad_s = 25.0f;
    float default_rate_hz = 10.0f;
    float one_bullet_angle_rad = ConfigDegToRad(36.0);
    float reverse_speed_rad_s = ConfigDegToRad(-360.0);
    float friction_gear_ratio = 1.0f;
    bool friction_left_reverse = false;
    bool friction_right_reverse = true;
    bool loader_reverse = false;
    float loader_gear_ratio = 0.0f;
    ShootPidConfig friction_speed_pid{
        .kp = 7.5f,
        .ki = 5.0f,
        .kd = 0.0f,
        .integral_limit = 16000.0f,
        .output_limit = 16000.0f};
    ShootPidConfig loader_current_pid{
        .kp = 1.0f,
        .ki = 50.0f,
        .kd = 0.0f,
        .integral_limit = 12000.0f,
        .output_limit = 12000.0f};
    ShootPidConfig loader_speed_pid{
        .kp = 7.5f,
        .ki = 20.0f,
        .kd = 0.0f,
        .integral_limit = 12000.0f,
        .output_limit = 12000.0f};
    ShootPidConfig loader_angle_pid{
        .kp = 10.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .integral_limit = 0.0f,
        .output_limit = ConfigDegToRad(360.0)};
};

#include "shoot_config_values.hpp"

inline constexpr ShootConfig kShootConfig = Make_Shoot_Config();
