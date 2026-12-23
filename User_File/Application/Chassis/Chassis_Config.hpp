#pragma once

#include "physical_units.hpp"

#include <cstdint>

namespace ChassisDefaults
{
inline constexpr uint64_t kChassisCommandMaxAgeUs = 100000ULL;
}

// M3508 电流满量程 20 A，转矩常数 0.30 N·m/A。
constexpr float WheelTorqueRaw(double torque_nm)
{
    return static_cast<float>(torque_nm * (16384.0 / (20.0 * 0.30)));
}

constexpr float SteerRpmToRadS(double rpm)
{
    return static_cast<float>(rpm * (2.0 * std::numbers::pi / 60.0));
}

struct ChassisPidConfig
{
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float integral_limit = 0.0f;
    float output_limit = 0.0f;
    float d_filter_cutoff_hz = 0.0f;
};

struct ChassisConfig
{
    bool calibration_confirmed = false;
    float half_length_m = 0.1845f;
    float half_width_m = 0.1845f;
    float wheel_radius_m = 0.058f;
    float wheel_gear_ratio = 19.0f;
    float steer_gear_ratio = 1.0f;
    uint8_t wheel_motor_id[4] = {1U, 2U, 3U, 4U};
    uint8_t steer_motor_id[4] = {1U, 2U, 3U, 4U};
    bool wheel_reverse[4] = {false, false, false, false};
    bool steer_reverse[4] = {false, false, false, false};
    float steer_offset_rad[4] = {ConfigDegToRad(0.0), ConfigDegToRad(0.0), ConfigDegToRad(0.0), ConfigDegToRad(0.0)};
    float max_translation_m_s = 3.5f;
    float translation_accel_m_s2 = 5.0f;
    float translation_decel_m_s2 = 10.0f;
    float max_rotation_rad_s = 10.0f;
    float stop_speed_m_s = 0.001f;
    float feedback_alpha = 0.032258f;
    float compensation_deadband_rad = 0.05f;
    static constexpr float wheel_torque_to_current_raw = WheelTorqueRaw(1.0);
    ChassisPidConfig wheel_speed_pid{
        .kp = WheelTorqueRaw(0.5),
        .ki = WheelTorqueRaw(1.0),
        .kd = WheelTorqueRaw(0.0001),
        .integral_limit = WheelTorqueRaw(0.5),
        .output_limit = 8192.0f,
        .d_filter_cutoff_hz = 0.0f};
    ChassisPidConfig steer_angle_pid{
        .kp = 60.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .integral_limit = 0.0f,
        .output_limit = SteerRpmToRadS(320.0),
        .d_filter_cutoff_hz = 0.0f};
    ChassisPidConfig steer_speed_pid{
        .kp = 770.0f,
        .ki = 450.0f,
        .kd = 0.0f,
        .integral_limit = 1500.0f,
        .output_limit = 9000.0f,
        .d_filter_cutoff_hz = 0.0f};
};

#include "chassis_config_values.hpp"

inline constexpr ChassisConfig kChassisConfig = Make_Chassis_Config();
