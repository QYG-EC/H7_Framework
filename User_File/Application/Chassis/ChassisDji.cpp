#include "ChassisDrive.hpp"
#include "Chassis_Config.hpp"
#include "board_motors.h"
#include "dji_motor.h"

#include <cmath>

namespace ChassisDrive
{
namespace
{
Class_DJIMotor wheel_motor[4];
Class_DJIMotor steer_motor[4];
Class_DJIMotor_Group wheel_group;
Class_DJIMotor_Group steer_group;

bool PidConfigValid(const ChassisPidConfig& pid)
{
    return std::isfinite(pid.kp) && std::isfinite(pid.ki) && std::isfinite(pid.kd) &&
           std::isfinite(pid.integral_limit) && pid.integral_limit >= 0.0f &&
           std::isfinite(pid.output_limit) && pid.output_limit >= 0.0f &&
           std::isfinite(pid.d_filter_cutoff_hz) && pid.d_filter_cutoff_hz >= 0.0f;
}

PID_InitTypeDef MakePID(const ChassisPidConfig& config)
{
    PID_InitTypeDef pid{};
    pid.K_P = config.kp;
    pid.K_I = config.ki;
    pid.K_D = config.kd;
    pid.I_Out_Max = config.integral_limit;
    pid.Out_Max = config.output_limit;
    pid.D_T = 0.001f;
    pid.D_Filter_Cutoff = config.d_filter_cutoff_hz;
    return pid;
}

/**
 * @brief 重建 PID 以清除积分、微分与低通历史，同时保留调试器在线修改的增益与限幅。
 */
void ResetPID(Class_PID& pid)
{
    const float kp = pid.Get_K_P();
    const float ki = pid.Get_K_I();
    const float kd = pid.Get_K_D();
    const float kf = pid.Get_K_F();
    const float integral_limit = pid.Get_I_Out_Max();
    const float output_limit = pid.Get_Out_Max();
    const float dt = pid.Get_D_T() > 0.0f ? pid.Get_D_T() : 0.001f;
    const float iv_a = pid.Get_I_Variable_Speed_A();
    const float iv_b = pid.Get_I_Variable_Speed_B();
    const float i_sep = pid.Get_I_Separate_Threshold();
    const Enum_PID_D_First d_first = pid.Get_D_First();
    const float d_filter_cutoff = pid.Get_D_Filter_Cutoff();

    pid = Class_PID{};
    pid.Init(kp, ki, kd, kf, integral_limit, output_limit, dt, 0.0f,
             iv_a, iv_b, i_sep, d_first, d_filter_cutoff);
}
} // namespace

bool Init()
{
    const BoardMotorBinding wheel_bindings[4] = {
        AppMotors::chassis_wheel_fl(),
        AppMotors::chassis_wheel_fr(),
        AppMotors::chassis_wheel_rl(),
        AppMotors::chassis_wheel_rr(),
    };
    const BoardMotorBinding steer_bindings[4] = {
        AppMotors::chassis_steer_fl(),
        AppMotors::chassis_steer_fr(),
        AppMotors::chassis_steer_rl(),
        AppMotors::chassis_steer_rr(),
    };

    if (kChassisConfig.steer_gear_ratio != 1.0f ||
        !PidConfigValid(kChassisConfig.steer_angle_pid) ||
        !PidConfigValid(kChassisConfig.steer_speed_pid))
    {
        return false;
    }
    for (const auto& binding : wheel_bindings)
    {
        if (binding.dji_model == BoardDJIMotorModel::M2006)
        {
            const auto& pid = kChassisConfig.m2006_speed_pid;
            if (!std::isfinite(kChassisConfig.m2006_gear_ratio) || kChassisConfig.m2006_gear_ratio <= 0.0f ||
                !PidConfigValid(pid) || pid.kp <= 0.0f || pid.output_limit <= 0.0f || pid.output_limit > 10000.0f ||
                pid.integral_limit > pid.output_limit)
            {
                return false;
            }
        }
        else if (binding.dji_model != BoardDJIMotorModel::M3508 ||
                 !std::isfinite(kChassisConfig.wheel_gear_ratio) || kChassisConfig.wheel_gear_ratio <= 0.0f ||
                 !PidConfigValid(kChassisConfig.wheel_speed_pid))
        {
            return false;
        }
    }

    Struct_DJIMotor_Init_Config wheel_config{};
    wheel_config.control_mode = Enum_DJIMotor_Control_Mode::CURRENT;
    wheel_config.close_loop = DJI_MOTOR_SPEED_LOOP;
    wheel_config.outer_loop = DJI_MOTOR_SPEED_LOOP;

    Struct_DJIMotor_Init_Config steer_config{};
    steer_config.motor_type = Enum_DJIMotor_Type::GM6020;
    steer_config.control_mode = Enum_DJIMotor_Control_Mode::CURRENT;
    steer_config.gear_ratio = kChassisConfig.steer_gear_ratio;
    steer_config.close_loop = DJI_MOTOR_ANGLE_LOOP | DJI_MOTOR_SPEED_LOOP;
    steer_config.outer_loop = DJI_MOTOR_ANGLE_LOOP;
    steer_config.angle_pid = MakePID(kChassisConfig.steer_angle_pid);
    steer_config.speed_pid = MakePID(kChassisConfig.steer_speed_pid);

    bool initialized = true;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        const bool m2006 = wheel_bindings[i].dji_model == BoardDJIMotorModel::M2006;
        wheel_config.motor_type = m2006 ? Enum_DJIMotor_Type::M2006 : Enum_DJIMotor_Type::M3508;
        wheel_config.gear_ratio = m2006 ? kChassisConfig.m2006_gear_ratio : kChassisConfig.wheel_gear_ratio;
        wheel_config.speed_pid = MakePID(m2006 ? kChassisConfig.m2006_speed_pid : kChassisConfig.wheel_speed_pid);
        wheel_config.hfdcan = wheel_bindings[i].bus;
        wheel_config.can_id = wheel_bindings[i].id;
        wheel_config.reverse = kChassisConfig.wheel_reverse[i];
        steer_config.hfdcan = steer_bindings[i].bus;
        steer_config.can_id = steer_bindings[i].id;
        steer_config.reverse = kChassisConfig.steer_reverse[i];
        initialized = wheel_motor[i].Init(wheel_config) && initialized;
        initialized = steer_motor[i].Init(steer_config) && initialized;
    }
    if (initialized)
    {
        const bool wheel_ok = wheel_group.Init(
            &wheel_motor[0], &wheel_motor[1],
            &wheel_motor[2], &wheel_motor[3]);
        const bool steer_ok = steer_group.Init(
            &steer_motor[0], &steer_motor[1],
            &steer_motor[2], &steer_motor[3]);
        initialized = wheel_ok && steer_ok;
    }

    return initialized;
}

void ResetControllers()
{
    for (unsigned i = 0U; i < 4U; ++i)
    {
        ResetPID(wheel_motor[i].speed_pid);
        ResetPID(steer_motor[i].angle_pid);
        ResetPID(steer_motor[i].speed_pid);
    }
}

bool RequestEnabled(bool enabled)
{
    const bool wheel_ok = wheel_group.RequestEnabled(enabled);
    const bool steer_ok = steer_group.RequestEnabled(enabled);
    return wheel_ok && steer_ok;
}

uint8_t ReadMotion(float wheel_speed_rad_s[4], float steer_angle_rad[4])
{
    uint8_t offline_mask = 0U;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        const auto wheel = wheel_motor[i].GetMotionSnapshot();
        const auto steer = steer_motor[i].GetMotionSnapshot();
        wheel_speed_rad_s[i] = wheel.output_speed;
        steer_angle_rad[i] = steer.output_total_angle;
        if (!wheel.online) offline_mask |= 1U << i;
        if (!steer.online) offline_mask |= 1U << (4U + i);
    }
    return offline_mask;
}

bool Ready()
{
    for (unsigned i = 0U; i < 4U; ++i)
    {
        if (!wheel_motor[i].GetMotionSnapshot().ready || !steer_motor[i].GetMotionSnapshot().ready)
            return false;
    }
    return true;
}

bool Submit(const float wheel_target[4], const float steer_target[4])
{
    const bool wheel_ok = wheel_group.Control(
        wheel_target[0], wheel_target[1], wheel_target[2], wheel_target[3]);
    const bool steer_ok = steer_group.Control(
        steer_target[0], steer_target[1], steer_target[2], steer_target[3]);
    return wheel_ok && steer_ok;
}
} // namespace ChassisDrive
