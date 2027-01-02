/**
 * @file Chassis.cpp
 * @brief 四轮底盘命令、运动规划与反馈。
 *
 * 舵轮运动学、最短转向、cos³ 轮速补偿、平移加减速斜坡、停车保舵与单轮换向零速制动
 * 提炼自 2027_UL_Sentinel_Chassis（运动学参考 Rudder-Swerve-Control），适配本框架
 * DJI 电机组、静态 Message Center 与 1 kHz ControlTask 调度。
 *
 * @note 默认 calibration_confirmed = false，实车启用前须确认总线、ID、方向、单圈零位与 PID。
 * @note 本示范保持现有 4 种 ChassisMode 契约，未接入云台相对角跟随、大 yaw 或功率限幅闭环。
 */

#include "Chassis.hpp"
#if H7_BLACK_BOX
#include "BlackBox/BlackBox.hpp"
#endif
#if H7_DIAGNOSTICS
#include "Diagnostics.hpp"
#endif

#include "Chassis_Config.hpp"
#include "SwerveKinematics.hpp"
#include "board_motors.h"
#include "dji_motor.h"
#include "message_center.h"

#include <cmath>

namespace
{
struct ChassisControlState
{
    ChassisMode mode = ChassisMode::ZERO_FORCE;
    bool active = false;
};

struct WheelReversal
{
    float applied_rad_s = 0.0f;
    int direction = 0;
    bool ramping = false;

    /**
     * @brief 单轮速度目标换向时先零速闭环制动，待原方向轮速接近零再斜坡反向起步。
     */
    float Update(float target_rad_s, float measured_rad_s)
    {
        if (target_rad_s == 0.0f)
        {
            applied_rad_s = 0.0f;
            return 0.0f;
        }

        const int requested_direction = target_rad_s > 0.0f ? 1 : -1;
        if (direction != 0 && direction != requested_direction)
        {
            applied_rad_s = 0.0f;
            ramping = true;
        }
        direction = requested_direction;
        if (ramping)
        {
            if (static_cast<float>(direction) * measured_rad_s < -1.0f)
            {
                applied_rad_s = 0.0f;
                return applied_rad_s;
            }
            const float step = kChassisConfig.translation_accel_m_s2 * 0.001f /
                               kChassisConfig.wheel_radius_m;
            applied_rad_s = std::copysign(
                std::fmin(std::fabs(target_rad_s), std::fabs(applied_rad_s) + step),
                target_rad_s);
            ramping = applied_rad_s != target_rad_s;
            return applied_rad_s;
        }
        applied_rad_s = target_rad_s;
        return applied_rad_s;
    }
};

struct ChassisContext
{
    Publisher<ChassisFeedback> feedback_publisher{MessageCenter::Chassis_Feedback_Topic};
    ChassisControlState control{};
    float planned_vx_m_s = 0.0f;
    float planned_vy_m_s = 0.0f;
    bool translation_stop_pending = false;
    float previous_steer_target[4]{};
    ChassisFeedback feedback{};
    WheelReversal wheel_reversal[4];
    bool initialized = false;
    bool outputs_submitted = false; // 仅表示 BSP 接受最新帧，不是硬件执行确认。
    uint8_t feedback_divider = 0U;
};

ChassisContext ctx;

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

/** @brief 校验传动与 PID 参数，注册四个行走电机、四个舵向电机及两个发送组。 */
bool InitMotors()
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

bool RequestMotorsEnabled(bool enabled)
{
    const bool wheel_ok = wheel_group.RequestEnabled(enabled);
    const bool steer_ok = steer_group.RequestEnabled(enabled);
    return wheel_ok && steer_ok;
}

// 离线位图低四位为行走，高四位为舵向，每组依次为左前、右前、左后、右后。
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

bool MotorsReady()
{
    for (unsigned i = 0U; i < 4U; ++i)
    {
        if (!wheel_motor[i].GetMotionSnapshot().ready || !steer_motor[i].GetMotionSnapshot().ready)
            return false;
    }
    return true;
}

bool SubmitTargets(const float wheel_target[4], const float steer_target[4])
{
    const bool wheel_ok = wheel_group.Control(
        wheel_target[0], wheel_target[1], wheel_target[2], wheel_target[3]);
    const bool steer_ok = steer_group.Control(
        steer_target[0], steer_target[1], steer_target[2], steer_target[3]);
    return wheel_ok && steer_ok;
}

float Limit(float value, float maximum)
{
    return std::fmax(-maximum, std::fmin(value, maximum));
}

bool Chassis_ConfigValid(const ChassisConfig& config)
{
    const float positive[] = {
        config.half_length_m, config.half_width_m, config.wheel_radius_m,
        config.max_translation_m_s, config.max_rotation_rad_s, config.stop_speed_m_s,
        config.feedback_alpha, config.translation_accel_m_s2, config.translation_decel_m_s2};
    for (float value : positive)
    {
        if (!std::isfinite(value) || value <= 0.0f)
        {
            return false;
        }
    }
    if (!std::isfinite(config.compensation_deadband_rad) ||
        config.compensation_deadband_rad < 0.0f ||
        config.compensation_deadband_rad >= kPiRad / 2.0f ||
        config.feedback_alpha > 1.0f)
    {
        return false;
    }
    for (unsigned i = 0U; i < 4U; ++i)
    {
        if (!std::isfinite(config.steer_offset_rad[i]))
        {
            return false;
        }
    }
    return true;
}

/** @brief 先按最大分量归一化再限模长，避免大输入求平方溢出。 */
void LimitTranslation(const ChassisConfig& config, float& vx, float& vy)
{
    const float largest = std::fmax(std::fabs(vx), std::fabs(vy));
    if (largest > 0.0f)
    {
        const float unit_x = vx / largest;
        const float unit_y = vy / largest;
        const float component_limit = config.max_translation_m_s / std::hypot(unit_x, unit_y);
        if (largest > component_limit)
        {
            vx = unit_x * component_limit;
            vy = unit_y * component_limit;
        }
    }
}

/** @brief 单轴加减速斜坡；反向请求先以减速斜率归零，再以加速斜率反向起步。 */
float PlanTranslationAxis(const ChassisConfig& config, float previous, float target)
{
    if (previous * target < 0.0f)
    {
        target = 0.0f;
    }
    constexpr float dt_s = 0.001f;
    const float rate = std::fabs(target) > std::fabs(previous)
                           ? config.translation_accel_m_s2
                           : config.translation_decel_m_s2;
    return previous + Limit(target - previous, rate * dt_s);
}

void PlanTranslation(const ChassisConfig& config, const ChassisCmd& command,
                     float& planned_vx, float& planned_vy, ChassisVelocity& velocity)
{
    float vx = command.velocity_x_m_s;
    float vy = command.velocity_y_m_s;
    LimitTranslation(config, vx, vy);
    planned_vx = PlanTranslationAxis(config, planned_vx, vx);
    planned_vy = PlanTranslationAxis(config, planned_vy, vy);
    LimitTranslation(config, planned_vx, planned_vy);
    velocity.vx_m_s = planned_vx;
    velocity.vy_m_s = planned_vy;
}

/**
 * @brief 平移收杆且无主动旋转时保持上一周期舵角，沿锁定轮向减速并在停车后继续保舵。
 */
bool HoldSteeringDuringStop(const ChassisConfig& config, const ChassisCmd& command,
                            bool& stop_pending)
{
    if (command.mode == ChassisMode::ROTATE || command.angular_velocity_rad_s != 0.0f)
    {
        stop_pending = false;
        return false;
    }
    if (std::hypot(command.velocity_x_m_s, command.velocity_y_m_s) >= config.stop_speed_m_s)
    {
        stop_pending = true;
        return false;
    }
    return stop_pending;
}

/**
 * @brief 裁决底盘输出许可、模式切换复位与速度限幅。
 * @note 保持框架 4 种 ChassisMode 契约；未接入云台相对角时，活跃模式统一使用车体坐标目标。
 */
bool Chassis_ResolveCommand(const ChassisConfig& config, ChassisControlState& state,
                            const ChassisCmd& command, bool command_fresh, bool all_online,
                            ChassisVelocity& velocity, bool& reset_controllers)
{
    velocity = {};
    reset_controllers = false;
    if (!config.calibration_confirmed || !command_fresh || !all_online ||
        command.mode == ChassisMode::ZERO_FORCE ||
        static_cast<uint8_t>(command.mode) > static_cast<uint8_t>(ChassisMode::ROTATE) ||
        !std::isfinite(command.velocity_x_m_s) ||
        !std::isfinite(command.velocity_y_m_s) ||
        !std::isfinite(command.angular_velocity_rad_s))
    {
        reset_controllers = state.active;
        state = {};
        return false;
    }

    const bool mode_changed = state.mode != command.mode;
    reset_controllers = !state.active || mode_changed;
    state.active = true;
    state.mode = command.mode;

    float vx = command.velocity_x_m_s;
    float vy = command.velocity_y_m_s;
    LimitTranslation(config, vx, vy);
    velocity.vx_m_s = vx;
    velocity.vy_m_s = vy;
    velocity.wz_rad_s = Limit(command.angular_velocity_rad_s, config.max_rotation_rad_s);
    return true;
}

void ResetControllers()
{
    ctx.planned_vx_m_s = 0.0f;
    ctx.planned_vy_m_s = 0.0f;
    ctx.translation_stop_pending = false;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        ctx.wheel_reversal[i] = {};
        ResetPID(wheel_motor[i].speed_pid);
        ResetPID(steer_motor[i].angle_pid);
        ResetPID(steer_motor[i].speed_pid);
    }
}

} // namespace

/**
 * @brief 启动阶段校验配置并初始化行走与舵向执行器。
 * @return 全部参数合法、电机注册与发送组绑定成功时为 true。
 * @note 仅调用一次；成功后请求零输出，不执行机械寻零，不等待电机反馈。
 */
bool Chassis_Init(void)
{
    if (ctx.initialized || !Chassis_ConfigValid(kChassisConfig))
    {
        return false;
    }

    ctx.control = {};
    ctx.planned_vx_m_s = 0.0f;
    ctx.planned_vy_m_s = 0.0f;
    ctx.translation_stop_pending = false;
    ctx.feedback = {};
    ctx.feedback_divider = 0U;
    ctx.outputs_submitted = false;

    ctx.initialized = InitMotors();
    if (ctx.initialized)
    {
        ctx.outputs_submitted = RequestMotorsEnabled(false);
    }
    return ctx.initialized;
}

/**
 * @brief 1 kHz 读取新鲜命令、规划与解算四舵轮目标、提交组输出并分频发布反馈。
 * @note 未确认标定、命令超过 100 ms、ZERO_FORCE、任一电机离线或提交失败时全组失能。
 */
void Chassis_Update(void)
{
    ChassisCmd command{};
    const bool command_fresh = MessageCenter::Chassis_Command_Topic.ReadFresh(
        command, kChassisCommandMaxAgeUs);

    if (ctx.initialized)
    {
        float wheel_speed[4]{};
        float steer_angle[4]{};
        const uint8_t offline_mask = ReadMotion(wheel_speed, steer_angle);
        const bool online = offline_mask == 0U;
#if H7_BLACK_BOX
        // 只在运行中触发，避免上电尚未收到首帧就冻结。
        if (ctx.feedback.enabled)
        {
            if (!online) BlackBox::Mark(BlackBox::Trigger::MotorOffline);
            else if (!command_fresh) BlackBox::Mark(BlackBox::Trigger::CommandTimeout);
        }
#endif
#if H7_DIAGNOSTICS
        Diagnostics_SetMotorOfflineMask(offline_mask);
#endif

        const ChassisVelocity measured = online
                                             ? Chassis_EstimateVelocity(kChassisConfig, wheel_speed, steer_angle)
                                             : ChassisVelocity{};
        ChassisVelocity target{};
        bool reset = false;
        const bool enabled = Chassis_ResolveCommand(
            kChassisConfig, ctx.control, command, command_fresh, online, target, reset);
        if (reset)
        {
            ResetControllers();
        }

        // 先根据功能条件请求使能，再检查 ready，避免 ready 与 RequestEnabled 循环依赖。
        ctx.outputs_submitted = RequestMotorsEnabled(enabled);
        bool ready = enabled && ctx.outputs_submitted && MotorsReady();
        float wheel_target[4]{};
        float steer_target[4]{};
        if (ready)
        {
            if (reset)
            {
                // 首次就绪、恢复或模式切换首周期只捕获当前舵角，下一周期再响应运动目标。
                for (unsigned i = 0U; i < 4U; ++i)
                {
                    steer_target[i] = steer_angle[i];
                }
            }
            else
            {
                PlanTranslation(kChassisConfig, command,
                                ctx.planned_vx_m_s, ctx.planned_vy_m_s, target);
                if (HoldSteeringDuringStop(kChassisConfig, command, ctx.translation_stop_pending))
                {
                    target.wz_rad_s = 0.0f;
                    for (unsigned i = 0U; i < 4U; ++i)
                    {
                        steer_target[i] = ctx.previous_steer_target[i];
                    }
                    Chassis_ProjectTranslation(kChassisConfig, target, steer_target, wheel_target);
                }
                else
                {
                    Chassis_CalculateTargets(kChassisConfig, target,
                                             command.mode == ChassisMode::ROTATE,
                                             steer_angle, wheel_target, steer_target);
                }
            }

            for (unsigned i = 0U; i < 4U; ++i)
            {
                ctx.previous_steer_target[i] = steer_target[i];
                wheel_target[i] = ctx.wheel_reversal[i].Update(wheel_target[i], wheel_speed[i]);
            }

            ctx.outputs_submitted = SubmitTargets(wheel_target, steer_target);
            ready = ctx.outputs_submitted;
        }

        if (enabled && !ready)
        {
            // 提交失败或采样后掉线：关闭两组并复位控制器，下周期重新捕获姿态。
            ctx.outputs_submitted = RequestMotorsEnabled(false);
            ctx.control = {};
            ResetControllers();
        }

#if H7_BLACK_BOX
        if (enabled && !ready && ctx.feedback.enabled) BlackBox::Mark(BlackBox::Trigger::OutputFailed);
        if (auto *sample = BlackBox::CurrentFrame())
        {
            sample->flags |= BlackBox::MotionPresent;
            if (command_fresh) sample->flags |= BlackBox::CommandFresh;
            if (ready) sample->flags |= BlackBox::Submitted;
            sample->offline_mask = offline_mask;
            sample->mode = static_cast<uint8_t>(command.mode);
            sample->command[0] = command.velocity_x_m_s;
            sample->command[1] = command.velocity_y_m_s;
            sample->command[2] = command.angular_velocity_rad_s;
            for (unsigned i = 0; i < 4; ++i)
            {
                sample->wheel_rad_s[i] = wheel_speed[i];
                sample->steer_rad[i] = steer_angle[i];
                sample->wheel_target_rad_s[i] = wheel_target[i];
                sample->steer_target_rad[i] = steer_target[i];
            }
        }
#endif
        ctx.feedback.online = online;
        ctx.feedback.enabled = ready;
        if (!online)
        {
            ctx.feedback.velocity_x_m_s = 0.0f;
            ctx.feedback.velocity_y_m_s = 0.0f;
            ctx.feedback.angular_velocity_rad_s = 0.0f;
        }
        else
        {
            const float alpha = kChassisConfig.feedback_alpha;
            ctx.feedback.velocity_x_m_s += alpha * (measured.vx_m_s - ctx.feedback.velocity_x_m_s);
            ctx.feedback.velocity_y_m_s += alpha * (measured.vy_m_s - ctx.feedback.velocity_y_m_s);
            ctx.feedback.angular_velocity_rad_s +=
                alpha * (measured.wz_rad_s - ctx.feedback.angular_velocity_rad_s);
        }
    }

    if (++ctx.feedback_divider >= 10U)
    {
        ctx.feedback_divider = 0U;
        ctx.feedback_publisher.Publish(ctx.feedback);
    }
}
