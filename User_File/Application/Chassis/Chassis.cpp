/**
 * @file Chassis.cpp
 * @brief 基于四舵轮模块（4×M3508 行走 + 4×GM6020 舵向电流模式）的底盘示范应用。
 *
 * 舵轮运动学、最短转向、cos³ 轮速补偿、平移加减速斜坡、停车保舵与单轮换向零速制动
 * 提炼自 2027_UL_Sentinel_Chassis（运动学参考 Rudder-Swerve-Control），适配本框架
 * Class_DJIMotor、静态 Message Center 与 1 kHz ControlTask 调度。
 *
 * @note 默认 calibration_confirmed = false，实车启用前须确认总线、ID、方向、单圈零位与 PID。
 * @note 本示范保持现有 4 种 ChassisMode 契约，未接入云台相对角跟随、大 yaw 或功率限幅闭环。
 */

#include "Chassis.hpp"
#if H7_DIAGNOSTICS
#include "Diagnostics.hpp"
#endif

#include "Chassis_Config.hpp"
#include "board_motors.h"
#include "dji_motor.h"
#include "message_center.h"

#include <cmath>

namespace
{
struct ChassisVelocity
{
    float vx_m_s = 0.0f;
    float vy_m_s = 0.0f;
    float wz_rad_s = 0.0f;
};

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
    Class_DJIMotor wheel_motor[4];
    WheelReversal wheel_reversal[4];
    Class_DJIMotor steer_motor[4];
    Class_DJIMotor_Group wheel_group;
    Class_DJIMotor_Group steer_group;
    bool initialized = false;
    bool outputs_submitted = false; // 仅表示 BSP 接受最新帧，不是硬件执行确认。
    uint8_t feedback_divider = 0U;
};

ChassisContext ctx;

float Limit(float value, float maximum)
{
    return std::fmax(-maximum, std::fmin(value, maximum));
}

float Wrap(float angle)
{
    return std::remainder(angle, 2.0f * kPiRad);
}

/** @brief 轮序 0..3 依次为左前 (+L,+W)、右前 (+L,-W)、左后 (-L,+W)、右后 (-L,-W)。 */
void WheelPosition(const ChassisConfig& config, unsigned index, float& x, float& y)
{
    x = index < 2U ? config.half_length_m : -config.half_length_m;
    y = index % 2U == 0U ? config.half_width_m : -config.half_width_m;
}

bool PidConfigValid(const ChassisPidConfig& pid)
{
    return std::isfinite(pid.kp) && std::isfinite(pid.ki) && std::isfinite(pid.kd) &&
           std::isfinite(pid.integral_limit) && pid.integral_limit >= 0.0f &&
           std::isfinite(pid.output_limit) && pid.output_limit >= 0.0f &&
           std::isfinite(pid.d_filter_cutoff_hz) && pid.d_filter_cutoff_hz >= 0.0f;
}

bool Chassis_ConfigValid(const ChassisConfig& config)
{
    const float positive[] = {
        config.half_length_m, config.half_width_m, config.wheel_radius_m,
        config.wheel_gear_ratio, config.steer_gear_ratio,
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
        config.steer_gear_ratio != 1.0f ||
        config.feedback_alpha > 1.0f ||
        !PidConfigValid(config.wheel_speed_pid) ||
        !PidConfigValid(config.steer_angle_pid) ||
        !PidConfigValid(config.steer_speed_pid))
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

float Chassis_MaxWheelSpeed(const ChassisConfig& config)
{
    return (config.max_translation_m_s +
            config.max_rotation_rad_s * std::hypot(config.half_length_m, config.half_width_m)) /
           config.wheel_radius_m;
}

/**
 * @brief 四舵轮运动学逆解：最短路径转向、cos³ 轮速补偿与四轮同比限速。
 */
void Chassis_CalculateTargets(const ChassisConfig& config, const ChassisVelocity& velocity,
                              bool rotating, const float current_angle_rad[4],
                              float wheel_target_rad_s[4], float steer_target_rad[4])
{
    float maximum = 0.0f;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        float x = 0.0f;
        float y = 0.0f;
        WheelPosition(config, i, x, y);
        const float vx = velocity.vx_m_s - velocity.wz_rad_s * y;
        const float vy = velocity.vy_m_s + velocity.wz_rad_s * x;
        const float speed = std::hypot(vx, vy);
        steer_target_rad[i] = current_angle_rad[i];
        wheel_target_rad_s[i] = 0.0f;
        if (speed < config.stop_speed_m_s)
        {
            continue;
        }

        float error = Wrap(std::atan2(vy, vx) + config.steer_offset_rad[i] - current_angle_rad[i]);
        float direction = 1.0f;
        if (std::fabs(error) > kPiRad / 2.0f)
        {
            error -= std::copysign(kPiRad, error);
            direction = -1.0f;
        }
        steer_target_rad[i] += error;

        const float compensation_error =
            !rotating && std::fabs(error) < config.compensation_deadband_rad ? 0.0f : error;
        const float cosine = std::fmax(0.0f, std::cos(compensation_error));
        wheel_target_rad_s[i] =
            (speed / config.wheel_radius_m) * direction * cosine * cosine * cosine;
        maximum = std::fmax(maximum, std::fabs(wheel_target_rad_s[i]));
    }

    const float limit = Chassis_MaxWheelSpeed(config);
    if (maximum > limit)
    {
        const float scale = limit / maximum;
        for (unsigned i = 0U; i < 4U; ++i)
        {
            wheel_target_rad_s[i] *= scale;
        }
    }
}

/**
 * @brief 四舵轮运动学正解估算车体速度，支持非正方形轮距/轴距布局。
 * @note 仅为轮速运动学估计，不是融合里程计；打滑和零位偏差会影响估计精度。
 */
ChassisVelocity Chassis_EstimateVelocity(const ChassisConfig& config,
                                         const float wheel_speed_rad_s[4],
                                         const float steer_angle_rad[4])
{
    ChassisVelocity velocity{};
    const float radius_squared = config.half_length_m * config.half_length_m +
                                 config.half_width_m * config.half_width_m;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        float x = 0.0f;
        float y = 0.0f;
        WheelPosition(config, i, x, y);
        const float heading = steer_angle_rad[i] - config.steer_offset_rad[i];
        const float speed = wheel_speed_rad_s[i] * config.wheel_radius_m;
        const float vx = speed * std::cos(heading);
        const float vy = speed * std::sin(heading);
        velocity.vx_m_s += vx * 0.25f;
        velocity.vy_m_s += vy * 0.25f;
        velocity.wz_rad_s += (-y * vx + x * vy) / (4.0f * radius_squared);
    }
    return velocity;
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

void ResetControllers()
{
    ctx.planned_vx_m_s = 0.0f;
    ctx.planned_vy_m_s = 0.0f;
    ctx.translation_stop_pending = false;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        ctx.wheel_reversal[i] = {};
        ResetPID(ctx.wheel_motor[i].speed_pid);
        ResetPID(ctx.steer_motor[i].angle_pid);
        ResetPID(ctx.steer_motor[i].speed_pid);
    }
}

bool RequestEnabled(bool enabled)
{
    const bool wheel_ok = ctx.wheel_group.RequestEnabled(enabled);
    const bool steer_ok = ctx.steer_group.RequestEnabled(enabled);
    return wheel_ok && steer_ok;
}
} // namespace

/**
 * @brief 启动阶段校验配置、注册四台 M3508 行走与四台 GM6020 舵向电机，并绑定两个发送组。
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

    const BoardMotorBinding wheel_bindings[4] = {
        BoardMotors::chassis_wheel_fl(),
        BoardMotors::chassis_wheel_fr(),
        BoardMotors::chassis_wheel_rl(),
        BoardMotors::chassis_wheel_rr(),
    };
    const BoardMotorBinding steer_bindings[4] = {
        BoardMotors::chassis_steer_fl(),
        BoardMotors::chassis_steer_fr(),
        BoardMotors::chassis_steer_rl(),
        BoardMotors::chassis_steer_rr(),
    };

    Struct_DJIMotor_Init_Config wheel_config{};
    wheel_config.motor_type = Enum_DJIMotor_Type::M3508;
    wheel_config.control_mode = Enum_DJIMotor_Control_Mode::CURRENT;
    wheel_config.gear_ratio = kChassisConfig.wheel_gear_ratio;
    wheel_config.close_loop = DJI_MOTOR_SPEED_LOOP;
    wheel_config.outer_loop = DJI_MOTOR_SPEED_LOOP;
    wheel_config.speed_pid = MakePID(kChassisConfig.wheel_speed_pid);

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
        wheel_config.hfdcan = wheel_bindings[i].bus;
        wheel_config.can_id = wheel_bindings[i].id;
        wheel_config.reverse = kChassisConfig.wheel_reverse[i];
        steer_config.hfdcan = steer_bindings[i].bus;
        steer_config.can_id = steer_bindings[i].id;
        steer_config.reverse = kChassisConfig.steer_reverse[i];
        initialized = ctx.wheel_motor[i].Init(wheel_config) && initialized;
        initialized = ctx.steer_motor[i].Init(steer_config) && initialized;
    }
    if (initialized)
    {
        const bool wheel_ok = ctx.wheel_group.Init(
            &ctx.wheel_motor[0], &ctx.wheel_motor[1],
            &ctx.wheel_motor[2], &ctx.wheel_motor[3]);
        const bool steer_ok = ctx.steer_group.Init(
            &ctx.steer_motor[0], &ctx.steer_motor[1],
            &ctx.steer_motor[2], &ctx.steer_motor[3]);
        initialized = wheel_ok && steer_ok;
    }

    ctx.initialized = initialized;
    if (initialized)
    {
        ctx.outputs_submitted = RequestEnabled(false);
    }
    return initialized;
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
        bool online = true;
#if H7_DIAGNOSTICS
        uint8_t offline_mask = 0U;
#endif
        for (unsigned i = 0U; i < 4U; ++i)
        {
            const auto wheel = ctx.wheel_motor[i].GetMotionSnapshot();
            const auto steer = ctx.steer_motor[i].GetMotionSnapshot();
            wheel_speed[i] = wheel.output_speed;
            steer_angle[i] = steer.output_total_angle;
            online = online && wheel.online && steer.online;
#if H7_DIAGNOSTICS
            if (!wheel.online) offline_mask |= 1U << i;
            if (!steer.online) offline_mask |= 1U << (4U + i);
#endif
        }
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
        ctx.outputs_submitted = RequestEnabled(enabled);
        bool ready = enabled && ctx.outputs_submitted;
        for (unsigned i = 0U; i < 4U; ++i)
        {
            ready = ctx.wheel_motor[i].GetMotionSnapshot().ready &&
                    ctx.steer_motor[i].GetMotionSnapshot().ready && ready;
        }

        if (ready)
        {
            float wheel_target[4]{};
            float steer_target[4]{};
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
                        const float heading = steer_target[i] - kChassisConfig.steer_offset_rad[i];
                        // 沿锁定轮向投影当前规划平移速度，避免减速过零时改写舵角。
                        const float projected_speed = target.vx_m_s * std::cos(heading) +
                                                      target.vy_m_s * std::sin(heading);
                        wheel_target[i] = std::fabs(projected_speed) < kChassisConfig.stop_speed_m_s
                                              ? 0.0f
                                              : projected_speed / kChassisConfig.wheel_radius_m;
                    }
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

            const bool wheel_ok = ctx.wheel_group.Control(
                wheel_target[0], wheel_target[1], wheel_target[2], wheel_target[3]);
            const bool steer_ok = ctx.steer_group.Control(
                steer_target[0], steer_target[1], steer_target[2], steer_target[3]);
            ctx.outputs_submitted = wheel_ok && steer_ok;
            ready = ctx.outputs_submitted;
        }

        if (enabled && !ready)
        {
            // 提交失败或采样后掉线：关闭两组并复位控制器，下周期重新捕获姿态。
            ctx.outputs_submitted = RequestEnabled(false);
            ctx.control = {};
            ResetControllers();
        }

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
