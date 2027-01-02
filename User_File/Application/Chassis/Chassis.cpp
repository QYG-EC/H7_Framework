/**
 * @file Chassis.cpp
 * @brief 四轮底盘命令、运动规划与反馈。
 *
 * 舵轮运动学、最短转向、cos³ 轮速补偿、平移加减速斜坡、停车保舵与单轮换向零速制动
 * 提炼自 2027_UL_Sentinel_Chassis（运动学参考 Rudder-Swerve-Control），适配本框架
 * ChassisDrive、静态 Message Center 与 1 kHz ControlTask 调度。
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
#include "ChassisDrive.hpp"
#include "ChassisKinematics.hpp"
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
    }
    ChassisDrive::ResetControllers();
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

    ctx.initialized = ChassisDrive::Init();
    if (ctx.initialized)
    {
        ctx.outputs_submitted = ChassisDrive::RequestEnabled(false);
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
        const uint8_t offline_mask = ChassisDrive::ReadMotion(wheel_speed, steer_angle);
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
        ctx.outputs_submitted = ChassisDrive::RequestEnabled(enabled);
        bool ready = enabled && ctx.outputs_submitted && ChassisDrive::Ready();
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

            ctx.outputs_submitted = ChassisDrive::Submit(wheel_target, steer_target);
            ready = ctx.outputs_submitted;
        }

        if (enabled && !ready)
        {
            // 提交失败或采样后掉线：关闭两组并复位控制器，下周期重新捕获姿态。
            ctx.outputs_submitted = ChassisDrive::RequestEnabled(false);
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
