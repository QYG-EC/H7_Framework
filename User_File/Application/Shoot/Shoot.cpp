/**
 * @file Shoot.cpp
 * @brief 摩擦轮与拨弹盘应用，参考 Meta-Embedded-NG 移植。
 *
 * 未直接移植热量限制和堵转阈值：这些参数依赖实车机构与裁判系统数据，当前
 * 工程尚不具备可靠标定条件。
 * 当前无摩擦轮达速、卡弹回退、热量/裁判互锁或完整 FEEDING 状态机。
 */

#include "Shoot.hpp"
#include "Shoot_Config.hpp"
#include "ShootDrive.hpp"
#include "message_center.h"

#include <cmath>

namespace
{
struct ShootContext
{
    Subscriber<ShootCmd> command_subscriber{MessageCenter::Shoot_Command_Topic};
    Publisher<ShootFeedback> feedback_publisher{MessageCenter::Shoot_Feedback_Topic};
    ShootCmd command{};
    ShootFeedback feedback{};
    uint8_t feedback_divider = 0U;
    ShootFriction::Motion friction{};
    ShootLoader::Motion loader{};
    bool disable_pending = false;
    bool initialized = false;
    bool loader_was_ready = false; // 恢复首周期丢弃等待期间的事件，之后只接受新请求。
    bool event_angle_active = false; // 表示正在保持事件累加的角目标，不表示弹丸已完成发射。
    float loader_angle_target_rad = 0.0f;
};

ShootContext ctx;
} // namespace

static bool Shoot_RequestEnabled(bool enabled)
{
    const bool friction_ok = ShootFriction::RequestEnabled(enabled);
    const bool loader_ok = ShootLoader::RequestEnabled(enabled);
    return friction_ok && loader_ok;
}

static void Shoot_DiscardActions()
{
    ctx.event_angle_active = false;
    ctx.loader_angle_target_rad = 0.0f;
    // 按队列快照限制循环次数，避免恢复后补执行旧请求。
    ShootEvent discarded_event;
    size_t pending_events = MessageCenter::Shoot_Event_Queue.Size();
    while (pending_events-- > 0U && MessageCenter::Shoot_Event_Queue.Pop(discarded_event))
    {
    }
}

static bool Shoot_ApplyCommand()
{
    if (!Shoot_RequestEnabled(true))
    {
        return false;
    }
    float friction_reference_rad_s = 0.0f; // Friction OFF 是使能状态下的零速度，不等于总开关 OFF。
    if (ctx.command.friction_mode == FrictionMode::ON) // 摩擦轮开启时采用正速度目标，否则保持零速度目标。
    {
        friction_reference_rad_s = ctx.command.friction_speed_rad_s > 0.0f
                                       ? ctx.command.friction_speed_rad_s
                                       : kShootConfig.default_friction_speed_rad_s;
    }
    if (!ShootFriction::SubmitSpeed(friction_reference_rad_s))
    {
        return false;
    }

    float loader_speed_target_rad_s = 0.0f;
    switch (ctx.command.loader_mode)
    {
    case LoaderMode::BURST:
    {
        // 连发以角速度控制，退出之前的事件角度保持；射速乘单弹角得到 rad/s。
        ctx.event_angle_active = false;
        const float rate = ctx.command.shoot_rate_hz > 0.0f
                               ? ctx.command.shoot_rate_hz
                               : kShootConfig.default_rate_hz;
        loader_speed_target_rad_s = ctx.command.loader_speed_rad_s != 0.0f
                                        ? ctx.command.loader_speed_rad_s
                                        : rate * kShootConfig.one_bullet_angle_rad;
        break;
    }

    case LoaderMode::REVERSE:
        ctx.event_angle_active = false;
        loader_speed_target_rad_s = ctx.command.loader_speed_rad_s != 0.0f
                                        ? -std::fabs(ctx.command.loader_speed_rad_s)
                                        : kShootConfig.reverse_speed_rad_s;
        break;

    case LoaderMode::STOP:
    default:
    {
        ShootEvent event;
        /* 每个 1 ms 周期最多取一个逻辑请求并累加目标角，不等待前一发物理完成。 */
        if (MessageCenter::Shoot_Event_Queue.Pop(event)) // STOP 模式有排队动作时，每周期只取一个请求。
        {
            if (!ctx.event_angle_active) // 还没有事件目标时，从当前拨弹盘累计角起步。
            {
                // 首次动作从当前反馈角起步；后续动作继续累加，避免覆盖排队的弹位。
                ctx.loader_angle_target_rad = ctx.loader.angle_rad;
            }
            const float bullet_count =
                event.type == ShootEventType::ShootTriple ? 3.0f : 1.0f;
            ctx.loader_angle_target_rad +=
                bullet_count * kShootConfig.one_bullet_angle_rad;
            ctx.event_angle_active = true;
        }
        break;
    }
    }

    return ctx.event_angle_active ? ShootLoader::SubmitAngle(ctx.loader_angle_target_rad)
                                  : ShootLoader::SubmitSpeed(loader_speed_target_rad_s);
}

static void Shoot_UpdateFeedback(bool enabled)
{
    ctx.feedback.friction_left_speed_rad_s = ctx.friction.left_speed_rad_s;
    ctx.feedback.friction_right_speed_rad_s = ctx.friction.right_speed_rad_s;
    ctx.feedback.loader_angle_rad = ctx.loader.angle_rad;
    ctx.feedback.loader_speed_rad_s = ctx.loader.speed_rad_s;
    ctx.feedback.enabled = enabled && ctx.friction.ready && ctx.loader.ready;
    ctx.feedback.online = ctx.friction.online && ctx.loader.online;
}

bool Shoot_Init(void)
{
    ctx.command = {};
    ctx.feedback = {};
    ctx.feedback_divider = 0U;
    ctx.disable_pending = false;
    ctx.loader_was_ready = false;
    ctx.event_angle_active = false;
    ctx.loader_angle_target_rad = 0.0f;
    ctx.initialized = ShootFriction::Init() && ShootLoader::Init() && Shoot_RequestEnabled(false);
    return ctx.initialized;
}

/**
 * @brief 1 kHz 入口：读取命令和反馈、清理禁用/未就绪/恢复时的旧动作，并以 100 Hz 发布反馈。
 * @note Subscriber::Read 不检查消息年龄；未读到命令时保留上一帧，上层必须维护安全命令。
 */
void Shoot_Update(void)
{
    /* 每个控制周期读取最新命令；没有新消息时继续执行上一帧。 */
    ShootCmd command;
    if (ctx.command_subscriber.Read(command)) // Topic 有可读值时更新缓存，读取成功不代表命令仍新鲜。
    {
        ctx.command = command;
    }

    if (ctx.initialized)
    {
        ctx.friction = ShootFriction::ReadMotion();
        ctx.loader = ShootLoader::ReadMotion();
    }
    const bool enabled = ctx.initialized && !ctx.disable_pending && ctx.command.shoot_mode == ShootMode::ON;
    const bool loader_ready = enabled && ctx.loader.ready;
    if (!loader_ready || !ctx.loader_was_ready)
    {
        Shoot_DiscardActions();
    }
    ctx.loader_was_ready = loader_ready;

    if (ctx.initialized)
    {
        const bool submitted = enabled && Shoot_ApplyCommand();
        if (!submitted)
        {
            // 失能提交失败时，下周期先重试失能，不得直接恢复有效目标。
            ctx.disable_pending = !Shoot_RequestEnabled(false);
            if (enabled)
            {
                ctx.loader_was_ready = false;
                Shoot_DiscardActions();
            }
        }
        Shoot_UpdateFeedback(submitted);
    }

    /* 控制按 1 kHz 更新，应用层反馈降频到 100 Hz。 */
    ctx.feedback_divider++;
    if (ctx.feedback_divider >= 10U) // 每十个 1 ms 周期发布一次反馈。
    {
        ctx.feedback_divider = 0U;
        ctx.feedback_publisher.Publish(ctx.feedback);
    }
}
