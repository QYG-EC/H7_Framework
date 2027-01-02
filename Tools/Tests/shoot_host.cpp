#include "Shoot.hpp"
#include "Shoot_Config.hpp"
#include "ShootDrive.hpp"
#include "message_center.h"
#include <cassert>
#include <cmath>

namespace ShootFriction
{
bool enabled, reject;
float speed;
bool Init() { return true; }
Motion ReadMotion() { return {2, 3, true, enabled}; }
bool RequestEnabled(bool request) { enabled = request; return true; }
bool SubmitSpeed(float value)
{
    assert(enabled);
    speed = value;
    return !reject;
}
} // namespace ShootFriction

namespace ShootLoader
{
bool enabled, offline, angle_mode, reject_init, reject_submit, reject_disable;
float position = 1.0f, target;
bool Init() { return !reject_init; }
Motion ReadMotion() { return {position, 4, !offline, enabled && !offline}; }
bool RequestEnabled(bool request)
{
    enabled = request;
    return request || !reject_disable;
}
bool SubmitSpeed(float value)
{
    assert(enabled);
    angle_mode = false;
    target = value;
    return !reject_submit;
}
bool SubmitAngle(float value)
{
    assert(enabled);
    angle_mode = true;
    target = value;
    return !reject_submit;
}
} // namespace ShootLoader

int main(int argc, char**)
{
    using namespace MessageCenter;
    using namespace ShootLoader;
    auto& events = Shoot_Event_Queue.events;
    auto& cmd = Shoot_Command_Topic;
    cmd.shoot_mode = ShootMode::ON;
    cmd.friction_mode = FrictionMode::ON;
    events.push_back({});
    if (argc > 1)
    {
        reject_init = true;
        assert(!Shoot_Init());
        for (int i = 0; i < 10; ++i) Shoot_Update();
        assert(!enabled && !ShootFriction::enabled && events.empty() && !Shoot_Feedback_Topic.enabled);
        return 0;
    }

    assert(Shoot_Init() && !enabled && !ShootFriction::enabled);
    Shoot_Update();
    assert(enabled && ShootFriction::enabled && events.empty() && !angle_mode);
    events.push_back({});
    Shoot_Update();
    assert(events.empty() && !angle_mode && target == 0);
    events.push_back({});
    events.push_back({ShootEventType::ShootTriple});
    const float step = kShootConfig.one_bullet_angle_rad;
    Shoot_Update();
    assert(events.size() == 1 && angle_mode && target == 1 + step);
    position = 2;
    Shoot_Update();
    assert(events.empty() && angle_mode && std::fabs(target - (1 + 4 * step)) < 1e-5f);
    fresh = false;
    cmd.shoot_mode = ShootMode::OFF;
    for (int i = 4; i < 10; ++i) Shoot_Update();
    assert(published == 1 && Shoot_Feedback_Topic.enabled && Shoot_Feedback_Topic.loader_angle_rad == 2);
    assert(angle_mode && ShootFriction::speed == kShootConfig.default_friction_speed_rad_s);

    fresh = true;
    cmd.shoot_mode = ShootMode::ON;
    cmd.friction_mode = FrictionMode::OFF;
    cmd.loader_mode = LoaderMode::BURST;
    events.push_back({});
    Shoot_Update();
    assert(!angle_mode && target == kShootConfig.default_rate_hz * step && ShootFriction::speed == 0);
    cmd.loader_mode = LoaderMode::REVERSE;
    Shoot_Update();
    assert(target == kShootConfig.reverse_speed_rad_s && events.size() == 1);
    cmd.loader_mode = LoaderMode::STOP;
    offline = true;
    Shoot_Update();
    assert(events.empty() && !angle_mode);
    offline = false;
    events.push_back({});
    Shoot_Update();
    assert(events.empty() && !angle_mode);
    events.push_back({});
    Shoot_Update();
    assert(angle_mode && target == position + step);

    reject_submit = reject_disable = true;
    events.push_back({});
    events.push_back({});
    Shoot_Update();
    assert(!enabled && !ShootFriction::enabled && events.empty());
    reject_submit = reject_disable = false;
    Shoot_Update();
    assert(!enabled && !ShootFriction::enabled);
    Shoot_Update();
    assert(enabled && !angle_mode && target == 0);
    Shoot_Update();
    ShootFriction::reject = true;
    Shoot_Update();
    assert(published == 2 && !Shoot_Feedback_Topic.enabled && !enabled && !ShootFriction::enabled);
    ShootFriction::reject = false;
    cmd.shoot_mode = ShootMode::OFF;
    events.push_back({});
    Shoot_Update();
    assert(events.empty() && !enabled && !ShootFriction::enabled);
}
