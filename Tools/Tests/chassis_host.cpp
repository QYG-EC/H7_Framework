#include "Chassis.hpp"
#include "Chassis_Config.hpp"
#include "ChassisDrive.hpp"
#include "ChassisKinematics.hpp"
#include "message_center.h"
#include <cassert>
#include <cmath>

namespace ChassisDrive
{
bool enabled, reject;
uint8_t offline;
float wheel, steer;

bool Init() { return true; }
void ResetControllers() {}
bool RequestEnabled(bool request) { enabled = request; return true; }
bool Ready() { return enabled; }
uint8_t ReadMotion(float speed[4], float angle[4])
{
    for (unsigned i = 0; i < 4; ++i)
    {
        speed[i] = 1.0f;
        angle[i] = 0.1f;
    }
    return offline;
}
bool Submit(const float wheels[4], const float angles[4])
{
    assert(enabled);
    wheel = wheels[0];
    steer = angles[0];
    return !reject;
}
} // namespace ChassisDrive

int main()
{
    using namespace ChassisDrive;
    auto& input = MessageCenter::Chassis_Command_Topic;
    input.command = {1, 0, 0, ChassisMode::NO_FOLLOW};
    assert(Chassis_Init() && !enabled);
    Chassis_Update();
    assert(enabled && wheel == 0 && steer == 0.1f);
    for (int i = 1; i < 10; ++i) Chassis_Update();
    assert(wheel > 0 && MessageCenter::Chassis_Feedback_Topic.enabled);
    input.command.velocity_x_m_s = 0;
    const float previous = steer;
    Chassis_Update();
    assert(steer == previous && wheel > 0);
    reject = true;
    Chassis_Update();
    assert(!enabled);
    reject = false;
    input.command.velocity_x_m_s = 1;
    Chassis_Update();
    assert(enabled && wheel == 0 && steer == 0.1f);
    offline = 0x40;
    for (int i = 0; i < 10; ++i) Chassis_Update();
    assert(!enabled && !MessageCenter::Chassis_Feedback_Topic.online);
    offline = 0;
    Chassis_Update();
    assert(enabled && wheel == 0);
    input.fresh = false;
    Chassis_Update();
    assert(!enabled);

    // A rectangular footprint with all four wheels tangent to a pure rotation.
    ChassisConfig config{};
    config.half_length_m = 0.3f;
    config.half_width_m = 0.2f;
    float heading[4]{}, speed[4]{}, angle[4]{};
    for (unsigned i = 0; i < 4; ++i)
        heading[i] = std::atan2(i < 2 ? 0.3f : -0.3f, i % 2 ? 0.2f : -0.2f);
    Chassis_CalculateTargets(config, {0, 0, 2}, true, heading, speed, angle);
    const auto v = Chassis_EstimateVelocity(config, speed, angle);
    assert(std::fabs(v.vx_m_s) < 1e-5f && std::fabs(v.vy_m_s) < 1e-5f);
    assert(std::fabs(v.wz_rad_s - 2) < 1e-5f);
}
