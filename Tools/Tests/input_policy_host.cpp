#include "input_policy.hpp"
#include "remote_input.hpp"
#include "RobotCmd.hpp"
#include "message_center.h"
#include "sbus.h"

#include <cassert>
#include <cmath>

static Struct_SBUS_Frame frame{};
static uint32_t now;
extern "C" uint64_t SYS_Timestamp_Get_Microsecond() { return uint64_t(now) * 1000; }
extern "C" bool SBUS_Init(UART_HandleTypeDef*) { return true; }
extern "C" bool SBUS_ReadLatest(Struct_SBUS_Frame* out) { *out = frame; return true; }

static void Tick(uint32_t ms, unsigned age = 0)
{
    now = ms;
    frame.timestamp_ms = ms - age;
    RemoteInput_Update();
    RobotCmd_Update();
}

int main()
{
    using namespace MessageCenter;
    LocalPublisher<ChassisCmd> chassis(Chassis_Command_Topic);
    LocalPublisher<GimbalCmd> gimbal(Gimbal_Command_Topic);
    LocalPublisher<ShootCmd> shoot(Shoot_Command_Topic);
    assert(RobotCmd_Init(gimbal.Bind(), chassis.Bind(), shoot.Bind(), true));
    assert(RemoteInput_Init());
    Tick(199);
    assert(!RobotCmd_InputArmed());
    Tick(200);
    assert(RobotCmd_InputArmed());
    for (uint32_t ms = 201; ms < 209; ++ms) Tick(ms);
    ChassisCmd c{};
    auto check_stopped = [&] {
        assert(!RobotCmd_InputArmed() && !RobotCmd_PushShootEvent({}));
        assert(Chassis_Command_Topic.Read(c) && c.mode == ChassisMode::ZERO_FORCE);
        assert(Shoot_Event_Queue.Size() == 0);
    };
    frame.channels[1] = frame.channels[6] = 784;
    Tick(210);
    assert(Chassis_Command_Topic.Read(c) && c.velocity_x_m_s == INPUT_MAX_TRANSLATION_M_S);
    assert(RobotCmd_PushShootEvent({}));
    frame.frame_lost = 1;
    Tick(410);
    assert(RobotCmd_InputArmed());
    Tick(411);
    check_stopped();
    frame = {};
    Tick(611);
    assert(RobotCmd_InputArmed());
    Tick(612, 51);
    check_stopped();
    frame = {};
    Tick(900);
    assert(RobotCmd_InputArmed());
    frame.channels[4] = -500;
    Tick(901);
    check_stopped();
    frame = {};
    Tick(1101);
    assert(RobotCmd_InputArmed());
    frame.failsafe = 1;
    Tick(1102);
    check_stopped();
}
