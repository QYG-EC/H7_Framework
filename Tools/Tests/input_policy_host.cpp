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

#if TEST_CUSTOM_POLICY
InputMapping InputPolicy_Map(const RemoteControls& controls)
{
    InputMapping mapping{};
    mapping.source = controls.channels[5] ? InputSource::Keyboard : InputSource::Remote;
    mapping.vision_enabled = true;
    mapping.permissions.chassis = controls.channels[6] == 0;
    mapping.permissions.gimbal = controls.channels[7] == 0;
    mapping.permissions.shoot = controls.channels[8] == 0;
    mapping.stop = controls.channels[9] != 0;
    mapping.chassis = {controls.channels[10] ? NAN : 0.25f, 0, 0, ChassisMode::NO_FOLLOW};
    mapping.gimbal.mode = GimbalMode::LOCK;
    mapping.shoot.shoot_mode = ShootMode::ON;
    return mapping;
}
#endif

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
#if TEST_CUSTOM_POLICY
    Tick(210);
    assert(Chassis_Command_Topic.Read(c) && c.velocity_x_m_s == 0.25f);
    assert(RobotCmd_PushShootEvent({}));
    frame.channels[6] = frame.channels[8] = 1;
    Tick(211);
    assert(RobotCmd_InputArmed() && !RobotCmd_PushShootEvent({}) && Shoot_Event_Queue.Size() == 0);
    assert(Chassis_Command_Topic.Read(c) && c.mode == ChassisMode::ZERO_FORCE);
    ShootCmd s{};
    assert(Shoot_Command_Topic.Read(s) && s.shoot_mode == ShootMode::OFF);
    frame.channels[5] = 1;
    ControlInput keyboard{};
    keyboard.valid = true;
    keyboard.received_ms = 211;
    keyboard.chassis = {0.3f, 0, 0, ChassisMode::NO_FOLLOW};
    keyboard.gimbal.mode = GimbalMode::LOCK;
    InputState_SubmitKeyboard(keyboard);
    Tick(212); // A packet from before selection must not arm the new source.
    check_stopped();
    keyboard.received_ms = 213;
    InputState_SubmitKeyboard(keyboard);
    InputState_SubmitVision({0.2f, 0.1f, 213, true});
    Tick(213);
    GimbalCmd g{};
    assert(RobotCmd_InputArmed() && Gimbal_Command_Topic.Read(g) && g.mode == GimbalMode::IMU);
    frame.channels[7] = 1;
    frame.channels[6] = 0;
    Tick(214);
    assert(Gimbal_Command_Topic.Read(g) && g.mode == GimbalMode::DISABLED);
    assert(Chassis_Command_Topic.Read(c) && c.velocity_x_m_s == 0.3f);
    frame.channels[9] = 1;
    Tick(215);
    check_stopped();
    frame = {};
    Tick(414);
    check_stopped();
    Tick(415);
    assert(RobotCmd_InputArmed());
    frame.channels[10] = 1;
    Tick(416);
    check_stopped();
#else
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
#endif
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
