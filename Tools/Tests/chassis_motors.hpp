#pragma once

#include "dji_motor.h"
#include <cassert>

// Only the board-facing DJI calls are simulated. Chassis owns and drives both groups.
namespace TestMotors
{
bool enabled, reject;
uint8_t offline;
float wheel, steer;
float speeds[4]{1, 1, 1, 1};
float angles[4]{0.1f, 0.1f, 0.1f, 0.1f};
}

bool Class_DJIMotor::Init(const Struct_DJIMotor_Init_Config &config)
{
    assert(config.can_id >= 1 && config.can_id <= 4);
    slot = config.can_id - 1;
    group = config.motor_type == Enum_DJIMotor_Type::GM6020 ? 1 : 0;
    return true;
}

Struct_DJIMotor_Motion_Snapshot Class_DJIMotor::GetMotionSnapshot() const
{
    const bool online = !(TestMotors::offline & (1U << (4 * group + slot)));
    return {.output_total_angle = TestMotors::angles[slot], .output_speed = TestMotors::speeds[slot],
            .online = online, .requested_enabled = requested_enabled, .ready = online && requested_enabled};
}

bool Class_DJIMotor_Group::Init(Class_DJIMotor *a, Class_DJIMotor *b, Class_DJIMotor *c, Class_DJIMotor *d)
{
    motors[0] = a;
    motors[1] = b;
    motors[2] = c;
    motors[3] = d;
    for (unsigned i = 0; i < 4; ++i) assert(motors[i]->slot == i && motors[i]->group == a->group);
    return true;
}

bool Class_DJIMotor_Group::RequestEnabled(bool enabled)
{
    for (auto *motor : motors) motor->requested_enabled = enabled;
    TestMotors::enabled = enabled;
    return true;
}

bool Class_DJIMotor_Group::Control(float first, float, float, float)
{
    assert(motors[0]->requested_enabled);
    if (motors[0]->group == 0) TestMotors::wheel = first;
    else TestMotors::steer = first;
    return !TestMotors::reject;
}
