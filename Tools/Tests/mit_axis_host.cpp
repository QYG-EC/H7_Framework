#include "Gimbal_Config.hpp"
#include "Interfaces/MitAxis.hpp"
#include "sys_timestamp.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <map>

int main()
{
    static MitAxis<BoardMotorDriver::RobStrideMotor> axis;
    Struct_Gimbal_Motor_Config config{};
    config.wiring = {.bus = &bus, .id = 3, .feedback_id = 0xFD, .driver = BoardMotorDriver::RobStrideMotor,
                     .robstride_model = BoardRobStrideModel::RS02};
    auto second = config.wiring;
    assert(MitAxisConflict(config.wiring, second));
    second.id = 4;
    assert(!MitAxisConflict(config.wiring, second));
    second.driver = BoardMotorDriver::DMMotor;
    assert(!MitAxisConflict(config.wiring, second));
    auto dm = second;
    dm.id = 5;
    assert(MitAxisConflict(dm, second));
    config.reverse = true;
    config.rs_position_max_rad = 12.5f;
    config.rs_current_limit_a = 1;
    config.rs_torque_limit_nm = 0.5f;
    assert(!axis.Init(config)); // An unset timeout must not register a device.
    config.rs_timeout_ms = 20;
    assert(axis.Init(config));
    assert(sent.empty() && !axis.RequestEnabled(true));
    assert(!axis.SetTorque(0.2f));

    // Simulate status, mode and parameter readbacks. Withhold timeout confirmation first.
    uint8_t data[8] = {0xC0, 0, 0x80, 0};
    std::map<unsigned, uint32_t> params;
    for (unsigned step = 0; step < 25; ++step)
    {
        receive(&bus, 0x020003FD, data, 8, owner);
        now += 10000;
        Class_RobStride_Motor::ServiceAll();
        for (auto frame : sent)
        {
            const unsigned type = frame.id >> 24;
            assert(type != 1 && type != 3);
            const unsigned index = frame.data[0] | (frame.data[1] << 8);
            if (type == 18)
                std::memcpy(&params[index], frame.data + 4, 4);
            if (type == 17 && params.contains(index) && (index != 0x7028 || step >= 20))
            {
                std::memcpy(frame.data + 4, &params[index], 4);
                receive(&bus, 0x110003FD, frame.data, 8, owner);
            }
        }
        sent.clear();
        if (step < 20)
            assert(!axis.RequestEnabled(true));
    }
    assert(params.at(0x7028) == 400);
    assert(axis.RequestEnabled(true));
    assert(!axis.GetFeedbackSnapshot().ready);
    receive(&bus, 0x028003FD, data, 8, owner);
    const auto snapshot = axis.GetFeedbackSnapshot();
    assert(snapshot.ready && !snapshot.fault);
    assert(std::fabs(snapshot.position_rad + 6.25f) < 0.001f);
    assert(axis.SetMIT(0.2f, 0, 1, 0, 0) && sent.back().id >> 24 == 1);
    assert(axis.SetTorque(0.1f));
    receive(&bus, 0x028103FD, data, 8, owner);
    assert(axis.GetFeedbackSnapshot().fault && !axis.GetFeedbackSnapshot().ready);
    assert(!axis.SetTorque(0.1f));
    assert(axis.RequestEnabled(false));
    assert(sent.back().id >> 24 == 4);
}
