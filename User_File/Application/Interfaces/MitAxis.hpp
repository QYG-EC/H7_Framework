#pragma once

#include "board_motors.h"
#include "dmmotor.h"
#include "robstride_motor.h"
#include <type_traits>

struct MitAxisSnapshot
{
    float position_rad;
    float velocity_rad_s;
    bool ready;
    bool fault;
};

// 达妙反馈 ID 独占，灵足节点可共用主机 ID。两种协议分别占用标准帧与扩展帧。
inline bool MitAxisConflict(const BoardMotorBinding& a, const BoardMotorBinding& b)
{
    return a.bus == b.bus && a.driver == b.driver &&
           (a.id == b.id || (a.driver == BoardMotorDriver::DMMotor && a.feedback_id == b.feedback_id));
}

// 每个角色仅实例化所选驱动，协议使能和离线保护仍由该驱动维护。
template<BoardMotorDriver Driver>
class MitAxis
{
    static constexpr bool dm = Driver == BoardMotorDriver::DMMotor;
    static_assert(dm || Driver == BoardMotorDriver::RobStrideMotor);
    std::conditional_t<dm, Class_DMMotor, Class_RobStride_Motor> motor;

  public:
    bool Init(const auto& config)
    {
        const auto& wire = config.wiring;
        if (wire.driver != Driver)
            return false;
        if constexpr (dm)
        {
            return wire.dm_mode == BoardDMMotorMode::MIT &&
                   motor.Init(wire.bus, wire.id, wire.feedback_id, Enum_DMMotor_Mode::MIT, config.reverse,
                              config.position_max, config.velocity_max, config.torque_max);
        }
        else
        {
            if (wire.feedback_id > 253U || config.rs_current_limit_a <= 0 || config.rs_torque_limit_nm <= 0 ||
                config.rs_timeout_ms == 0U)
                return false;
            const Struct_RobStride_Config rs{
                .hfdcan = wire.bus,
                .can_id = wire.id,
                .host_id = static_cast<uint8_t>(wire.feedback_id),
                .model = static_cast<Enum_RobStride_Model>(wire.robstride_model),
                .reverse = config.reverse,
                .position_max_rad = config.rs_position_max_rad,
            };
            return motor.Init(rs) &&
                   motor.ConfigureMotion(config.rs_current_limit_a, config.rs_torque_limit_nm, config.rs_timeout_ms);
        }
    }

    MitAxisSnapshot GetFeedbackSnapshot() const
    {
        const auto s = motor.GetFeedbackSnapshot();
        if constexpr (dm)
            return {s.feedback.position, s.feedback.velocity, s.ready, s.fault};
        else
            return {s.position_rad, s.velocity_rad_s,
                    s.ready && s.control_configured && s.mode == Enum_RobStride_Mode::MOTION,
                    s.faults != 0U || s.fault_code != 0U};
    }

    bool RequestEnabled(bool enabled) { return motor.RequestEnabled(enabled); }
    bool SetTorque(float torque_nm) { return motor.SetTorque(torque_nm); }

    bool SetMIT(float position_rad, float velocity_rad_s, float kp, float kd, float torque_nm)
    {
        if constexpr (dm)
            return motor.SetMIT(position_rad, velocity_rad_s, kp, kd, torque_nm);
        else
            return motor.SetMotion(position_rad, velocity_rad_s, kp, kd, torque_nm);
    }
};
