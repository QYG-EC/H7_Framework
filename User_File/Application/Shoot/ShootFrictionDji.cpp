#include "ShootDrive.hpp"
#include "ShootDji.hpp"

namespace ShootFriction
{
namespace
{
Class_DJIMotor left;
Class_DJIMotor right;
Class_DJIMotor_Group group;
} // namespace

bool Init()
{
    const auto left_binding = AppMotors::shoot_friction_left();
    const auto right_binding = AppMotors::shoot_friction_right();
    if (left_binding.dji_model != BoardDJIMotorModel::M3508 ||
        right_binding.dji_model != BoardDJIMotorModel::M3508)
    {
        return false;
    }

    Struct_DJIMotor_Init_Config config{};
    config.motor_type = Enum_DJIMotor_Type::M3508;
    config.gear_ratio = kShootConfig.friction_gear_ratio;
    config.close_loop = DJI_MOTOR_SPEED_LOOP;
    config.outer_loop = DJI_MOTOR_SPEED_LOOP;
    config.speed_pid = ShootDji::MakePID(kShootConfig.friction_speed_pid);
    config.hfdcan = left_binding.bus;
    config.can_id = left_binding.id;
    config.reverse = kShootConfig.friction_left_reverse;
    if (!left.Init(config))
    {
        return false;
    }
    config.hfdcan = right_binding.bus;
    config.can_id = right_binding.id;
    config.reverse = kShootConfig.friction_right_reverse;
    return right.Init(config) && group.Init(&left, &right);
}

Motion ReadMotion()
{
    const auto l = left.GetMotionSnapshot();
    const auto r = right.GetMotionSnapshot();
    return {l.output_speed, r.output_speed, l.online && r.online, l.ready && r.ready};
}

bool RequestEnabled(bool enabled)
{
    return group.RequestEnabled(enabled);
}

bool SubmitSpeed(float speed_rad_s)
{
    return ShootDji::Submit(group, speed_rad_s, speed_rad_s);
}
} // namespace ShootFriction
