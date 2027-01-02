#include "ShootDrive.hpp"
#include "ShootDji.hpp"

namespace ShootLoader
{
namespace
{
Class_DJIMotor loader;
Class_DJIMotor_Group group;
} // namespace

bool Init()
{
    const auto binding = AppMotors::shoot_loader();
    Struct_DJIMotor_Init_Config config{};
    switch (binding.dji_model)
    {
    case BoardDJIMotorModel::M2006:
        config.motor_type = Enum_DJIMotor_Type::M2006;
        break;
    case BoardDJIMotorModel::M3508:
        config.motor_type = Enum_DJIMotor_Type::M3508;
        break;
    default:
        return false;
    }
    config.hfdcan = binding.bus;
    config.can_id = binding.id;
    config.reverse = kShootConfig.loader_reverse;
    config.gear_ratio = kShootConfig.loader_gear_ratio;
    config.close_loop = DJI_MOTOR_CURRENT_LOOP | DJI_MOTOR_SPEED_LOOP | DJI_MOTOR_ANGLE_LOOP;
    config.outer_loop = DJI_MOTOR_SPEED_LOOP;
    config.current_pid = ShootDji::MakePID(kShootConfig.loader_current_pid);
    config.speed_pid = ShootDji::MakePID(kShootConfig.loader_speed_pid);
    config.angle_pid = ShootDji::MakePID(kShootConfig.loader_angle_pid);
    return loader.Init(config) && group.Init(&loader);
}

Motion ReadMotion()
{
    const auto motion = loader.GetMotionSnapshot();
    return {motion.output_total_angle, motion.output_speed, motion.online, motion.ready};
}

bool RequestEnabled(bool enabled)
{
    return group.RequestEnabled(enabled);
}

bool SubmitSpeed(float speed_rad_s)
{
    loader.Set_Outer_Loop(DJI_MOTOR_SPEED_LOOP);
    return ShootDji::Submit(group, speed_rad_s);
}

bool SubmitAngle(float angle_rad)
{
    loader.Set_Outer_Loop(DJI_MOTOR_ANGLE_LOOP);
    return ShootDji::Submit(group, angle_rad);
}
} // namespace ShootLoader
