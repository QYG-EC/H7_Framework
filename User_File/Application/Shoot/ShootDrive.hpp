#pragma once

// 反馈和目标均为输出轴物理量。提交成功仅表示驱动接受，不代表机构到位。
namespace ShootFriction
{
struct Motion
{
    float left_speed_rad_s;
    float right_speed_rad_s;
    bool online;
    bool ready;
};

bool Init();
Motion ReadMotion();
bool RequestEnabled(bool enabled);
bool SubmitSpeed(float speed_rad_s);
} // namespace ShootFriction

namespace ShootLoader
{
struct Motion
{
    float angle_rad; // 累计角
    float speed_rad_s;
    bool online;
    bool ready;
};

bool Init();
Motion ReadMotion();
bool RequestEnabled(bool enabled);
bool SubmitSpeed(float speed_rad_s);
bool SubmitAngle(float angle_rad);
} // namespace ShootLoader
