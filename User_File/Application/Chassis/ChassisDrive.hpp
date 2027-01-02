#pragma once

#include <cstdint>

namespace ChassisDrive
{
bool Init();
void ResetControllers();
bool RequestEnabled(bool enabled);
bool Ready();
// 离线位图低四位为行走，高四位为舵向；各组依次为左前、右前、左后、右后。
uint8_t ReadMotion(float wheel_speed_rad_s[4], float steer_angle_rad[4]);
bool Submit(const float wheel_target_rad_s[4], const float steer_target_rad[4]);
} // namespace ChassisDrive
