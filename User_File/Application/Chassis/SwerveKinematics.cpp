#include "ChassisKinematics.hpp"
#include "Chassis_Config.hpp"

#include <cmath>

namespace
{
float Wrap(float angle)
{
    return std::remainder(angle, 2.0f * kPiRad);
}

/** @brief 轮序 0..3 依次为左前 (+L,+W)、右前 (+L,-W)、左后 (-L,+W)、右后 (-L,-W)。 */
void WheelPosition(const ChassisConfig& config, unsigned index, float& x, float& y)
{
    x = index < 2U ? config.half_length_m : -config.half_length_m;
    y = index % 2U == 0U ? config.half_width_m : -config.half_width_m;
}

float Chassis_MaxWheelSpeed(const ChassisConfig& config)
{
    return (config.max_translation_m_s +
            config.max_rotation_rad_s * std::hypot(config.half_length_m, config.half_width_m)) /
           config.wheel_radius_m;
}
} // namespace

void Chassis_ProjectTranslation(const ChassisConfig& config, const ChassisVelocity& velocity,
                                const float steer_target[4], float wheel_target[4])
{
    for (unsigned i = 0U; i < 4U; ++i)
    {
        const float heading = steer_target[i] - config.steer_offset_rad[i];
        // 沿锁定轮向投影当前规划平移速度，避免减速过零时改写舵角。
        const float projected_speed = velocity.vx_m_s * std::cos(heading) +
                                      velocity.vy_m_s * std::sin(heading);
        wheel_target[i] = std::fabs(projected_speed) < config.stop_speed_m_s
                              ? 0.0f
                              : projected_speed / config.wheel_radius_m;
    }
}

/**
 * @brief 四舵轮运动学逆解：最短路径转向、cos³ 轮速补偿与四轮同比限速。
 */
void Chassis_CalculateTargets(const ChassisConfig& config, const ChassisVelocity& velocity,
                              bool rotating, const float current_angle_rad[4],
                              float wheel_target_rad_s[4], float steer_target_rad[4])
{
    float maximum = 0.0f;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        float x = 0.0f;
        float y = 0.0f;
        WheelPosition(config, i, x, y);
        const float vx = velocity.vx_m_s - velocity.wz_rad_s * y;
        const float vy = velocity.vy_m_s + velocity.wz_rad_s * x;
        const float speed = std::hypot(vx, vy);
        steer_target_rad[i] = current_angle_rad[i];
        wheel_target_rad_s[i] = 0.0f;
        if (speed < config.stop_speed_m_s)
        {
            continue;
        }

        float error = Wrap(std::atan2(vy, vx) + config.steer_offset_rad[i] - current_angle_rad[i]);
        float direction = 1.0f;
        if (std::fabs(error) > kPiRad / 2.0f)
        {
            error -= std::copysign(kPiRad, error);
            direction = -1.0f;
        }
        steer_target_rad[i] += error;

        const float compensation_error =
            !rotating && std::fabs(error) < config.compensation_deadband_rad ? 0.0f : error;
        const float cosine = std::fmax(0.0f, std::cos(compensation_error));
        wheel_target_rad_s[i] =
            (speed / config.wheel_radius_m) * direction * cosine * cosine * cosine;
        maximum = std::fmax(maximum, std::fabs(wheel_target_rad_s[i]));
    }

    const float limit = Chassis_MaxWheelSpeed(config);
    if (maximum > limit)
    {
        const float scale = limit / maximum;
        for (unsigned i = 0U; i < 4U; ++i)
        {
            wheel_target_rad_s[i] *= scale;
        }
    }
}

/**
 * @brief 四舵轮运动学正解估算车体速度，支持非正方形轮距/轴距布局。
 * @note 仅为轮速运动学估计，不是融合里程计；打滑和零位偏差会影响估计精度。
 */
ChassisVelocity Chassis_EstimateVelocity(const ChassisConfig& config,
                                         const float wheel_speed_rad_s[4],
                                         const float steer_angle_rad[4])
{
    ChassisVelocity velocity{};
    const float radius_squared = config.half_length_m * config.half_length_m +
                                 config.half_width_m * config.half_width_m;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        float x = 0.0f;
        float y = 0.0f;
        WheelPosition(config, i, x, y);
        const float heading = steer_angle_rad[i] - config.steer_offset_rad[i];
        const float speed = wheel_speed_rad_s[i] * config.wheel_radius_m;
        const float vx = speed * std::cos(heading);
        const float vy = speed * std::sin(heading);
        velocity.vx_m_s += vx * 0.25f;
        velocity.vy_m_s += vy * 0.25f;
        velocity.wz_rad_s += (-y * vx + x * vy) / (4.0f * radius_squared);
    }
    return velocity;
}
