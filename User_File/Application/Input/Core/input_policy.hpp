#pragma once

#include "input_state.hpp"
#include <optional>

// 通道已减去中点，索引 0 对应 CH1。引用只在本次映射调用期间有效。
struct RemoteControls
{
    const int16_t (&channels)[16];
#if H7_REMOTE_WFLY
    float left_x;
    float left_y;
    float knob_up_left;
    float knob_down_left;
#endif
};

struct InputMapping
{
    ChassisCmd chassis{};
    GimbalCmd gimbal{};
    ShootCmd shoot{};
    InputPermissions permissions{};
    std::optional<InputSource> source; // 留空沿用已有选源及视觉开关。
    bool vision_enabled = false;
    bool stop = false; // 额外停机条件，不能解除框架互锁。
};

// 仅在健康且已解锁时调用。策略只计算目标和许可，时间戳、校验与发布由框架负责。
InputMapping InputPolicy_Map(const RemoteControls& controls);
