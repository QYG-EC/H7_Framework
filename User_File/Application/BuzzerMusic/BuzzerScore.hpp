#pragma once

#include <stdint.h>

namespace BuzzerMusic
{
struct Struct_Score_Note
{
    float frequency_hz;
    uint16_t sound_ms;
    uint16_t gap_ms;
};

// 曲谱来源：NCUROBOT (C) 2022，Buzzer-YOU/BSP/buzzer.c 的 gala_you()。
// GALA《Young For You》，保留 Note() 的原始音高及 Long * 200 ms 时值。
constexpr Struct_Score_Note score[] = {
    {494.0f, 200U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
    {494.0f, 400U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
    {494.0f, 400U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
    {587.0f, 400U, 0U}, // note_5D
    {392.0f, 200U, 0U}, // note_G
    {523.0f, 200U, 0U}, // note_5C
    {523.0f, 200U, 0U}, // note_5C
    {392.0f, 200U, 0U}, // note_G
    {494.0f, 200U, 0U}, // note_5B
    {523.0f, 200U, 0U}, // note_5C
    {494.0f, 200U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
    {494.0f, 400U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
    {494.0f, 400U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
    {587.0f, 400U, 0U}, // note_5D
    {392.0f, 200U, 0U}, // note_G
    {523.0f, 200U, 0U}, // note_5C
    {523.0f, 200U, 0U}, // note_5C
    {392.0f, 200U, 0U}, // note_G
    {494.0f, 200U, 0U}, // note_5B
    {523.0f, 200U, 0U}, // note_5C
    {494.0f, 200U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
    {494.0f, 400U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
    {494.0f, 400U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
    {587.0f, 400U, 0U}, // note_5D
    {392.0f, 200U, 0U}, // note_G
    {523.0f, 200U, 0U}, // note_5C
    {523.0f, 200U, 0U}, // note_5C
    {392.0f, 200U, 0U}, // note_G
    {494.0f, 200U, 0U}, // note_5B
    {523.0f, 200U, 0U}, // note_5C
    {494.0f, 200U, 0U}, // note_5B
    {392.0f, 200U, 0U}, // note_G
};
} // namespace BuzzerMusic
