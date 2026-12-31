#include "BuzzerMusic.h"
#include "BuzzerScore.hpp"
#include "Init.h"
#include "bsp_buzzer.h"
#include "sys_timestamp.h"
#include <cstddef>

extern volatile bool init_finished;

void BuzzerMusic_Update(void)
{
    using BuzzerMusic::score;
    constexpr size_t count = sizeof(score) / sizeof(score[0]);
    constexpr uint32_t max_duration_ms = 10000U;
    static size_t index = 0U;
    static uint32_t playback_ms = 0U;
    static uint32_t note_ms = 0U;
    static bool playing = false;
    static bool in_gap = false;

    if (index >= count || !init_finished) return;
    if (System_Init_GetState() == SYSTEM_INIT_FATAL ||
        (System_Init_GetFailureMask() & SYSTEM_INIT_FAILURE_BUZZER) != 0U)
    {
        if (playing) BSP_Buzzer.Set_Loudness(0.0f);
        index = count;
        return;
    }

    const uint32_t now = static_cast<uint32_t>(SYS_Timestamp_Get_Microsecond() / 1000U);
    if (!playing)
    {
        playback_ms = now;
        playing = true;
    }
    else
    {
        if (now - playback_ms >= max_duration_ms)
        {
            BSP_Buzzer.Set_Loudness(0.0f);
            index = count;
            return;
        }
        const auto &note = score[index];
        const uint32_t elapsed = now - note_ms;
        if (elapsed < note.sound_ms) return;
        if (!in_gap)
        {
            BSP_Buzzer.Set_Loudness(0.0f);
            in_gap = true;
        }
        if (elapsed < static_cast<uint32_t>(note.sound_ms) + note.gap_ms) return;
        if (++index >= count) return;
    }

    note_ms = now;
    in_gap = false;
    const float hz = score[index].frequency_hz;
    if (hz > 0.0f)
        BSP_Buzzer.Set_Sound(hz, 1.0f);
    else
        BSP_Buzzer.Set_Loudness(0.0f);
}
