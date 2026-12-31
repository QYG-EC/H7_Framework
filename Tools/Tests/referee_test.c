#include "vtm_26.h"
#include "crc_ref.h"
#include "referee_daemon.h"
#include "referee_ui_sender.h"
#include <assert.h>
#include <string.h>

#define RM27 (H7_REFEREE_PROTOCOL == 2027)
_Static_assert(sizeof(radar_cmd_t) == (RM27 ? 13 : 8), "0x0121");
_Static_assert(sizeof(ground_robot_position_t) == 40 && sizeof(map_robot_data_t) == 48, "positions");
_Static_assert(sizeof(radar_enemy_position_t) == 24 && sizeof(radar_enemy_hp_t) == 12, "radar");
_Static_assert(sizeof(radar_enemy_projectile_t) == 10, "0x0A03");
_Static_assert(sizeof(radar_enemy_state_t) == (RM27 ? 12 : 8), "0x0A04");
_Static_assert(sizeof(radar_enemy_effect_t) == (RM27 ? 47 : 36), "0x0A05");
_Static_assert(sizeof(robot_custom_data_3_t) == (RM27 ? 60 : 30), "0x0311");
#if RM27
_Static_assert(offsetof(radar_enemy_effect_t, fortify_center_x) == 41, "0x0A05 fortify");
_Static_assert(offsetof(radar_cmd_t, armor_fortify_cmd) == 8, "0x0121 fortify");
#endif

static UART_HandleTypeDef judge, video;
static UART_Callback judge_rx, video_rx;
static unsigned tick, judge_feeds, video_feeds;
uint32_t HAL_GetTick(void) { return tick; }
void UART_Init(UART_HandleTypeDef *uart, UART_Callback rx)
{
    if (uart == &judge) judge_rx = rx;
    else video_rx = rx;
}
bool RefereeDaemonRegister(void) { return true; }
bool VTMDaemonRegister(void) { return true; }
void RefereeDaemonFeed(void) { ++judge_feeds; }
void VTMDaemonFeed(void) { ++video_feeds; }
bool RefereeDaemonIsOnline(void) { return judge_feeds != 0; }
bool VTMDaemonIsOnline(void) { return video_feeds != 0; }

uint8_t UART_Transmit_Data(UART_HandleTypeDef *uart, uint8_t *frame, uint16_t size)
{
    assert(uart == &judge && size == 17 && Verify_CRC8_Check_Sum(frame, 5));
    assert(Verify_CRC16_Check_Sum(frame, size));
    const uint8_t expected[] = {1, 3, 0, 1, 103, 0, 103, 1, 1, 2};
    assert(memcmp(frame + 5, expected, sizeof(expected)) == 0);
    return HAL_OK;
}

static uint8_t frame[80];
static uint16_t packet(uint16_t cmd, uint8_t length, const uint8_t *data)
{
    frame[0] = 0xA5;
    frame[1] = length;
    frame[2] = 0;
    frame[3] = 42;
    Append_CRC8_Check_Sum(frame, 5);
    frame[5] = cmd;
    frame[6] = cmd >> 8;
    memcpy(frame + 7, data, length);
    Append_CRC16_Check_Sum(frame, length + 9);
    return length + 9;
}

static void test_judge(void)
{
    judge.hdmatx = &judge;
    judge.Init = (UART_InitTypeDef){1000000, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE};
    assert(!RefereeInit(&judge) && !RefereeIsEnabled() && !judge_rx);
    assert(judge.Init.BaudRate == 1000000);
    judge.Init.BaudRate = 115200;
    referee_info_t *info = RefereeInit(&judge);
    assert(info && judge_rx && judge.Init.BaudRate == 115200);
    uint8_t data[24] = {103, [8] = 0x34, [9] = 0x12, [12] = 5};
#if RM27
    data[12] = 0;
    data[14] = 0xF0;
    data[15] = 0x41; // 30.0f little endian
    data[16] = 5;
#endif
    tick = 10;
    uint16_t len = packet(0x0201, RM27 ? 17 : 13, data);
    judge_rx(frame, 6);
    assert(!judge_feeds);
    judge_rx(frame + 6, len - 6);
    assert(judge_feeds == 1 && info->GameRobotState.power_management_shooter_output);
    assert(!info->GameRobotState.power_management_chassis_output);
#if RM27
    assert(info->GameRobotState.bullet_speed_limit == 30.0f);
#endif
    tick = 20;
    frame[len - 1] ^= 1;
    judge_rx(frame, len);
    data[0] = 3;
    judge_rx(frame, packet(0x0201, RM27 ? 13 : 17, data));
    uint16_t id;
    referee_ui_snapshot_t ui;
    assert(judge_feeds == 1 && RefereeReadUIRobotId(&id) && id == 103);
    assert(RefereeReadUISnapshot(&ui) && ui.status_ms == 10 && ui.barrel_heat_limit == 0x1234);
    assert(RefereeUITryDeleteLayer(id, 2));
    for (unsigned i = 0; i < sizeof(data); ++i) data[i] = i + 1;
    const uint16_t sizes[][3] = {
        {0x0003, 16, 24}, {0x0101, 4, 8}, {0x0204, 8, 7}, {0x0206, 1, 7},
        {0x0209, 5, 6}, {0x020D, 6, 14}, {0x020E, 1, 8},
    };
    for (unsigned i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i)
    {
        judge_rx(frame, packet(sizes[i][0], sizes[i][RM27 ? 1 : 2], data));
        assert(judge_feeds == i + 1);
        judge_rx(frame, packet(sizes[i][0], sizes[i][RM27 ? 2 : 1], data));
        assert(judge_feeds == i + 2 && info->CmdID == sizes[i][0]);
    }
#if RM27
    assert(info->GameRobotHP.enemy_control_degree == 0x1817 && info->EventData.event_data_2 == 0x08070605);
    assert(info->RobotHurt.hit_sequence == 0x0302 && info->RobotHurt.hit_position_y == 0x0706);
    assert(info->RFIDStatus.rfid_status_2 == 0x0605 && info->RadarInfo.fortify_radius == 0x0807);
    assert(info->SentryInfo.sentry_info_3 == 0x0E0D0C0B0A090807ULL);
    judge_rx(frame, packet(0x0303, 12, data));
    assert(info->MapCommand.cmd_source == 0x0C0B);
#else
    assert(info->BuffMusk.remaining_energy == 8 && info->RFIDStatus.rfid_status_2 == 5);
#endif
    tick = 510;
    assert(!RefereeReadUIRobotId(&id));
}

static void test_video(void)
{
#ifndef H7_VTM_TYPE_NEW
#define H7_VTM_TYPE_NEW RM27
#endif
    video.Init = (UART_InitTypeDef){100000, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE};
    assert(!VTMInit(&video) && !VTMIsEnabled() && !video_rx);
    assert(video.Init.BaudRate == 100000);
    video.Init.BaudRate = H7_VTM_TYPE_NEW ? 921600 : 115200;
    vtm_info_t *vtm = VTMInit(&video);
    assert(vtm && video_rx);

    // 21-byte new-VTM RC frame (0xA9 0x53): accepted only when H7_VTM_TYPE_NEW == 1.
    uint8_t rc_frame[21] = {0xA9, 0x53, 0x11, 0x22, 0x33};
    Append_CRC16_Check_Sum(rc_frame, sizeof(rc_frame));
    video_rx(rc_frame, sizeof(rc_frame));
    assert(video_feeds == (H7_VTM_TYPE_NEW ? 1U : 0U));
    const unsigned feeds_after_rc = video_feeds;

    uint8_t data[61] = {[8] = 7, [59] = 99};
    Struct_VTM_Keyboard_Snapshot keys;
#if RM27
    Struct_VTM_Custom_Snapshot custom;
    uint16_t len = packet(0x0311, 60, data);
    video_rx(frame, 8);
    assert(!VTMReadCustomSnapshot(&custom));
    video_rx(frame + 8, len - 8);
    assert(!VTMReadKeyboardSnapshot(&keys));
    frame[len - 1] ^= 1;
    video_rx(frame, len);
    video_rx(frame, packet(0x0311, 30, data));
    video_rx(frame, packet(0x0311, 61, data));
    assert(video_feeds == feeds_after_rc + 1U && VTMReadCustomSnapshot(&custom));
    assert(custom.payload.data[59] == 99 && custom.frame_sequence == 42 && custom.received_ms == tick);
#endif
    video_rx(frame, packet(0x0304, 12, data));
    assert(VTMReadKeyboardSnapshot(&keys) && keys.keyboard == 7);
    assert(video_feeds > feeds_after_rc);
}

int main(void)
{
    test_judge();
    test_video();
    return 0;
}
