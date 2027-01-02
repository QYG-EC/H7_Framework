#pragma once

#include <cstdint>

namespace BlackBox
{
enum class State : uint8_t { Scanning, Recording, Frozen, Error };
enum class ReadResult : uint8_t { Ok, Unavailable, Empty, Corrupt, IoError };
enum class Trigger : uint8_t { None, Manual, MotorOffline, CommandTimeout, OutputFailed, RemoteLost };
enum Flags : uint8_t
{
    CommandFresh = 1U, MotionPresent = 2U, Submitted = 4U, InsFresh = 8U,
    RemoteUsable = 16U, RemotePresent = 32U, Last = 64U
};

// BBX1 小端格式。各数组顺序为左前、右前、左后、右后。
struct Frame
{
    uint32_t time_us;
    uint8_t flags;
    uint8_t mode;
    uint8_t offline_mask;
    Trigger trigger;
    float command[3]; // vx, vy (m/s), wz (rad/s)
    float wheel_rad_s[4];
    float steer_rad[4];
    float wheel_target_rad_s[4];
    float steer_target_rad[4];
    float attitude_rad[3]; // yaw, pitch, roll
    float gyro_rad_s[3];   // x, y, z
    int16_t channels[6];   // CH1..5, CH15
};

struct Page
{
    uint32_t magic;
    uint32_t sequence;
    uint32_t dropped;
    Frame frames[2];
    uint8_t count;
    uint8_t session_start;
    uint16_t crc;
};
static_assert(sizeof(Frame) == 120 && sizeof(Page) == 256);
inline constexpr uint32_t PageCount = 32768U;

State GetState();
// 仅在 Control_Task 调用。首次触发后再录 5 秒，重复触发不延长。
void Mark(Trigger reason = Trigger::Manual);
// 冻结后由 Control_Task 显式恢复。不会立即擦除历史记录。
bool Resume();
// 只在 Frozen/Error 下从可等待的任务调用。物理页号，仅 Ok 时使用 page。
[[nodiscard]] ReadResult ReadPage(uint32_t index, Page &page);

// 控制任务内的采样入口。指针只在本周期 Update 前有效。
Frame *CurrentFrame();
void Update();
} // namespace BlackBox
