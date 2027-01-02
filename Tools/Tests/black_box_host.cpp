#include "BlackBox/BlackBox_Internal.hpp"
#include "Chassis.hpp"
#include "ChassisDrive.hpp"
#include "message_center.h"
#include "bsp_w25q64jv.h"

extern "C" void Storage_Task(void *);
using namespace BlackBox;
auto &nor = BSP_W25Q64JV;
uint64_t now_us = 0xffff0000ULL; // 跨过 32 位微秒回绕
extern "C" uint64_t SYS_Timestamp_Get_Microsecond() { return now_us; }

namespace ChassisDrive
{
uint8_t offline;
bool Init() { return true; }
void ResetControllers() {}
bool RequestEnabled(bool) { return true; }
bool Ready() { return true; }
uint8_t ReadMotion(float wheel[4], float steer[4])
{
    wheel[0] = 7.0f;
    steer[1] = 0.5f;
    return offline;
}
bool Submit(const float[4], const float[4]) { return true; }
}

struct Stop {};
void (*on_idle)();
int osDelay(unsigned)
{
    on_idle();
    return osOK;
}

void Run(void (*step)())
{
    state = State::Scanning;
    on_idle = step;
    try { Storage_Task(nullptr); }
    catch (Stop &) {}
}

void Feed(unsigned count)
{
    for (unsigned i = 0; i < count; ++i)
    {
        now_us += 1000;
        MessageCenter::Chassis_Command_Topic.Publish({1, 0, 0, ChassisMode::NO_FOLLOW});
        MessageCenter::INS_State_Topic.Publish({1, 2, 3, 4, 5, 6});
        Chassis_Update();
        Update();
    }
}

int main()
{
    memset(nor.data, 0xff, sizeof(nor.data));
    assert(Chassis_Init());
    Page page{};
    assert(ReadPage(0, page) == ReadResult::Unavailable && !Resume());
    Run([] {
        if (GetState() == State::Frozen) throw Stop{};
        if (!nor.writes) Feed(21);
        else
        {
            ChassisDrive::offline = 4;
            Feed(10);
            Mark(); // 不能覆盖首个故障或延长冻结时间
        }
    });
    assert(GetState() == State::Frozen && queue.Empty());
    assert(ReadPage(0, page) == ReadResult::Ok && page.session_start && page.count == 2);
    const auto &f = page.frames[1];
    assert(f.flags == (CommandFresh | MotionPresent | Submitted | InsFresh));
    assert(f.command[0] == 1 && f.wheel_rad_s[0] == 7 && f.steer_rad[1] == 0.5f);
    assert(f.wheel_target_rad_s[0] > 0 && f.gyro_rad_s[2] == 6);
    assert(ReadPage(1, page) == ReadResult::Ok && page.frames[0].offline_mask == 4);
    assert(page.count == 1 && page.frames[0].trigger == Trigger::MotorOffline);
    const auto trigger = page.frames[0].time_us;
    assert(ReadPage(nor.writes - 1, page) == ReadResult::Ok);
    assert(page.count == 2 && (page.frames[1].flags & Last));
    assert(page.frames[1].time_us - trigger == 5000000U);
    assert(ReadPage(PageCount, page) == ReadResult::Unavailable);

    // 触发后重启，保持冻结。即使末页损坏也能从前一页识别触发。
    nor.data[nor.writes * 256 - 1] ^= 1;
    assert(ReadPage(nor.writes - 1, page) == ReadResult::Corrupt);
    Run([] { assert(GetState() == State::Frozen); throw Stop{}; });
    assert(ReadPage(nor.writes, page) == ReadResult::Empty);
    nor.data[(nor.writes - 1) / 16 * 4096] ^= 1;
    Run([] { assert(GetState() == State::Frozen); throw Stop{}; });
    assert(Resume() && !Resume());
    Feed(700);
    assert(queue.Size() == 64 && queue.OverflowCount() > 0);
    Frame frame{};
    while (queue.Pop(frame)) assert(frame.trigger == Trigger::None);

    // 手动触发后只写入第一帧就断电，仍需在重启时冻结。
    const auto next_sector = (nor.writes + 15) / 16 * 16;
    Run([] {
        if (GetState() == State::Recording) throw Stop{};
        assert(Resume());
        Mark();
        Update();
    });
    Run([] { assert(GetState() == State::Frozen); throw Stop{}; });
    assert(ReadPage(next_sector, page) == ReadResult::Ok && page.session_start);
    assert(page.count == 1 && page.frames[0].trigger == Trigger::Manual);
    assert(Resume());

    // 跳过不属于黑匣子的扇区，跑满一圈后只回收最老的有效扇区。
    memset(nor.data, 0xff, sizeof(nor.data));
    nor.data[500] = 0x42;
    nor.writes = 0;
    Run([] {
        if (nor.erases) throw Stop{};
        for (int i = 0; i < 32; ++i) assert(queue.Push({}));
    });
    assert(nor.erases == 1 && nor.data[500] == 0x42 && nor.writes == PageCount);
    nor.torn = true;
    Run([] { assert(queue.Push({}) && queue.Push({})); });
    assert(GetState() == State::Error && ReadPage(32, page) == ReadResult::Corrupt);
    assert(ReadPage(16, page) == ReadResult::Ok && page.sequence == PageCount - 15 && page.dropped > 0);
    nor.torn = false;
    // 首个写入页断电，下一次启动不可在半页上继续编程。
    Run([] {
        if (nor.writes == PageCount + 2) throw Stop{};
        assert(queue.Push({}) && queue.Push({}));
    });
    assert(GetState() == State::Recording);
    nor.fail_read = true;
    Run([] { assert(false); });
    assert(GetState() == State::Error && ReadPage(16, page) == ReadResult::IoError);
}
