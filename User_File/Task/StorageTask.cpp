/**
 * @file StorageTask.cpp
 * @brief 黑匣子唯一写入者。所有擦写、读回校验和等待都在低优先级任务执行。
 */
#include "BlackBox/BlackBox_Internal.hpp"
#include "bsp_w25q64jv.h"
#include "rtos_monitor.hpp"
extern "C"
{
#include "crc16.h"
}
#include <cstddef>
#include <cstring>

namespace BlackBox
{
namespace
{
constexpr uint32_t Magic = 0x31584242U; // BBX1
constexpr uint32_t SectorPages = W25Q64JV_SECTOR_SIZE / sizeof(Page);
static_assert(sizeof(Page) == W25Q64JV_PAGE_SIZE && PageCount * sizeof(Page) == W25Q64JV_FLASH_SIZE);
auto &flash = BSP_W25Q64JV;

uint16_t Checksum(const Page &page)
{
    return crc_16(reinterpret_cast<const uint8_t *>(&page), offsetof(Page, crc));
}

bool Valid(const Page &page)
{
    return page.magic == Magic && (page.count == 1 || page.count == 2) && page.crc == Checksum(page);
}

bool Read(uint32_t index, Page &page)
{
    return flash.Read_Data(&page, index * sizeof(Page), sizeof(Page));
}

bool Blank(const Page &page)
{
    const auto *bytes = reinterpret_cast<const uint8_t *>(&page);
    for (size_t i = 0; i < sizeof(Page); ++i)
        if (bytes[i] != 0xffU) return false;
    return true;
}

bool WaitReady(uint32_t errors)
{
    const uint32_t start = osKernelGetTickCount();
    while (!flash.Is_Ready())
    {
        if (osKernelGetTickCount() - start >= osKernelGetTickFreq() || osDelay(1U) != osOK)
            return false;
    }
    return flash.Get_Auto_Polling_Error_Count() == errors;
}

struct Journal
{
    uint32_t index = 0;
    uint32_t sequence = 0;
    bool session_start = true;

    // 每次重启从下一扇区开始，绝不重写可能只编程了一半的尾页。
    bool Scan(bool &frozen)
    {
        Page page{};
        uint32_t latest = 0;
        bool found = false;
        auto consider = [&](uint32_t i) {
            if (Valid(page) && (!found || static_cast<int32_t>(page.sequence - sequence) > 0))
            {
                found = true;
                latest = i;
                sequence = page.sequence;
                frozen = page.frames[page.count - 1].trigger != Trigger::None;
            }
        };
        for (uint32_t i = 0; i < PageCount; i += SectorPages)
        {
            if (!Read(i, page)) return false;
            if (Valid(page))
            {
                consider(i);
            }
            else if (!Blank(page))
            {
                // 首页损坏也不能漏掉本扇区中已落盘的触发标记。
                for (uint32_t j = i + 1; j < i + SectorPages; ++j)
                {
                    if (!Read(j, page)) return false;
                    consider(j);
                }
            }
        }
        if (found)
        {
            const uint32_t sector = latest / SectorPages * SectorPages;
            for (uint32_t i = sector + 1; i < sector + SectorPages; ++i)
            {
                if (!Read(i, page)) return false;
                consider(i);
            }
            index = (sector + SectorPages) % PageCount;
        }
        return true;
    }

    // 仅回收由有效 BBX1 页和空页组成的扇区。跳过未知数据和半写页，保留上一扇区。
    bool PrepareSector()
    {
        Page page{};
        for (uint32_t n = 0; n < PageCount / SectorPages - 1; ++n)
        {
            bool owned = false;
            bool skip = false;
            for (uint32_t i = 0; i < SectorPages; ++i)
            {
                if (!Read(index + i, page)) return false;
                if (Blank(page)) continue;
                if ((!owned && i != 0) || !Valid(page))
                {
                    skip = true;
                    break;
                }
                owned = true;
            }
            if (skip)
            {
                index = (index + SectorPages) % PageCount;
                continue;
            }
            if (!owned) return true;

            const auto errors = flash.Get_Auto_Polling_Error_Count();
            if (!flash.Set_Write_Enable() || !WaitReady(errors) ||
                !flash.Set_Sector_Erased(index * sizeof(Page)) || !WaitReady(errors))
                return false;
            for (uint32_t i = 0; i < SectorPages; ++i)
                if (!Read(index + i, page) || !Blank(page)) return false;
            return true;
        }
        return false;
    }

    bool Append(Page &page)
    {
        if (index % SectorPages == 0 && !PrepareSector()) return false;
        page.magic = Magic;
        page.sequence = sequence + 1U;
        page.session_start = session_start;
        page.dropped = queue.OverflowCount();
        page.crc = Checksum(page);
        Page check{};
        if (!flash.Write_Data(&page, index * sizeof(Page), sizeof(Page)) ||
            !Read(index, check) || std::memcmp(&page, &check, sizeof(Page)) != 0)
            return false;

        sequence = page.sequence;
        session_start = (page.frames[page.count - 1].flags & Last) != 0;
        index = (index + 1) % PageCount;
        if (session_start)
            index = ((index + SectorPages - 1) / SectorPages * SectorPages) % PageCount;
        return true;
    }
};
} // namespace

ReadResult ReadPage(uint32_t index, Page &page)
{
    if (index >= PageCount || access.test_and_set()) return ReadResult::Unavailable;
    const State current = GetState();
    ReadResult result = ReadResult::Unavailable;
    if (current == State::Frozen || current == State::Error)
    {
        if (!Read(index, page)) result = ReadResult::IoError;
        else if (Blank(page)) result = ReadResult::Empty;
        else result = Valid(page) ? ReadResult::Ok : ReadResult::Corrupt;
    }
    access.clear();
    return result;
}

extern "C" void Storage_Task(void *argument)
{
    (void)argument;
    Journal journal;
    bool frozen = false;
    if (!journal.Scan(frozen))
    {
        state = State::Error;
        osThreadExit();
        return;
    }
    state = frozen ? State::Frozen : State::Recording;
    Page page{};
    bool triggered = false;
    for (;;)
    {
        if (GetState() != State::Recording || !queue.Pop(page.frames[page.count]))
        {
            osDelay(2U);
            continue;
        }
        const auto &sample = page.frames[page.count++];
        const bool last = (sample.flags & Last) != 0;
        // 首次触发不等下一帧凑满页，缩短断电可能丢失触发原因的窗口。
        const bool first_trigger = !triggered && sample.trigger != Trigger::None;
        triggered = !last && sample.trigger != Trigger::None;
        if (page.count == 2 || first_trigger || last)
        {
            RTOS_BEGIN(storage);
            const bool ok = journal.Append(page);
            RTOS_END(storage, 0U);
            if (!ok)
            {
                state = State::Error;
                osThreadExit();
                return;
            }
            page = {};
            if (last) state = State::Frozen;
        }
    }
}
} // namespace BlackBox
