#pragma once

#if H7_RTOS_MONITOR
#include <cstdint>

extern "C" uint64_t SYS_Timestamp_Get_Microsecond(void);

// 每个计时对象只由所属任务更新。调试端只使用两端序号相同且为偶数的记录。
struct Struct_RtosTiming
{
    uint32_t sequence;
    uint32_t count;
    uint32_t target_us;
    uint32_t period_us;
    int32_t jitter_us;
    uint32_t max_jitter_us;
    uint32_t execution_us;
    uint32_t average_us;
    uint32_t max_us;
    uint32_t overruns;
    uint32_t last_overrun_ms;
    uint32_t last_start_us;
    uint64_t total_us;
    uint32_t sequence_end;
};

struct Struct_RtosTask
{
    Struct_RtosTiming timing;
    uint32_t id;
    uint32_t stack_bytes;
    uint32_t stack_free_bytes; // 历史最小余量，首次扫描前为 UINT32_MAX
    float cpu_percent;
};

struct Struct_RtosMonitor
{
    uint32_t sequence;
    uint32_t version;
    uint32_t uptime_ms;
    uint32_t heap_bytes;
    uint32_t heap_free_bytes;
    uint32_t heap_min_free_bytes;
    uint32_t task_count;
    float cpu_percent;
    Struct_RtosTask control, can_tx, tim_1ms, status, imu, usb, storage, idle, timer;
    uint32_t sequence_end;
};

extern "C" volatile Struct_RtosMonitor Debug_RTOS;
void RtosMonitor_Poll();
void RtosMonitor_Record(volatile Struct_RtosTiming &sample, uint32_t start_us, uint32_t target_us);

#define RTOS_BEGIN(name) const uint32_t rtos_start_##name = static_cast<uint32_t>(SYS_Timestamp_Get_Microsecond())
#define RTOS_END(name, target) RtosMonitor_Record(Debug_RTOS.name.timing, rtos_start_##name, target)
#define RTOS_APP_END(name) RtosMonitor_Record(Debug_RTOS_Apps.app_##name, rtos_start_app_##name, 0U)
#else
#define RTOS_BEGIN(name) ((void)0)
#define RTOS_END(name, target) ((void)0)
#define RTOS_APP_END(name) ((void)0)
#endif
