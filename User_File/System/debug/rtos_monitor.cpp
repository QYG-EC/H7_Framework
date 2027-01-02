#include "rtos_monitor.hpp"
#include "stm32h7xx.h"
#include "board_tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#if H7_BLACK_BOX
#include "BlackBox/BlackBox.hpp"
#endif

namespace
{
constexpr uint32_t TraceSize = 64;
struct Struct_RtosTrace
{
    uint32_t sequence;
    uint32_t time_us[TraceSize];
    uint32_t task_id[TraceSize];
    uint32_t sequence_end;
};
volatile uint32_t trace_index = TraceSize;

uint32_t Begin(volatile uint32_t &sequence, volatile uint32_t &end)
{
    const uint32_t next = sequence + 2U;
    sequence = next - 1U;
    end = next - 1U;
    __DMB();
    return next;
}

void Finish(volatile uint32_t &sequence, volatile uint32_t &end, uint32_t next)
{
    __DMB();
    end = next;
    __DMB();
    sequence = next;
}

uint32_t TaskId(const void *task)
{
    return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(task));
}
} // namespace

extern "C"
{
volatile Struct_RtosMonitor Debug_RTOS{};
volatile Struct_RtosTrace Debug_RTOS_Trace{};
}

// 每个采集窗口只记录 64 次调度，填满后冻结供探针读取。切换钩子不调用 RTOS。
extern "C" void RtosMonitor_Switch(const void *task)
{
    const uint32_t i = trace_index;
    if (i >= TraceSize) return;
    auto &trace = Debug_RTOS_Trace;
    trace.time_us[i] = SYS_Timestamp_Get_Microsecond();
    trace.task_id[i] = TaskId(task);
    if (i + 1U == TraceSize)
        Finish(trace.sequence, trace.sequence_end, trace.sequence + 1U);
    trace_index = i + 1U;
}

void RtosMonitor_Record(volatile Struct_RtosTiming &s, uint32_t start_us, uint32_t target_us)
{
    const uint64_t now = SYS_Timestamp_Get_Microsecond();
    const uint32_t elapsed = static_cast<uint32_t>(now) - start_us;
    const uint32_t next = Begin(s.sequence, s.sequence_end);
    if (s.count)
    {
        s.period_us = start_us - s.last_start_us;
        if (target_us)
        {
            s.jitter_us = static_cast<int32_t>(s.period_us - target_us);
            const uint32_t magnitude = s.period_us > target_us ? s.period_us - target_us : target_us - s.period_us;
            if (magnitude > s.max_jitter_us) s.max_jitter_us = magnitude;
        }
    }
    s.last_start_us = start_us;
    s.target_us = target_us;
    s.execution_us = elapsed;
    if (elapsed > s.max_us) s.max_us = elapsed;
    if (target_us && elapsed > target_us)
    {
        s.overruns = s.overruns + 1U;
        s.last_overrun_ms = now / 1000U;
    }
    const uint32_t count = s.count + 1U;
    s.count = count ? count : 1U;
    s.total_us = count ? s.total_us + elapsed : elapsed;
    s.average_us = s.total_us / s.count;
    Finish(s.sequence, s.sequence_end, next);
}

void RtosMonitor_Poll()
{
    // 只在 StatusTask 中执行。每 100 ms 扫描一个任务的栈，不挂起调度器遍历全部栈。
    static uint64_t previous_us;
    static unsigned stack_slot;
    const uint64_t now = SYS_Timestamp_Get_Microsecond();
    if (now - previous_us < 100000U) return;

    auto &data = Debug_RTOS;
    struct Slot
    {
        volatile Struct_RtosTask *out;
        osThreadId_t handle;
        uint32_t bytes;
    };
    Slot slots[] = {
        {&data.control, ControlTaskHandle, ControlTask_attributes.stack_size},
        {&data.can_tx, CanTxTaskHandle, CanTxTask_attributes.stack_size},
        {&data.tim_1ms, TIM_1ms_TaskHandle, TIM_1ms_Task_attributes.stack_size},
        {&data.status, StatusTaskHandle, StatusTask_attributes.stack_size},
        {&data.imu, BMI088TaskHandle, BMI088Task_attributes.stack_size},
        {&data.usb, TransportTaskHandle, TransportTask_attributes.stack_size},
        {&data.storage, StorageTaskHandle, StorageTask_attributes.stack_size},
        {&data.idle, xTaskGetIdleTaskHandle(), configMINIMAL_STACK_SIZE * sizeof(StackType_t)},
        {&data.timer, xTimerGetTimerDaemonTaskHandle(), configTIMER_TASK_STACK_DEPTH * sizeof(StackType_t)},
    };
    constexpr unsigned count = sizeof(slots) / sizeof(slots[0]);
    static uint64_t previous[count];
    uint64_t runtime[count]{};
    // 固定长度快照，避免 Cortex-M7 读取 64 位内核计数器时跨越任务切换。
    taskENTER_CRITICAL();
#if H7_BLACK_BOX
    // StorageTask 仅在进入 Error 后自删除。此处到栈扫描之间不阻塞，Idle 无法回收 TCB。
    if (BlackBox::GetState() == BlackBox::State::Error) slots[6].handle = nullptr;
#endif
    const uint64_t sample_us = SYS_Timestamp_Get_Microsecond();
    for (unsigned i = 0; i < count; ++i)
        if (slots[i].handle)
            runtime[i] = ulTaskGetRunTimeCounter(static_cast<TaskHandle_t>(slots[i].handle));
    if (trace_index == TraceSize)
    {
        Begin(Debug_RTOS_Trace.sequence, Debug_RTOS_Trace.sequence_end);
        trace_index = 0;
    }
    taskEXIT_CRITICAL();

    const uint32_t remaining = slots[stack_slot].handle ? osThreadGetStackSpace(slots[stack_slot].handle) : 0U;
    const uint32_t next = Begin(data.sequence, data.sequence_end);
    for (unsigned i = 0; i < count; ++i)
    {
        auto &out = *slots[i].out;
        out.id = TaskId(slots[i].handle);
        if (!slots[i].handle) continue;
        if (!previous_us) out.stack_free_bytes = UINT32_MAX;
        if (i == stack_slot) out.stack_free_bytes = remaining;
        out.stack_bytes = slots[i].bytes;
        const uint64_t delta = runtime[i] - previous[i];
        const uint64_t window = sample_us - previous_us;
        out.cpu_percent = delta >= window ? 100.0f : 100.0f * static_cast<float>(delta) / static_cast<float>(window);
        previous[i] = runtime[i];
    }
    stack_slot = (stack_slot + 1U) % count;
    previous_us = sample_us;
    data.cpu_percent = 100.0f - data.idle.cpu_percent;
    data.version = 1;
    data.uptime_ms = sample_us / 1000U;
    data.heap_bytes = configTOTAL_HEAP_SIZE;
    data.heap_free_bytes = xPortGetFreeHeapSize();
    data.heap_min_free_bytes = xPortGetMinimumEverFreeHeapSize();
    data.task_count = uxTaskGetNumberOfTasks();
    Finish(data.sequence, data.sequence_end, next);
}
