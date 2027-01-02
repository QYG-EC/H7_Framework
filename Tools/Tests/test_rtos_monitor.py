"""Host simulation of the scheduler callbacks and microsecond clock."""
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path


class RtosMonitorTest(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "g++ required")
    def test_measurement_and_snapshot(self):
        debug = Path(__file__).resolve().parents[2] / "User_File/System/debug"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for header in ["stm32h7xx.h", "board_tasks.h", "FreeRTOS.h", "task.h", "timers.h"]:
                (root / header).touch()
            source = root / "test.cpp"
            source.write_text("""
#include <cassert>
#include <cstdint>
using osThreadId_t = void *;
using TaskHandle_t = void *;
using StackType_t = uint32_t;
constexpr unsigned configTOTAL_HEAP_SIZE=65536, configMINIMAL_STACK_SIZE=128, configTIMER_TASK_STACK_DEPTH=256;
struct Attr { uint32_t stack_size; };
#define THREAD(task,id) void *task##Handle = (void *)id; Attr task##_attributes{1024};
THREAD(ControlTask,1)
THREAD(CanTxTask,2)
THREAD(TIM_1ms_Task,3)
THREAD(StatusTask,4)
THREAD(BMI088Task,0)
THREAD(TransportTask,0)
THREAD(StorageTask,0)
uint64_t now, idle;
unsigned scans;
bool locked;
void __DMB() {}
void taskENTER_CRITICAL() { assert(!locked); locked=true; }
void taskEXIT_CRITICAL() { assert(locked); locked=false; }
void *xTaskGetIdleTaskHandle() { return (void *)8; }
void *xTimerGetTimerDaemonTaskHandle() { return (void *)9; }
uint64_t ulTaskGetRunTimeCounter(void *handle) {
    assert(locked && handle);
    return handle == xTaskGetIdleTaskHandle() ? idle : 0;
}
uint32_t osThreadGetStackSpace(void *handle) { assert(!locked && handle); ++scans; return 256; }
unsigned xPortGetFreeHeapSize() { return 4096; }
unsigned xPortGetMinimumEverFreeHeapSize() { return 2048; }
unsigned uxTaskGetNumberOfTasks() { return 6; }
extern "C" uint64_t SYS_Timestamp_Get_Microsecond() { return now; }
#include "rtos_monitor.cpp"

int main() {
    auto &s = Debug_RTOS.control.timing;
    now = (1ULL<<32) + 30;
    RtosMonitor_Record(s, UINT32_MAX - 69, 1000);
    assert(s.execution_us == 100 && s.period_us == 0 && s.count == 1);
    now += 2000;
    RtosMonitor_Record(s, 830, 1000);
    assert(s.period_us == 900 && s.jitter_us == -100 && s.max_jitter_us == 100);
    assert(s.average_us == 650 && s.max_us == 1200 && s.overruns == 1);
    assert(s.sequence == 4 && s.sequence_end == 4 && s.last_overrun_ms == now/1000);
    auto &data = Debug_RTOS;
    auto &trace = Debug_RTOS_Trace;
    idle = now/2;
    RtosMonitor_Poll();
    assert(data.cpu_percent == 50 && data.control.stack_free_bytes == 256);
    assert(data.can_tx.stack_free_bytes == UINT32_MAX && data.imu.id == 0);
    assert(data.heap_min_free_bytes == 2048 && data.task_count == 6);
    for (int i=0; i<63; ++i) RtosMonitor_Switch(ControlTaskHandle);
    assert(trace.sequence % 2 == 1);
    RtosMonitor_Switch(CanTxTaskHandle);
    RtosMonitor_Switch(StatusTaskHandle);
    assert(trace.sequence_end == 2 && trace.sequence == 2 && trace.task_id[63] == 2);
    now += 99999;
    RtosMonitor_Poll();
    assert(scans == 1 && data.sequence == 2);
    ++now;
    idle += 75000;
    RtosMonitor_Poll();
    assert(scans == 2 && data.can_tx.stack_free_bytes == 256 && data.cpu_percent == 25);
    assert(!locked && data.sequence == data.sequence_end && trace.sequence == 3);
}
""")
            subprocess.run(["g++", "-std=c++20", "-DH7_RTOS_MONITOR=1", "-I", directory,
                            "-I", str(debug), str(source), "-o", str(root / "test")], check=True)
            subprocess.run([str(root / "test")], check=True, cwd=root, timeout=5)
