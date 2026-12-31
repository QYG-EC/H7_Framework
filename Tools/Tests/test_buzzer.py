"""Host tests for startup music with a simulated 1 ms clock and PWM output."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2] / "User_File"
MODULE = ROOT / "Application/BuzzerMusic"


@unittest.skipUnless(shutil.which("g++"), "g++ required")
class BuzzerMusicTest(unittest.TestCase):
    def test_one_shot_and_init_guards(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)
            (d / "sys_timestamp.h").write_text("#include <stdint.h>\nuint64_t SYS_Timestamp_Get_Microsecond();\n")
            (d / "bsp_buzzer.h").write_text("""
struct Buzzer {
    float volume = 0;
    unsigned sounds = 0;
    void Set_Loudness(float v) { volume = v; }
    void Set_Sound(float, float v) { volume = v; ++sounds; }
};
extern Buzzer BSP_Buzzer;
""")
            (d / "test.cpp").write_text("""
#include "BuzzerMusic.h"
#include "Init.h"
#include "bsp_buzzer.h"
#include <cassert>
Buzzer BSP_Buzzer;
volatile bool init_finished = false;
static Enum_System_Init_State status = SYSTEM_INIT_READY;
static uint32_t failure;
static uint64_t now_ms = 0xfffffff0ULL;
uint64_t SYS_Timestamp_Get_Microsecond() { return now_ms * 1000; }
Enum_System_Init_State System_Init_GetState() { return status; }
uint32_t System_Init_GetFailureMask() { return failure; }

int main(int argc, char **argv) {
    assert(argc == 2);
    BuzzerMusic_Update();
    assert(!BSP_Buzzer.sounds);
    init_finished = true;
    const char mode = argv[1][0];
    if (mode == 'f') status = SYSTEM_INIT_FATAL;
    if (mode == 'b') failure = SYSTEM_INIT_FAILURE_BUZZER;
    if (mode == 'd') status = SYSTEM_INIT_DEGRADED;
    for (int i = 0; i <= 10000; ++i, ++now_ms) BuzzerMusic_Update();
    assert(BSP_Buzzer.volume == 0);
    const auto sounds = BSP_Buzzer.sounds;
    if (mode == 'b' || mode == 'f') assert(!sounds);
    else assert(sounds > 0);
    for (int i = 0; i < 15000; ++i, ++now_ms) BuzzerMusic_Update();
    assert(BSP_Buzzer.sounds == sounds && BSP_Buzzer.volume == 0);
}
""")
            exe = d / "test"
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            "-I", str(d), "-I", str(MODULE), "-I", str(ROOT / "System/Init"),
                            str(MODULE / "BuzzerMusic.cpp"), str(d / "test.cpp"), "-o", str(exe)], check=True)
            for mode in ("ready", "degraded", "fatal", "buzzer-failed"):
                subprocess.run([str(exe), mode], check=True)
