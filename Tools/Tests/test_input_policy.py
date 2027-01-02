"""Run real RemoteInput, arbitration, RobotCmd and MessageCenter with a simulated receiver."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2] / "User_File"
APP = ROOT / "Application"
CORE = APP / "Input/Core"
REMOTE = APP / "Input/Remote"
CENTER = ROOT / "System/MessageCenter"


class InputPolicyTest(unittest.TestCase):
    def test_default_and_project_policy(self):
        with tempfile.TemporaryDirectory() as tmp:
            Path(tmp, "stm32h7xx.h").write_text("""
#pragma once
#include <cstdint>
inline unsigned __get_PRIMASK(){return 0;}
inline void __set_PRIMASK(unsigned){}
inline void __disable_irq(){}
inline void __DMB(){}
extern "C" uint64_t SYS_Timestamp_Get_Microsecond();
inline uint32_t HAL_GetTick(){return SYS_Timestamp_Get_Microsecond()/1000;}
""")
            Path(tmp, "usart.h").write_text('#pragma once\n#include "stm32h7xx.h"\nstruct UART_HandleTypeDef{};')
            Path(tmp, "board_config.h").write_text("""
#include "usart.h"
struct Config { UART_HandleTypeDef *remote_uart; };
inline Config BoardConfig_Get(){static UART_HandleTypeDef uart; return {&uart};}
""")
            includes = [tmp, CORE, REMOTE, CENTER, APP / "RobotCmd", ROOT / "Device/Peripheral/Remote"]
            binary = Path(tmp, "input")
            for custom in (0, 1):
                with self.subTest(custom=custom):
                    subprocess.run(["g++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                                    "-DH7_INPUT_KEYBOARD=1", f"-DTEST_CUSTOM_POLICY={custom}",
                                    *[f"-I{p}" for p in includes], CENTER / "message_center.cpp",
                                    APP / "RobotCmd/RobotCmd.cpp", REMOTE / "remote_input.cpp",
                                    CORE / "input_state.cpp", CORE / "source_arbitration.cpp",
                                    *([] if custom else [CORE / "default_input_policy.cpp"]),
                                    Path(__file__).with_name("input_policy_host.cpp"), "-o", binary], check=True)
                    subprocess.run([binary], cwd=tmp, check=True)
