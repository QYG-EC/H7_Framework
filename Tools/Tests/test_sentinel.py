"""Run both Sentinel endpoints on a simulated CAN bus, without changing the firmware preset."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2] / "User_File"
sys.path.insert(0, str(ROOT.parent / "Tools/ConfigGen"))
import qyg_modules

STUBS = {
    "stm32h7xx.h": """
#include <cstdint>
inline unsigned __get_PRIMASK(){return 0;}
inline void __set_PRIMASK(unsigned){}
inline void __disable_irq(){}
inline void __DMB(){}
extern "C" uint64_t SYS_Timestamp_Get_Microsecond();
inline uint32_t HAL_GetTick(){return SYS_Timestamp_Get_Microsecond()/1000;}
""",
    "sys_timestamp.h": '#include "stm32h7xx.h"',
    "usart.h": '#include "stm32h7xx.h"\nstruct UART_HandleTypeDef{};',
    "fdcan.h": '#include "stm32h7xx.h"\nstruct FDCAN_HandleTypeDef{};',
    "board_config.h": """
#include "usart.h"
struct Config{ UART_HandleTypeDef *remote_uart; };
inline Config BoardConfig_Get(){static UART_HandleTypeDef uart; return {&uart};}
""",
    "daemon.h": """
struct Daemon {
    bool online=false;
    explicit Daemon(unsigned){}
    void Feed(){online=true;}
    bool IsOnline(){return online;}
    unsigned OfflineDurationMs(){return 0;}
};
struct DaemonManager{static bool Register(Daemon&){return true;}};
""",
    "bsp_can.h": """
#include "fdcan.h"
constexpr unsigned CAN_ID_STANDARD=0;
struct Struct_CAN_FD_Tx_Msg { FDCAN_HandleTypeDef *hfdcan; uint32_t id; uint8_t data[64],len; };
using Callback=void(*)(FDCAN_HandleTypeDef*,uint32_t,uint8_t*,uint32_t,void*);
inline Callback callbacks[2048]{};
inline Struct_CAN_FD_Tx_Msg sent[2048]{};
inline bool blocked, fail_registration;
inline bool BSP_CAN_IsFdEnabled(FDCAN_HandleTypeDef*){return true;}
inline bool BSP_CAN_RegisterFrameCallback(unsigned id,FDCAN_HandleTypeDef*,bool fd,Callback cb,void*){
    if (!fd || callbacks[id] || (fail_registration && (id==0x104 || id==0x141))) return false;
    callbacks[id]=cb;
    return true;
}
inline void BSP_CAN_UnregisterCallbackEx(unsigned id,unsigned,FDCAN_HandleTypeDef*,void*){callbacks[id]=nullptr;}
inline bool CAN_Tx_PerformFd(const Struct_CAN_FD_Tx_Msg *m){
    if(blocked)return false;
    sent[m->id]=*m;
    return true;
}
inline bool CAN_Tx_PerformFdStamped(const Struct_CAN_FD_Tx_Msg *m,uint64_t){return CAN_Tx_PerformFd(m);}
""",
    "custom_testhead_config_values.hpp": "constexpr Struct_TestHead_Config Make_TestHead_Config(){return {};}",
    "keyboard_config_values.hpp": 'namespace KeyboardConfig = KeyboardDefaults;',
    "RobotCmd.hpp": """
#include "message_center.h"
inline bool RobotCmd_InputArmed(){return true;}
inline bool RobotCmd_GetChassisFeedback(ChassisFeedback& fb){
    return MessageCenter::Chassis_Feedback_Topic.ReadFresh(fb,100000);
}
""",
    "bsp_ws2812.h": """
struct Led{unsigned r,g,b; void Set_RGB(unsigned x,unsigned y,unsigned z){r=x;g=y;b=z;}};
inline Led BSP_WS2812{};
""",
    "vtm_26.h": """
#include "stm32h7xx.h"
struct Key { uint16_t keyboard; int mouse_x, mouse_y; uint32_t received_ms; };
struct Struct_VTM_Keyboard_Batch { Key frames[2], latest; unsigned count,overflow_count; bool received; };
inline Struct_VTM_Keyboard_Batch batch{};
inline void VTMTakeKeyboardBatch(Struct_VTM_Keyboard_Batch *out){*out=batch; batch.count=0;}
""",
}


@unittest.skipUnless(shutil.which("g++"), "g++ required")
class SentinelTest(unittest.TestCase):
    def test_endpoints(self):
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)
            for name, source in STUBS.items():
                (d / name).write_text("#pragma once\n" + source + "\n")
            head = qyg_modules.create_app(d, "TestHead", "Gimbal.v1")
            inc = [ROOT / p for p in ("System/Transport", "System/Init", "System/MessageCenter",
                   "Application/Input/Core", "Application/Input/Keyboard", "Application/Input/Remote",
                   "Application/Diagnostics", "Device/Peripheral/Remote")]
            for base in (True, False):
                with self.subTest(base=base):
                    flags = ["H7_ROBOT_CMD", "H7_BOARD_TRANSPORT", "H7_TRANSPORT_RX", "H7_SENTINEL_LINK",
                             "H7_REMOTE_WFLY", "H7_INPUT_KEYBOARD", "H7_MOD_WS2812"]
                    for key in ("KEYBOARD", "GIMBALUI", "FEEDBACK", "REMOTECHANNELS"):
                        tx = base == (key in ("REMOTECHANNELS", "FEEDBACK"))
                        flags.extend([f"H7_A2_TX_{key}={int(tx)}", f"H7_A2_RX_{key}={int(not tx)}"])
                    files = [inc[0]/"sentinel_link.cpp", inc[3]/"input_state.cpp", inc[3]/"default_input_policy.cpp",
                             inc[4]/("sentinel_keyboard.cpp" if base else "keyboard_input.cpp"),
                             inc[5]/"remote_input.cpp", inc[6]/"Diagnostics.cpp", inc[7]/"wfly.cpp",
                             Path(__file__).with_name("sentinel_host.cpp")]
                    if not base:
                        files.append(head / "TestHead.cpp")
                    subprocess.run(["g++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                                    *["-I"+str(p) for p in [d, head, ROOT/"Application", *inc]], *["-D"+s for s in flags],
                                    *files, "-o", d/"endpoint"], check=True)
                    subprocess.run([d/"endpoint"], cwd=d, check=True, timeout=5)
