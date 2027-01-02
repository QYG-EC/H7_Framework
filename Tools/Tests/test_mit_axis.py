"""Run the MIT adapter with the real RobStride driver and a simulated CAN node."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
MOTOR = ROOT / "User_File/Device/Peripheral/Motor"

STUBS = {
    "fdcan.h": """#pragma once
#include <cstdint>
struct FDCAN_HandleTypeDef {};
inline FDCAN_HandleTypeDef bus;
inline unsigned __get_PRIMASK(){return 0;}
inline void __set_PRIMASK(unsigned){}
inline void __disable_irq(){}
inline void __DMB(){}
""",
    "sys_timestamp.h": """
inline uint64_t now;
inline uint64_t SYS_Timestamp_Get_Microsecond(){return now;}
""",
    "daemon.h": """#pragma once
struct Daemon {
    bool online=false;
    explicit Daemon(unsigned, void(*)(void*)=nullptr, void* = nullptr){}
    void Feed(){online=true;}
    bool IsOnline() const{return online;}
};
struct DaemonManager {static bool Register(Daemon&){return true;}};
""",
    "bsp_can.h": """#pragma once
#include "fdcan.h"
#include <vector>
constexpr unsigned CAN_ID_EXTENDED=1;
struct Struct_CAN_Tx_Msg {
    FDCAN_HandleTypeDef *hfdcan;
    unsigned id_type, id, len;
    uint8_t data[8];
};
inline std::vector<Struct_CAN_Tx_Msg> sent;
inline void (*receive)(FDCAN_HandleTypeDef*,uint32_t,uint8_t*,uint32_t,void*);
inline void *owner;
inline bool BSP_CAN_ExtendedEnabled(FDCAN_HandleTypeDef*){return true;}
inline bool BSP_CAN_RegisterMaskedCallback(unsigned,unsigned,unsigned,FDCAN_HandleTypeDef*,auto cb,void* ctx){
    receive=cb; owner=ctx; return true;
}
inline void BSP_CAN_DiscardPendingOwned(FDCAN_HandleTypeDef*,unsigned,void*){}
inline bool CAN_Tx_Submit(const Struct_CAN_Tx_Msg* msg){sent.push_back(*msg); return true;}
inline bool CAN_Tx_PerformOwned(const Struct_CAN_Tx_Msg* msg,void*){return CAN_Tx_Submit(msg);}
inline bool CAN_Tx_SubmitMotionOwned(const Struct_CAN_Tx_Msg* msg,void*){return CAN_Tx_Submit(msg);}
""",
    "board_motors_generated.hpp": "",
    "gimbal_config_values.hpp": "constexpr Struct_Gimbal_Config Make_Gimbal_Config(){return {};}",
}


class MitAxisTest(unittest.TestCase):
    def test_motion_feedback_and_faults(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name, text in STUBS.items():
                Path(tmp, name).write_text(text)
            app = ROOT / "User_File/Application"
            binary = Path(tmp, "mit_axis")
            includes = [tmp, app, app / "Gimbal", ROOT / "User_Config/Board", MOTOR / "DMmotor", MOTOR / "RobStride"]
            subprocess.run(["g++", "-std=c++20", *[f"-I{p}" for p in includes],
                            ROOT / "Tools/Tests/mit_axis_host.cpp", MOTOR / "RobStride/robstride_motor.cpp",
                            "-o", binary], check=True)
            subprocess.run([binary], check=True)
