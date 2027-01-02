"""Exercise the actual recorder on a simulated NOR flash, without touching board settings."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
USER = ROOT / "User_File"
APP = USER / "Application"
CRC = USER / "Middleware/Algorithm/CRC"
MESSAGES = USER / "System/MessageCenter"


class BlackBoxTest(unittest.TestCase):
    def test_recorder(self):
        with tempfile.TemporaryDirectory() as tmp:
            Path(tmp, "main.h").write_text("#include <stdint.h>\n#include <stddef.h>\n")
            Path(tmp, "stm32h7xx.h").write_text("""
#pragma once
inline unsigned __get_PRIMASK(){return 0;}
inline void __disable_irq(){}
inline void __set_PRIMASK(unsigned){}
inline void __DMB(){}
""")
            Path(tmp, "chassis_config_values.hpp").write_text("""
inline constexpr uint64_t kChassisCommandMaxAgeUs = 100000;
constexpr ChassisConfig Make_Chassis_Config(){
    ChassisConfig config{};
    config.calibration_confirmed = true;
    return config;
}
""")
            Path(tmp, "bsp_w25q64jv.h").write_text("""
#pragma once
#include <cassert>
#include <cstdint>
#include <cstring>
constexpr unsigned W25Q64JV_FLASH_SIZE = 8388608, W25Q64JV_PAGE_SIZE = 256, W25Q64JV_SECTOR_SIZE = 4096;
constexpr int osOK = 0;
int osDelay(unsigned);
inline unsigned osKernelGetTickCount(){return 0;}
inline unsigned osKernelGetTickFreq(){return 1000;}
inline void osThreadExit(){}
inline struct Flash {
    uint8_t data[W25Q64JV_FLASH_SIZE];
    unsigned erases, writes;
    bool enabled, torn, fail_read;
    unsigned Get_Auto_Polling_Error_Count(){return 0;}
    bool Is_Ready(){return true;}
    bool Set_Write_Enable(){return enabled = true;}
    bool Set_Sector_Erased(unsigned addr){
        assert(enabled && !(addr % 4096) && addr < sizeof(data));
        enabled = false;
        ++erases;
        memset(data + addr, 0xff, 4096);
        return true;
    }
    bool Read_Data(void *dst, unsigned addr, unsigned size){
        assert(addr + size <= sizeof(data));
        if (fail_read) return false;
        memcpy(dst, data + addr, size);
        return true;
    }
    bool Write_Data(const void *src, unsigned addr, unsigned size){
        assert(size == 256 && !(addr % 256) && addr < sizeof(data));
        for (unsigned i = 0; i < size; ++i) assert(data[addr + i] == 0xff);
        ++writes;
        memcpy(data + addr, src, torn ? 80 : size);
        return true; // torn simulates a short write despite successful submission
    }
} BSP_W25Q64JV;
""")
            binary = Path(tmp, "recorder")
            subprocess.run(["gcc", "-I", tmp, "-c", CRC / "crc16.c", "-o", binary.with_suffix(".o")], check=True)
            includes = [tmp, APP, APP / "Chassis", MESSAGES, CRC]
            subprocess.run(["g++", "-std=c++20", "-O2", "-Wall", "-Wextra", "-Werror",
                            "-DH7_BLACK_BOX=1", "-DH7_MOD_IMU=1", *[f"-I{p}" for p in includes],
                            APP / "BlackBox/BlackBox.cpp", USER / "Task/StorageTask.cpp",
                            APP / "Chassis/Chassis.cpp", APP / "Chassis/SwerveKinematics.cpp",
                            MESSAGES / "message_center.cpp", ROOT / "Tools/Tests/black_box_host.cpp",
                            binary.with_suffix(".o"), "-o", binary], check=True)
            subprocess.run([binary], check=True, timeout=15)
