"""Build the real chassis planner and solver without any motor, CAN or HAL headers."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / "User_File/Application"
CHASSIS = APP / "Chassis"


class ChassisTest(unittest.TestCase):
    def test_controller_with_simulated_drive(self):
        with tempfile.TemporaryDirectory() as tmp:
            Path(tmp, "message_center.h").write_text("""
#pragma once
#include "message_types.h"
struct Commands {
    ChassisCmd command{};
    bool fresh = true;
    bool ReadFresh(ChassisCmd& out, uint64_t){out = command; return fresh;}
};
namespace MessageCenter {
inline Commands Chassis_Command_Topic;
inline ChassisFeedback Chassis_Feedback_Topic;
}
template<class T> struct Publisher {
    T& topic;
    void Publish(T value){topic = value;}
};
""")
            Path(tmp, "chassis_config_values.hpp").write_text("""
inline constexpr uint64_t kChassisCommandMaxAgeUs = 100000;
constexpr ChassisConfig Make_Chassis_Config(){
    ChassisConfig config{};
    config.calibration_confirmed = true;
    return config;
}
""")
            binary = Path(tmp, "chassis")
            includes = [tmp, APP, CHASSIS, ROOT / "User_File/System/MessageCenter"]
            subprocess.run(["g++", "-std=c++20", *[f"-I{p}" for p in includes],
                            CHASSIS / "Chassis.cpp", CHASSIS / "SwerveKinematics.cpp",
                            ROOT / "Tools/Tests/chassis_host.cpp", "-o", binary], check=True)
            subprocess.run([binary], check=True)
