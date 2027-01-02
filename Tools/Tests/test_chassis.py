"""Run the real chassis controller and solver with simulated DJI devices."""
from pathlib import Path
import subprocess
import tempfile
import unittest

if __package__:
    from .chassis_fixture import chassis_args
else:
    from chassis_fixture import chassis_args

ROOT = Path(__file__).resolve().parents[2]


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
            binary = Path(tmp, "chassis")
            subprocess.run(["g++", "-std=c++20", *chassis_args(tmp),
                            ROOT / "Tools/Tests/chassis_host.cpp", "-o", binary], check=True)
            subprocess.run([binary], check=True)
