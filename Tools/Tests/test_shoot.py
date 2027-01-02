"""Exercise the real Shoot controller with simulated mechanisms, without HAL or DJI."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / "User_File/Application"
SHOOT = APP / "Shoot"


class ShootTest(unittest.TestCase):
    def test_simulated_mechanisms(self):
        with tempfile.TemporaryDirectory() as tmp:
            Path(tmp, "message_center.h").write_text("""
#pragma once
#include "message_types.h"
#include <cstddef>
#include <deque>
struct Events {
    std::deque<ShootEvent> events;
    size_t Size() const { return events.size(); }
    bool Pop(ShootEvent& out) {
        if (events.empty()) return false;
        out = events.front();
        events.pop_front();
        return true;
    }
};
namespace MessageCenter {
inline Events Shoot_Event_Queue;
inline ShootCmd Shoot_Command_Topic;
inline ShootFeedback Shoot_Feedback_Topic;
inline bool fresh = true;
inline unsigned published = 0;
}
template<class T> struct Subscriber {
    T& topic;
    bool Read(T& out) { if (!MessageCenter::fresh) return false; out = topic; return true; }
};
template<class T> struct Publisher {
    T& topic;
    void Publish(T value) { topic = value; ++MessageCenter::published; }
};
""")
            Path(tmp, "shoot_config_values.hpp").write_text("""
constexpr ShootConfig Make_Shoot_Config() { return {}; }
""")
            binary = Path(tmp, "shoot")
            includes = [tmp, APP, SHOOT, ROOT / "User_File/System/MessageCenter"]
            subprocess.run(["g++", "-std=c++20", *[f"-I{p}" for p in includes],
                            SHOOT / "Shoot.cpp", ROOT / "Tools/Tests/shoot_host.cpp",
                            "-o", binary], check=True)
            subprocess.run([binary, "init-failure"], check=True)
            subprocess.run([binary], check=True)
