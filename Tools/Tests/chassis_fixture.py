"""Build Chassis with the real DJI declarations and PID, replacing board-only dependencies."""
from pathlib import Path

USER = Path(__file__).resolve().parents[2] / "User_File"
ALGO = USER / "Middleware/Algorithm"


def chassis_args(tmp):
    Path(tmp, "arm_math.h").write_text("""
#pragma once
#include <cstdint>
#include <cmath>
using std::isfinite;
constexpr float PI = 3.14159265f;
inline float arm_sin_f32(float x) { return std::sin(x); }
""")
    Path(tmp, "bsp_can.h").write_text("struct FDCAN_HandleTypeDef;\n")
    Path(tmp, "daemon.h").write_text("struct Daemon { unsigned timeout; };\n")
    Path(tmp, "chassis_config_values.hpp").write_text("""
inline constexpr uint64_t kChassisCommandMaxAgeUs = 100000;
constexpr ChassisConfig Make_Chassis_Config(){
    ChassisConfig config{};
    config.calibration_confirmed = true;
    return config;
}
""")
    bindings = []
    for role, model in (("wheel", "M3508"), ("steer", "GM6020")):
        for motor_id, corner in enumerate(("fl", "fr", "rl", "rr"), 1):
            bindings.append(f"inline BoardMotorBinding chassis_{role}_{corner}() "
                            f"{{ return {{nullptr, {motor_id}, BoardDJIMotorModel::{model}}}; }}")
    Path(tmp, "board_motors.h").write_text("""
#pragma once
enum class BoardDJIMotorModel { M3508, M2006, GM6020 };
struct BoardMotorBinding { struct FDCAN_HandleTypeDef *bus; unsigned id; BoardDJIMotorModel dji_model; };
namespace AppMotors {
""" + "\n".join(bindings) + "\n}\n")
    includes = [tmp, USER / "Application", USER / "Application/Chassis", USER / "System/MessageCenter",
                USER / "Device/Peripheral/Motor/DJImotor", ALGO / "PID", ALGO / "Basic", ALGO / "Filter/IIR"]
    return [*[f"-I{p}" for p in includes], ALGO / "Basic/alg_basic.cpp", ALGO / "PID/alg_pid.cpp",
            ALGO / "Filter/IIR/alg_filter_iir.cpp", USER / "Application/Chassis/Chassis.cpp",
            USER / "Application/Chassis/SwerveKinematics.cpp"]
