#!/usr/bin/env python3
"""Tests for QYG module manifests, dependency/conflict checks, CLI editing, and host C++ transport."""
from __future__ import annotations

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "Tools/ConfigGen"))
import qyg_modules  # noqa: E402


class QygModulesTest(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        headers = (REPO_ROOT / "User_File/Application").rglob("*_Config.hpp")
        files = [
            REPO_ROOT / "Config/robot_params.yaml",
            REPO_ROOT / "Config/robot_params.schema.json",
            REPO_ROOT / "H7_BSP.ioc",
            REPO_ROOT / "Tools/ConfigGen/qyg.py",
            REPO_ROOT / "Tools/ConfigGen/qyg_modules.py",
            REPO_ROOT / "Tools/ConfigGen/qyg_board.py",
            *(REPO_ROOT / "Config/modules").glob("*.yaml"),
            *headers,
        ]
        for src in files:
            dst = self.root / src.relative_to(REPO_ROOT)
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)

    def run_qyg(self, *args: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [sys.executable, str(self.root / "Tools/ConfigGen/qyg.py"), *args],
            cwd=self.root,
            capture_output=True,
            text=True,
        )

    def load_yaml(self, name: str) -> dict:
        return yaml.safe_load((self.root / f"Config/modules/{name}.yaml").read_text(encoding="utf-8"))

    def write_yaml(self, name: str, data: dict) -> Path:
        path = self.root / f"Config/modules/{name}.yaml"
        path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")
        return path

    def make_gimbal_only_dict(self) -> dict:
        data = self.load_yaml("dual_gimbal")
        data["modules"] = ["Gimbal"]
        data["motor_drivers"] = ["DMMotor"]
        data["transport"] = {"bus": None, "send": [], "receive": []}
        data["hardware"]["shoot_bus"] = None
        data["hardware"]["vtm_uart"] = None
        return data

    def test_starter_manifests_are_valid(self) -> None:
        for name in ("default", "dual_gimbal", "dual_chassis", "single_board"):
            with self.subTest(manifest=name):
                res = qyg_modules.generate_module_artifacts(self.root, name, self.root / f"gen_{name}")
                self.assertFalse(res.has_errors, [d.message for d in res.diagnostics])
                cmake_text = (self.root / f"gen_{name}/h7_modules.cmake").read_text(encoding="utf-8")
                self.assertIn(f'set(H7_ACTIVE_MANIFEST "{name}")', cmake_text)

    def test_select_add_remove_list_independent_manifests(self) -> None:
        # Create a temp standalone gimbal manifest and inspect list output.
        self.write_yaml("gimbal_only", self.make_gimbal_only_dict())
        self.assertEqual(self.run_qyg("select", "gimbal_only").returncode, 0)
        listed = self.run_qyg("list")
        self.assertEqual(listed.returncode, 0, listed.stderr)
        self.assertIn("Active manifest: gimbal_only", listed.stdout)
        self.assertIn("Manual modules:\n  - Gimbal", listed.stdout)
        self.assertIn("Manual motor drivers:\n  - DMMotor", listed.stdout)
        self.assertIn("Auto dependencies:", listed.stdout)
        self.assertIn("RobotCmd", listed.stdout)
        self.assertIn("IMU", listed.stdout)

        # Create a custom manifest copy and edit it without affecting dual_gimbal.
        custom = self.load_yaml("dual_gimbal")
        self.write_yaml("custom_test", custom)
        before_dual = (self.root / "Config/modules/dual_gimbal.yaml").read_text(encoding="utf-8")

        self.assertEqual(self.run_qyg("select", "custom_test").returncode, 0)
        rm_res = self.run_qyg("remove", "Shoot")
        self.assertEqual(rm_res.returncode, 0, rm_res.stderr)
        self.assertEqual((self.root / "Config/modules/dual_gimbal.yaml").read_text(encoding="utf-8"), before_dual)

        # Generate artifacts after removing Shoot: Shoot.cpp, Shoot_Init, Shoot_Update gone, shoot_available=false.
        gen_dir = self.root / "gen_custom"
        gen_res = self.run_qyg("gen-modules", str(gen_dir))
        self.assertEqual(gen_res.returncode, 0, gen_res.stderr)
        cmake_text = (gen_dir / "h7_modules.cmake").read_text(encoding="utf-8")
        control_text = (gen_dir / "control_task_generated.cpp").read_text(encoding="utf-8")
        self.assertNotIn("Shoot.cpp", cmake_text)
        self.assertIn("SHOOT=0", cmake_text)
        self.assertNotIn("Shoot_Init", control_text)
        self.assertNotIn("Shoot_Update", control_text)
        self.assertIn("RobotCmd_Init(gimbal_output.Bind(), chassis_output.Bind(), shoot_output.Bind(), false)", control_text)

        # Re-add Shoot and confirm it comes back.
        add_res = self.run_qyg("add", "Shoot")
        self.assertEqual(add_res.returncode, 0, add_res.stderr)
        self.assertEqual(self.run_qyg("gen-modules", str(gen_dir)).returncode, 0)
        self.assertIn("Shoot.cpp", (gen_dir / "h7_modules.cmake").read_text(encoding="utf-8"))
        self.assertIn("SHOOT=1", (gen_dir / "h7_modules.cmake").read_text(encoding="utf-8"))

    def test_gimbal_with_only_dji_driver_fails_without_modifying_yaml(self) -> None:
        data = self.make_gimbal_only_dict()
        data["motor_drivers"] = ["DJIMotor"]
        path = self.write_yaml("gimbal_bad_drv", data)
        before = path.read_text(encoding="utf-8")

        self.run_qyg("select", "gimbal_bad_drv")
        check_res = self.run_qyg("check")
        self.assertNotEqual(check_res.returncode, 0)
        self.assertIn("DMMotor", check_res.stderr)
        self.assertIn("Gimbal", check_res.stderr)

        gen_res = self.run_qyg("gen-modules", str(self.root / "gen_bad"))
        self.assertNotEqual(gen_res.returncode, 0)
        self.assertIn("DMMotor", gen_res.stderr)
        # Never mutate YAML to silently add DMMotor.
        self.assertEqual(path.read_text(encoding="utf-8"), before)

    def test_both_drivers_allowed_simultaneously(self) -> None:
        data = self.make_gimbal_only_dict()
        data["motor_drivers"] = ["DMMotor", "DJIMotor"]
        self.write_yaml("both_drv", data)
        gen_dir = self.root / "gen_both"
        res = qyg_modules.generate_module_artifacts(self.root, "both_drv", gen_dir)
        self.assertFalse(res.has_errors, [d.message for d in res.diagnostics])
        cmake_text = (gen_dir / "h7_modules.cmake").read_text(encoding="utf-8")
        self.assertIn("H7_HAS_DM_MOTOR=1", cmake_text)
        self.assertIn("H7_HAS_DJI_MOTOR=1", cmake_text)
        self.assertIn("dmmotor.cpp", cmake_text)
        self.assertIn("dji_motor.cpp", cmake_text)

    def test_validation_blocks_errors(self) -> None:
        # 1. KeyboardInput without Gimbal
        d = self.load_yaml("default")
        d["modules"] = ["KeyboardInput"]
        d["hardware"]["vtm_uart"] = "USART1"
        d["hardware"]["remote_uart"] = "UART5"
        self.write_yaml("err_kbd", d)
        res = qyg_modules.resolve_manifest(self.root, "err_kbd")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("Gimbal" in diag.message for diag in res.diagnostics))

        # 2. UART conflict
        d = self.load_yaml("single_board")
        d["hardware"]["remote_uart"] = "USART1"
        self.write_yaml("err_uart", d)
        res = qyg_modules.resolve_manifest(self.root, "err_uart")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("串口冲突" in diag.message for diag in res.diagnostics))

        # 3. Duplicate local publisher for ChassisCmd (RobotCmd + BoardTransport.receive[ChassisCmd])
        d = self.load_yaml("dual_chassis")
        d["modules"] = ["Chassis", "RobotCmd", "BoardTransport"]
        d["hardware"]["remote_uart"] = "UART5"
        self.write_yaml("err_dup_cmd", d)
        res = qyg_modules.resolve_manifest(self.root, "err_dup_cmd")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("Chassis_Command_Topic" in diag.message and "重复发布者" in diag.message for diag in res.diagnostics))

        # 4. Duplicate local publisher for ChassisFeedback (Chassis + BoardTransport.receive[ChassisFeedback])
        d = self.load_yaml("dual_chassis")
        d["transport"]["send"] = []
        d["transport"]["receive"] = ["ChassisCmd", "ChassisFeedback"]
        self.write_yaml("err_dup_fb", d)
        res = qyg_modules.resolve_manifest(self.root, "err_dup_fb")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("Chassis_Feedback_Topic" in diag.message and "重复发布者" in diag.message for diag in res.diagnostics))

        # 5. Unknown transport message
        d = self.load_yaml("dual_chassis")
        d["transport"]["receive"] = ["UnknownMsg"]
        self.write_yaml("err_unknown_msg", d)
        res = qyg_modules.resolve_manifest(self.root, "err_unknown_msg")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("UnknownMsg" in diag.message for diag in res.diagnostics))

        # 6. Loopback message in both send and receive
        d = self.load_yaml("dual_gimbal")
        d["transport"]["receive"] = ["ChassisCmd"]
        self.write_yaml("err_loopback", d)
        res = qyg_modules.resolve_manifest(self.root, "err_loopback")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("自环" in diag.message for diag in res.diagnostics))

        # 7. ChassisFeedback send without Chassis
        d = self.load_yaml("default")
        d["modules"] = ["BoardTransport"]
        d["transport"] = {"bus": "FDCAN3", "send": ["ChassisFeedback"], "receive": []}
        self.write_yaml("err_fb_no_chassis", d)
        res = qyg_modules.resolve_manifest(self.root, "err_fb_no_chassis")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("Chassis" in diag.message for diag in res.diagnostics))

        # 8. Chassis without any local ChassisCmd publisher
        d = self.load_yaml("default")
        d["modules"] = ["Chassis"]
        d["motor_drivers"] = ["DJIMotor"]
        d["hardware"]["chassis_wheel_bus"] = "FDCAN1"
        d["hardware"]["chassis_steer_bus"] = "FDCAN2"
        self.write_yaml("err_chassis_no_cmd", d)
        res = qyg_modules.resolve_manifest(self.root, "err_chassis_no_cmd")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("ChassisCmd" in diag.message for diag in res.diagnostics))

    def test_host_cpp_transport_protocol_and_generated_modes(self) -> None:
        compiler = shutil.which("g++")
        if not compiler:
            self.skipTest("g++ not available")

        stub_dir = self.root / "host_stubs"
        stub_dir.mkdir()
        (stub_dir / "fdcan.h").write_text(
            "#pragma once\n"
            "struct FDCAN_HandleTypeDef { int id; };\n"
            "extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;\n",
            encoding="utf-8",
        )
        (stub_dir / "stm32h7xx.h").write_text(
            "#pragma once\n"
            "#include <cstdint>\n"
            "inline uint32_t __get_PRIMASK() { return 0U; }\n"
            "inline void __disable_irq() {}\n"
            "inline void __DMB() {}\n"
            "inline void __set_PRIMASK(uint32_t) {}\n",
            encoding="utf-8",
        )
        (stub_dir / "sys_timestamp.h").write_text(
            "#pragma once\n"
            "#include <cstdint>\n"
            "extern uint64_t g_test_now_us;\n"
            "inline uint64_t SYS_Timestamp_Get_Microsecond() { return g_test_now_us; }\n",
            encoding="utf-8",
        )
        (stub_dir / "bsp_can.h").write_text(
            "#pragma once\n"
            "#include \"fdcan.h\"\n"
            "#include <cstdint>\n"
            "struct Struct_CAN_Tx_Msg { FDCAN_HandleTypeDef *hfdcan; uint32_t id; uint8_t len; uint8_t data[8]; };\n"
            "using CAN_Callback = void(*)(FDCAN_HandleTypeDef*, uint32_t, uint8_t*, uint32_t, void*);\n"
            "bool BSP_CAN_RegisterCallback(uint32_t id, FDCAN_HandleTypeDef *bus, CAN_Callback cb, void *ctx);\n"
            "bool CAN_Tx_Perform(Struct_CAN_Tx_Msg *msg);\n",
            encoding="utf-8",
        )
        (stub_dir / "daemon.h").write_text(
            "#pragma once\n"
            "#include \"sys_timestamp.h\"\n"
            "#include <cstdint>\n"
            "class Daemon {\n"
            "public:\n"
            "  explicit Daemon(uint32_t timeout_ms) : timeout_ms_(timeout_ms) {}\n"
            "  void Feed() { online_ = true; last_ms_ = (uint32_t)(g_test_now_us / 1000ULL); }\n"
            "  bool IsOnline() const { return online_ && ((uint32_t)(g_test_now_us / 1000ULL) - last_ms_) < timeout_ms_; }\n"
            "  uint32_t OfflineDurationMs() const { return IsOnline() ? 0U : 100U; }\n"
            "private: uint32_t timeout_ms_; uint32_t last_ms_ = 0U; bool online_ = false; };\n"
            "class DaemonManager { public: static int count; static bool Register(Daemon&) { ++count; return true; } };\n",
            encoding="utf-8",
        )
        (stub_dir / "message_types.h").write_text(
            "#pragma once\n"
            "#include <cstdint>\n"
            "enum class ChassisMode : uint8_t { ZERO_FORCE = 0, NO_FOLLOW = 1, FOLLOW_GIMBAL_YAW = 2, ROTATE = 3 };\n"
            "struct ChassisCmd { ChassisMode mode{}; float velocity_x_m_s{}; float velocity_y_m_s{}; float angular_velocity_rad_s{}; };\n"
            "struct ChassisFeedback { bool enabled{}; bool online{}; float velocity_x_m_s{}; float velocity_y_m_s{}; float angular_velocity_rad_s{}; };\n",
            encoding="utf-8",
        )
        (stub_dir / "topic.h").write_text(
            "#pragma once\n"
            "#include <cstdint>\n"
            "template <typename T> class Topic {\n"
            "public:\n"
            "  void PublishAt(const T &d, uint64_t ts) { data_ = d; ts_ = ts; ++seq_; valid_ = true; }\n"
            "  bool Read(T &out) const { if (!valid_) return false; out = data_; return true; }\n"
            "  T data_{}; uint64_t ts_ = 0U; uint32_t seq_ = 0U; bool valid_ = false; };\n"
            "template <typename T> class Subscriber {\n"
            "public:\n"
            "  explicit Subscriber(Topic<T> &t) : t_(t) {}\n"
            "  bool Read(T &out) { if (!t_.valid_ || t_.seq_ == seen_) return false; out = t_.data_; seen_ = t_.seq_; return true; }\n"
            "private: Topic<T> &t_; uint32_t seen_ = 0U; };\n",
            encoding="utf-8",
        )
        (stub_dir / "message_center.h").write_text(
            "#pragma once\n"
            "#include \"message_types.h\"\n"
            "#include \"topic.h\"\n"
            "namespace MessageCenter {\n"
            "extern Topic<ChassisCmd> Chassis_Command_Topic;\n"
            "extern Topic<ChassisFeedback> Chassis_Feedback_Topic;\n"
            "}\n",
            encoding="utf-8",
        )

        # Case A: TX-only ChassisCmd (must NOT register RX callback or Daemon, must report offline)
        tx_only = self.load_yaml("default")
        tx_only["modules"] = ["BoardTransport"]
        tx_only["transport"] = {"bus": "FDCAN2", "send": ["ChassisCmd"], "receive": []}
        tx_only["hardware"]["remote_uart"] = "UART5"
        self.write_yaml("tx_only", tx_only)
        gen_tx = self.root / "gen_tx"
        res_tx = qyg_modules.generate_module_artifacts(self.root, "tx_only", gen_tx)
        self.assertFalse(res_tx.has_errors, [d.message for d in res_tx.diagnostics])

        driver_tx = self.root / "test_tx_only.cpp"
        driver_tx.write_text(
            "#include \"board_transport.h\"\n"
            "#include \"bsp_can.h\"\n"
            "#include \"daemon.h\"\n"
            "#include \"message_center.h\"\n"
            "#include \"transport_protocol.h\"\n"
            "#include <cassert>\n"
            "#include <cmath>\n"
            "FDCAN_HandleTypeDef hfdcan1{1}, hfdcan2{2}, hfdcan3{3};\n"
            "uint64_t g_test_now_us = 1000000ULL;\n"
            "int DaemonManager::count = 0;\n"
            "namespace MessageCenter { Topic<ChassisCmd> Chassis_Command_Topic; Topic<ChassisFeedback> Chassis_Feedback_Topic; }\n"
            "static int g_rx_regs = 0; static int g_tx_count = 0; static Struct_CAN_Tx_Msg g_last_tx{};\n"
            "bool BSP_CAN_RegisterCallback(uint32_t, FDCAN_HandleTypeDef*, CAN_Callback, void*) { ++g_rx_regs; return true; }\n"
            "bool CAN_Tx_Perform(Struct_CAN_Tx_Msg *m) { ++g_tx_count; g_last_tx = *m; return true; }\n"
            "int main() {\n"
            "  assert(BoardTransport_Init());\n"
            "  assert(g_rx_regs == 0);\n"
            "  assert(DaemonManager::count == 0);\n"
            "  ChassisCmd cmd{ChassisMode::NO_FOLLOW, 1.25f, -0.5f, 0.75f};\n"
            "  BoardTransport_SendChassis(cmd);\n"
            "  assert(g_tx_count == 1 && g_last_tx.id == 0x141U && g_last_tx.hfdcan == &hfdcan2);\n"
            "  assert(!BoardTransport_IsOnline());\n"
            "  ChassisCmd dec{}; uint8_t seq = 99U;\n"
            "  assert(TransportProtocol::DecodeChassisCmd(g_last_tx.data, 8U, dec, seq));\n"
            "  assert(seq == 0U && std::fabs(dec.velocity_x_m_s - 1.25f) < 0.002f);\n"
            "  BoardTransport_SendChassis(cmd);\n"
            "  assert(TransportProtocol::DecodeChassisCmd(g_last_tx.data, 8U, dec, seq));\n"
            "  assert(seq == 1U);\n"
            "  assert(!BoardTransport_IsOnline());\n"
            "  return 0;\n"
            "}\n",
            encoding="utf-8",
        )
        bin_tx = self.root / "bin_tx_only"
        subprocess.run(
            [
                compiler,
                "-std=c++20",
                f"-I{stub_dir}",
                f"-I{REPO_ROOT / 'User_File/System/Transport'}",
                str(REPO_ROOT / "User_File/System/Transport/transport_protocol.cpp"),
                str(gen_tx / "transport_generated.cpp"),
                str(driver_tx),
                "-o",
                str(bin_tx),
            ],
            check=True,
        )
        subprocess.run([str(bin_tx)], check=True)

        # Case B: RX ChassisCmd + TX ChassisFeedback (dual_chassis)
        gen_rx = self.root / "gen_rx"
        res_rx = qyg_modules.generate_module_artifacts(self.root, "dual_chassis", gen_rx)
        self.assertFalse(res_rx.has_errors, [d.message for d in res_rx.diagnostics])
        driver_rx = self.root / "test_rx_tx.cpp"
        driver_rx.write_text(
            "#include \"board_transport.h\"\n"
            "#include \"bsp_can.h\"\n"
            "#include \"daemon.h\"\n"
            "#include \"message_center.h\"\n"
            "#include \"transport_protocol.h\"\n"
            "#include <cassert>\n"
            "#include <cmath>\n"
            "FDCAN_HandleTypeDef hfdcan1{1}, hfdcan2{2}, hfdcan3{3};\n"
            "uint64_t g_test_now_us = 1000000ULL;\n"
            "int DaemonManager::count = 0;\n"
            "namespace MessageCenter { Topic<ChassisCmd> Chassis_Command_Topic; Topic<ChassisFeedback> Chassis_Feedback_Topic; }\n"
            "static CAN_Callback g_cb = nullptr; static void *g_ctx = nullptr; static uint32_t g_reg_id = 0U;\n"
            "static int g_tx_count = 0; static Struct_CAN_Tx_Msg g_last_tx{};\n"
            "bool BSP_CAN_RegisterCallback(uint32_t id, FDCAN_HandleTypeDef*, CAN_Callback cb, void *ctx) { g_reg_id = id; g_cb = cb; g_ctx = ctx; return true; }\n"
            "bool CAN_Tx_Perform(Struct_CAN_Tx_Msg *m) { ++g_tx_count; g_last_tx = *m; return true; }\n"
            "int main() {\n"
            "  assert(BoardTransport_Init());\n"
            "  assert(g_reg_id == 0x141U && DaemonManager::count == 1);\n"
            "  uint8_t buf[8]{};\n"
            "  ChassisCmd cmd{ChassisMode::ROTATE, 0.5f, 0.0f, 1.5f};\n"
            "  assert(TransportProtocol::EncodeChassisCmd(cmd, 10U, buf));\n"
            "  g_cb(&hfdcan3, 0x141U, buf, 8U, g_ctx);\n"
            "  const uint64_t rx_ts = g_test_now_us;\n"
            "  g_test_now_us += 5000ULL;\n"
            "  BoardTransport_Poll();\n"
            "  assert(BoardTransport_IsOnline());\n"
            "  assert(MessageCenter::Chassis_Command_Topic.seq_ == 1U);\n"
            "  assert(MessageCenter::Chassis_Command_Topic.ts_ == rx_ts);\n"
            "  // Duplicate sequence keeps link online but does NOT republish topic.\n"
            "  g_cb(&hfdcan3, 0x141U, buf, 8U, g_ctx);\n"
            "  BoardTransport_Poll();\n"
            "  assert(BoardTransport_IsOnline());\n"
            "  assert(MessageCenter::Chassis_Command_Topic.seq_ == 1U);\n"
            "  // Frame delayed > 100 ms before Poll is dropped.\n"
            "  assert(TransportProtocol::EncodeChassisCmd(cmd, 11U, buf));\n"
            "  g_cb(&hfdcan3, 0x141U, buf, 8U, g_ctx);\n"
            "  g_test_now_us += 100001ULL;\n"
            "  BoardTransport_Poll();\n"
            "  assert(MessageCenter::Chassis_Command_Topic.seq_ == 1U);\n"
            "  // After > 100 ms silence, sequence rebases even with older sequence number.\n"
            "  assert(TransportProtocol::EncodeChassisCmd(cmd, 2U, buf));\n"
            "  g_cb(&hfdcan3, 0x141U, buf, 8U, g_ctx);\n"
            "  BoardTransport_Poll();\n"
            "  assert(MessageCenter::Chassis_Command_Topic.seq_ == 2U);\n"
            "  assert(BoardTransport_IsOnline());\n"
            "  // Feedback TX emits 0x222 frame when local feedback topic publishes.\n"
            "  ChassisFeedback fb{true, true, 0.25f, -0.25f, 0.5f};\n"
            "  MessageCenter::Chassis_Feedback_Topic.PublishAt(fb, g_test_now_us);\n"
            "  BoardTransport_Poll();\n"
            "  assert(g_tx_count == 1 && g_last_tx.id == 0x222U && g_last_tx.hfdcan == &hfdcan3);\n"
            "  // Bad reserved bit rejected.\n"
            "  uint8_t bad[8]{}; assert(TransportProtocol::EncodeChassisFeedback(fb, 0U, bad)); bad[1] |= 0x04U;\n"
            "  ChassisFeedback dec_fb{}; uint8_t seq = 0U;\n"
            "  assert(!TransportProtocol::DecodeChassisFeedback(bad, 8U, dec_fb, seq));\n"
            "  assert(!TransportProtocol::SequenceNewer(5U, 5U));\n"
            "  assert(TransportProtocol::SequenceNewer(0U, 255U));\n"
            "  return 0;\n"
            "}\n",
            encoding="utf-8",
        )
        bin_rx = self.root / "bin_rx_tx"
        subprocess.run(
            [
                compiler,
                "-std=c++20",
                f"-I{stub_dir}",
                f"-I{REPO_ROOT / 'User_File/System/Transport'}",
                str(REPO_ROOT / "User_File/System/Transport/transport_protocol.cpp"),
                str(gen_rx / "transport_generated.cpp"),
                str(driver_rx),
                "-o",
                str(bin_rx),
            ],
            check=True,
        )
        subprocess.run([str(bin_rx)], check=True)


if __name__ == "__main__":
    unittest.main()
