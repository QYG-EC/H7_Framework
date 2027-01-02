#!/usr/bin/env python3
"""Tests for three-layer QYG manifests (peripherals, motors, apps), CAN ID conflict detection, SuperCap, and host C++ transport."""
from __future__ import annotations

import json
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
        shutil.copytree(REPO_ROOT / "User_File/Application", self.root / "User_File/Application")
        files = [
            REPO_ROOT / "Config/robot_params.yaml",
            REPO_ROOT / "Config/robot_params.schema.json",
            REPO_ROOT / "H7_BSP.ioc",
            REPO_ROOT / "Core/Src/fdcan.c",
            REPO_ROOT / "Tools/ConfigGen/qyg.py",
            REPO_ROOT / "Tools/ConfigGen/qyg_modules.py",
            REPO_ROOT / "Tools/ConfigGen/qyg_board.py",
            REPO_ROOT / "Tools/ConfigGen/qyg_bsp.py",
            *(REPO_ROOT / "Config/modules").glob("*.yaml"),
            REPO_ROOT / "Config/modules/module_manifest.schema.json",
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

    def test_black_box_requires_writable_flash_and_owns_storage_task(self) -> None:
        base = qyg_modules.resolve_manifest(self.root, "dual_chassis")
        self.assertNotIn("Storage_Task", qyg_modules._render_board_tasks_c(base))
        self.assertNotIn("BlackBox", qyg_modules._render_control_task_cpp(base))
        data = self.load_yaml("dual_chassis")
        data["apps"].append("BlackBox")
        self.write_yaml("box", data)
        missing = qyg_modules.resolve_manifest(self.root, "box")
        self.assertTrue(any("peripherals.flash" in d.message for d in missing.diagnostics))
        data["peripherals"].update(flash=True, flash_config={"mode": "memory_mapped"})
        self.write_yaml("box", data)
        readonly = qyg_modules.resolve_manifest(self.root, "box")
        self.assertTrue(any("flash_config.mode" in d.message for d in readonly.diagnostics))
        data["peripherals"]["flash_config"]["mode"] = "normal"
        self.write_yaml("box", data)
        resolved = qyg_modules.resolve_manifest(self.root, "box")
        self.assertFalse(resolved.has_errors, resolved.diagnostics)
        self.assertEqual(resolved.defines["H7_BLACK_BOX"], 1)
        self.assertIn("User_File/Task/StorageTask.cpp", resolved.sources)
        self.assertIn("User_File/Application/BlackBox/BlackBox.cpp", resolved.sources)
        tasks = qyg_modules._render_board_tasks_c(resolved)
        self.assertIn("osThreadNew(Storage_Task", tasks)
        self.assertIn("osThreadNew(TIM1msTask", tasks)
        control = qyg_modules._render_control_task_cpp(resolved)
        self.assertLess(control.index("Chassis_Update();"), control.index("BlackBox::Update();"))

    def test_sentinel_a2_pair_and_conflicts(self) -> None:
        chassis = self.load_yaml("dual_chassis")
        gimbal = self.load_yaml("dual_gimbal")
        down = ["A2Keyboard", "A2GimbalUi"]
        up = ["A2RemoteChannels", "A2ChassisFeedback"]
        for name, data, bus, tx, rx in (("base", chassis, 3, up, down), ("head", gimbal, 2, down, up)):
            data["apps"].append("Diagnostics")
            if name == "head":
                data["apps"].append("KeyboardInput")
                data["peripherals"]["remote"] = None
            else:
                data["peripherals"]["remote"] = {"uart": "UART5", "protocol": "wfly"}
            tr = dict(bus=f"FDCAN{bus}", send=tx, receive=rx, fd=True)
            data["peripherals"]["board_transport"] = tr
            self.write_yaml(name, data)
            self.assertTrue(qyg_modules.resolve_manifest(self.root, name).has_errors)
            with (self.root / "H7_BSP.ioc").open("a") as f:
                f.write(f"\nFDCAN{bus}.FrameFormat=FDCAN_FRAME_FD_NO_BRS\n")
            src = self.root / "Core/Src/fdcan.c"
            key = f"hfdcan{bus}.Init.FrameFormat = "
            src.write_text(src.read_text().replace(key + "FDCAN_FRAME_CLASSIC", key + "FDCAN_FRAME_FD_NO_BRS"))
            small = qyg_modules.resolve_manifest(self.root, name)
            self.assertTrue(any("字节" in d.message for d in small.diagnostics))
            for field, size in small.transport_sizes.items():
                with (self.root / "H7_BSP.ioc").open("a") as f:
                    f.write(f"FDCAN{bus}.{field}=FDCAN_DATA_BYTES_{size}\n")
                key = f"hfdcan{bus}.Init.{field} = FDCAN_DATA_BYTES_"
                src.write_text(src.read_text().replace(key + "8;", key + f"{size};"))
            result = qyg_modules.resolve_manifest(self.root, name)
            self.assertFalse(result.has_errors, result.diagnostics)
            self.assertIn("RobotCmd", result.active_apps)
            self.assertIn("SentinelLink", result.auto_deps)
            self.assertEqual(result.defines["H7_REMOTE_WFLY"], 1)
            self.assertEqual(result.defines["H7_A2_RX_KEYBOARD"], int(name == "base"))
            task = qyg_modules._render_control_task_cpp(result)
            self.assertIn("Diagnostics_Update();", task)
            self.assertLess(task.index("BoardTransport_Poll();"), task.index("RemoteInput_Update();"))
            self.assertLess(task.index("Keyboard_Update();" if name == "base" else "KeyboardInput_Update();"),
                            task.index("RobotCmd_Update();"))
            self.assertIn(f"&hfdcan{bus}", qyg_modules._render_transport_cpp(result))

        def rejected(data, text):
            self.write_yaml("bad", data)
            result = qyg_modules.resolve_manifest(self.root, "bad")
            self.assertTrue(any(text in d.message for d in result.diagnostics), result.diagnostics)

        tr = chassis["peripherals"]["board_transport"]
        tr["fd"] = False
        rejected(chassis, "fd: true")
        tr["fd"] = True
        tr["send"] = up + ["ChassisCmd"]
        rejected(chassis, "混用")
        tr.update(send=up + ["A2Keyboard"], receive=["A2GimbalUi"])
        rejected(chassis, "方向冲突")
        tr.update(send=up, receive=down)
        chassis["apps"].remove("Diagnostics")
        rejected(chassis, "需要应用 Diagnostics")
        gimbal["peripherals"]["remote"] = {"uart": "UART5", "protocol": "wfly"}
        rejected(gimbal, "双输入")

    def test_custom_app_cli_and_control_task(self) -> None:
        def cli(*args):
            result = self.run_qyg(*args)
            self.assertEqual(result.returncode, 0, result.stderr)
            return result.stdout

        base = self.root / "User_File/Application"
        app = base / "Custom/TestArm"
        cli("new", "app", "TestArm")
        self.assertNotIn("TestArm", self.load_yaml("default")["apps"])
        self.assertNotEqual(self.run_qyg("new", "app", "TestArm").returncode, 0)
        cli("new", "app", "TestMonitor")
        cli("sync")
        schema = json.loads((self.root / qyg_modules.MANIFEST_SCHEMA_REL).read_text())
        self.assertIn("TestArm", [item["const"] for item in schema["properties"]["apps"]["items"]["oneOf"]])
        cli("add", "TestMonitor", "TestArm")
        cli("check")
        self.assertIn("自定义应用（1 ms）", cli("list"))
        out = self.root / "gen"
        cli("gen-modules", str(out))
        task = out / "control_task_generated.cpp"
        cmake = out / "h7_modules.cmake"
        self.assertIn("User_File/Application/Custom/TestArm/TestArm.cpp", cmake.read_text())
        self.assertIn("H7_APP_TESTARM=1", cmake.read_text())
        self.assertIn("CMAKE_CONFIGURE_DEPENDS", cmake.read_text())
        self.assertIn("User_File/Application/Custom/TestArm/module.yaml", cmake.read_text())
        self.assertLess(task.read_text().index("TestMonitor_Update();"), task.read_text().index("TestArm_Update();"))
        cli("gen", str(out))
        compiler = shutil.which("g++")
        if compiler:
            subprocess.run([compiler, "-std=c++20", "-I", str(out), "-fsyntax-only", str(app / "TestArm.cpp")], check=True)
        path = app / "module.yaml"
        data = yaml.safe_load(path.read_text())
        data["control"]["period_ms"] = 3
        path.write_text(yaml.safe_dump(data))
        cli("gen-modules", str(out))
        if compiler:
            (out / "Init.h").write_text("enum { SYSTEM_INIT_FATAL = 1 };\ninline int System_Init_GetState() { return 0; }\n")
            (out / "cmsis_os2.h").write_text("""
enum { osPriorityHigh1, osFlagsWaitAny, osWaitForever };
inline int osThreadGetId() { return 0; }
inline void osThreadSetPriority(int, int) {}
inline void osDelay(int) { throw 1; }
extern int ticks;
inline void osThreadFlagsWait(int, int, int) { if (++ticks > 7) throw 0; }
""")
            host = out / "host.cpp"
            host.write_text("""
#include "Custom/TestArm/TestArm.hpp"
#include "Custom/TestMonitor/TestMonitor.hpp"
#include <cassert>
extern "C" void Control_Task(void *);
int ticks, calls, starts;
#include "rtos_monitor.hpp"
volatile Struct_RtosMonitor Debug_RTOS{};
int controls, apps;
extern "C" uint64_t SYS_Timestamp_Get_Microsecond() { return ticks * 1000U; }
void RtosMonitor_Record(volatile Struct_RtosTiming &s, uint32_t start, uint32_t target) {
    assert(start == ticks * 1000U);
    if (&s == &Debug_RTOS.control.timing) { assert(target == 1000U); ++controls; }
    else { assert(!target && ticks % 3 == 0); ++apps; }
}
bool TestMonitor_Init() { return false; }
void TestMonitor_Update() { assert(false); }
bool TestArm_Init() { ++starts; return true; }
void TestArm_Update() { assert(ticks == ++calls * 3); }
int main() {
    try { Control_Task(nullptr); } catch (int code) { assert(code == 0); }
    assert(starts == 1 && calls == 2 && controls == 7 && apps == 2);
}
""")
            subprocess.run([compiler, "-std=c++20", "-I", str(base), "-I", str(REPO_ROOT / "User_File/System/debug"),
                            "-DH7_RTOS_MONITOR=1", str(task), str(host),
                            "-o", str(out / "host")], check=True)
            subprocess.run([str(out / "host")], check=True, timeout=5)
        cli("remove", "TestArm")
        cli("gen-modules", str(out))
        self.assertNotIn("TestArm", task.read_text())
        self.assertNotIn("TestArm.cpp", cmake.read_text())

    def test_custom_parameters_require_generated_include(self) -> None:
        app = qyg_modules.create_app(self.root, "LegacyArm")
        header = app / "LegacyArm_Config.hpp"
        header.write_text(
            '// #include "custom_legacyarm_config_values.hpp"\n'
            '/*\n#include "custom_legacyarm_config_values.hpp"\n*/\n'
            'struct Struct_LegacyArm_Config\n{\n    double gain = 0.5;\n};\n'
        )
        self.assertNotIn("custom_legacyarm", qyg_modules.custom_param_apps(self.root))
        self.assertEqual(self.run_qyg("check").returncode, 0)
        header.write_text('#include "custom_legacyarm_config_values.hpp"\n')
        result = self.run_qyg("sync")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Struct_LegacyArm_Config", result.stderr)
        external = header.rename(self.root / header.name)
        header.symlink_to(external)
        self.assertNotIn("custom_legacyarm", qyg_modules.custom_param_apps(self.root))

    def test_input_policy_is_exclusive_and_only_built_with_robot_cmd(self) -> None:
        board = self.root / "Config/modules/dual_gimbal.yaml"
        before = board.read_bytes()
        source = "User_File/Application/Input/Policy/Driver.cpp"
        path = self.root / source
        default = qyg_modules.DEFAULT_INPUT_POLICY
        created = self.run_qyg("new", "policy", "Driver")
        self.assertEqual(created.returncode, 0, created.stderr)
        self.assertEqual(board.read_bytes(), before)
        self.assertEqual(path.read_bytes(), (self.root / default).read_bytes())
        path.write_text("// project policy\n")
        self.assertNotEqual(self.run_qyg("new", "policy", "Driver").returncode, 0)
        self.assertEqual(path.read_text(), "// project policy\n")
        self.assertNotEqual(self.run_qyg("new", "policy", "../Escape").returncode, 0)
        original = qyg_modules.resolve_manifest(self.root, "dual_gimbal")
        self.assertIn(default, original.sources)
        data = self.load_yaml("dual_gimbal")
        data["input_policy"] = source
        self.write_yaml("bench", data)
        custom = qyg_modules.resolve_manifest(self.root, "bench")
        custom.raise_for_errors()
        self.assertEqual(set(custom.sources), (set(original.sources) - {default}) | {source})
        self.assertIn(source, self.run_qyg("diff", "dual_gimbal", "bench").stdout)
        self.assertIn(source, self.run_qyg("list", "-m", "bench").stdout)
        self.assertEqual(self.run_qyg("gen-modules", "gen", "-m", "bench").returncode, 0)
        cmake = (self.root / "gen/h7_modules.cmake").read_text()
        self.assertIn(source, cmake)
        self.assertNotIn(default, cmake)

        self.write_yaml("bench", {**self.load_yaml("dual_chassis"), "input_policy": source})
        inactive = qyg_modules.resolve_manifest(self.root, "bench")
        inactive.raise_for_errors()
        self.assertNotIn(default, inactive.sources)
        self.assertNotIn(source, inactive.sources)
        self.assertIn("未启用 RobotCmd", str(inactive.diagnostics))
        path.with_name("Alias.cpp").symlink_to(path)
        for invalid in (None, default, source.replace("Driver", "Alias"), source.replace("Driver", "Missing"),
                        source.replace("Driver", "../Driver")):
            self.write_yaml("bench", {**data, "input_policy": invalid})
            self.assertTrue(qyg_modules.resolve_manifest(self.root, "bench").has_errors, invalid)

    def test_custom_control_protects_user_files(self) -> None:
        task = self.root / qyg_modules.CONTROL_DIR / "control_task_generated.cpp"
        task.parent.mkdir(parents=True, exist_ok=True)
        original = 'extern "C" void Control_Task(void *) {}\n'
        task.write_text(original)
        manifest = self.load_yaml("default")
        manifest["control"] = {"mode": "custom", "source": task.relative_to(self.root).as_posix()}
        self.write_yaml("default", manifest)
        result = self.run_qyg("gen-modules", str(task.parent))
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(task.read_text(), original)
        self.assertFalse((task.parent / "h7_modules.cmake").exists())

        output = self.root / "generated"
        output.mkdir()
        other = output / task.name
        other.write_text(original)
        for control in (manifest["control"], {"mode": "generated"}):
            self.write_yaml("default", {**manifest, "control": control})
            self.assertNotEqual(self.run_qyg("gen-modules", str(output)).returncode, 0)
            self.assertEqual(other.read_text(), original)

    def test_custom_parameters_sync_and_compile(self) -> None:
        def cli(*args):
            result = self.run_qyg(*args)
            self.assertEqual(result.returncode, 0, result.stderr)
            return result.stdout

        cli("new", "app", "TestArm")
        cli("check")
        app = self.root / "User_File/Application/Custom/TestArm"
        cfg = app / "TestArm_Config.hpp"
        params = self.root / "Config/robot_params.yaml"
        cfg.write_text(cfg.read_text().replace("// float gain = 1.0f;", "float gain = 1.0f;"))
        self.assertNotEqual(self.run_qyg("check").returncode, 0)
        cli("sync")
        self.assertIn("custom_testarm:\n  gain: 1.0", params.read_text())
        params.write_text(params.read_text().replace("custom_testarm:\n  gain: 1.0", "custom_testarm:\n  gain: 2.5"))
        cli("add", "TestArm")
        cfg.write_text(cfg.read_text().replace("float gain", "bool invert = true;\n    float gain"))
        cli("sync")
        cli("check")
        self.assertIn("custom_testarm", cli("status"))
        out = self.root / "generated"
        cli("gen", str(out))
        cli("gen-modules", str(out))
        self.assertIn("custom_testarm_config_values.hpp", (out / "h7_modules.cmake").read_text())
        if compiler := shutil.which("g++"):
            host = out / "verify.cpp"
            host.write_text('#include "TestArm_Config.hpp"\nstatic_assert(kTestArmConfig.invert && kTestArmConfig.gain == 2.5f);\n')
            subprocess.run([compiler, "-std=c++20", "-I", str(out), "-I", str(app), "-fsyntax-only", str(host)], check=True)
        cli("remove", "TestArm")
        cli("sync")
        self.assertEqual(yaml.safe_load(params.read_text())["custom_testarm"]["gain"], 2.5)
        cfg.write_text(cfg.read_text().replace("float gain", "double gain"))
        self.assertNotEqual(self.run_qyg("sync").returncode, 0)

    def test_custom_control_exclusive_and_reversible(self) -> None:
        name = "default"
        out = self.root / "generated"
        generated = out / "control_task_generated.cpp"
        cmake = out / "h7_modules.cmake"
        source = "User_File/Task/Control/default.cpp"
        manual = self.root / source
        qyg_modules.generate_module_artifacts(self.root, name, out)
        original = generated.read_text()
        result = self.run_qyg("new", "control", "--manifest", name)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(manual.read_text().splitlines()[1:], original.splitlines()[1:])
        manual.write_text(manual.read_text() + "// hand edited\n")
        self.assertNotEqual(self.run_qyg("new", "control", "--manifest", name).returncode, 0)
        data = self.load_yaml(name)
        self.assertNotIn("control", data)
        data["control"] = {"mode": "custom", "source": source}
        self.write_yaml(name, data)
        resolved = qyg_modules.resolve_manifest(self.root, name)
        self.assertEqual(qyg_modules.check_generated_module_artifacts(self.root, resolved, out)[0], "stale")
        qyg_modules.generate_module_artifacts(self.root, name, out)
        self.assertFalse(generated.exists())
        self.assertEqual(cmake.read_text().count(source), 1)
        self.assertNotIn(generated.name, cmake.read_text())
        self.assertEqual(qyg_modules.check_generated_module_artifacts(self.root, resolved, out)[0], "synced")
        data["control"] = {"mode": "generated"}
        self.write_yaml(name, data)
        qyg_modules.generate_module_artifacts(self.root, name, out)
        self.assertEqual(generated.read_text(), original)
        self.assertNotIn(source, cmake.read_text())
        self.assertIn("// hand edited", manual.read_text())

    def test_custom_control_rejects_invalid_sources(self) -> None:
        data = self.load_yaml("default")
        for invalid in (None, [], {"mode": "custom"}, {"mode": "generated", "source": "x.cpp"},
                        {"mode": "custom", "source": "User_File/Task/Control/missing.cpp"},
                        {"mode": "custom", "source": "User_File/Task/Control/../CanTxTask.cpp"},
                        {"mode": "custom", "source": "User_File/Task/Control/${bad}.cpp"}):
            with self.subTest(control=invalid):
                self.write_yaml("default", {**data, "control": invalid})
                self.assertTrue(qyg_modules.resolve_manifest(self.root, "default").has_errors)

    def test_custom_app_directory_isolation(self) -> None:
        base = self.root / "User_File/Application"
        for name in ("Chassis", "LegacyApp"):
            (base / name).mkdir(exist_ok=True)
            (base / name / "module.yaml").write_text("name: ignored")
        result = self.run_qyg("new", "app", "TestArm")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue((base / "Custom/TestArm/module.yaml").is_file())
        self.assertFalse((base / "TestArm").exists())
        self.assertTrue((base / "Custom/TestArm/TestArm_Config.hpp").is_file())
        self.assertEqual(qyg_modules.check_manifest_schema(self.root)[0], "synced")
        self.assertNotIn("TestArm", qyg_modules.APP_MODULES)
        self.assertNotIn("LegacyApp", qyg_modules.app_registry(self.root))
        self.assertNotEqual(self.run_qyg("add", "LegacyApp").returncode, 0)
        self.assertNotEqual(self.run_qyg("new", "app", "chassis").returncode, 0)
        self.assertEqual((base / "Chassis/module.yaml").read_text(), "name: ignored")
        self.assertEqual(self.run_qyg("add", "TestArm", "-m", "dual_chassis").returncode, 0)
        result = self.run_qyg("list", "-m", "dual_chassis")
        self.assertIn("Built-in apps:", result.stdout)
        self.assertIn("Custom apps:", result.stdout)
        self.assertIn("TestArm", result.stdout)
        self.assertIn("Chassis", result.stdout)

    def test_custom_app_validation(self) -> None:
        for name in ("../Escape", "Chassis", "DMMotor", "class"):
            self.assertNotEqual(self.run_qyg("new", "app", name).returncode, 0)
        self.assertEqual(self.run_qyg("new", "app", "TestArm").returncode, 0)
        manifest = self.load_yaml("dual_chassis")
        manifest["apps"].append("TestArm")
        self.write_yaml("bench", manifest)
        path = self.root / "User_File/Application/Custom/TestArm/module.yaml"
        data = yaml.safe_load(path.read_text())
        for changes, expected in [
            ({"name": "Other"}, "name"),
            ({"sources": ["../Shoot/Shoot.cpp"]}, "sources"),
            ({"sources": ["missing.cpp"]}, "missing.cpp"),
            ({"control": {"period_ms": True}}, "period_ms"),
            ({"control": {"period_ms": 0}}, "period_ms"),
            ({"control": {"init": "f();"}}, "init"),
            ({"control": {"update": "TestArm_Init"}}, "重复使用控制函数"),
            ({"control": {"period": 10}}, "period"),
            ({"requires": {"peripherals": ["imu"]}}, "imu"),
            ({"requires": {"motors": ["joint"]}}, "joint"),
            ({"requires": {"motors": ["chassis_wheel_fl"]}}, "Chassis"),
        ]:
            with self.subTest(changes=changes):
                path.write_text(yaml.safe_dump({**data, **changes}))
                resolved = qyg_modules.resolve_manifest(self.root, "bench")
                self.assertTrue(resolved.has_errors)
                self.assertIn(expected, str(resolved.diagnostics))
                self.assertFalse(qyg_modules.resolve_manifest(self.root, "default").has_errors)

        before = (self.root / "Config/modules/dual_chassis.yaml").read_bytes()
        self.assertNotEqual(self.run_qyg("add", "TestArm", "-m", "dual_chassis").returncode, 0)
        self.assertEqual(before, (self.root / "Config/modules/dual_chassis.yaml").read_bytes())

    def test_builtin_and_custom_share_descriptor_and_scheduler(self) -> None:
        self.assertEqual(self.run_qyg("new", "app", "Monitor").returncode, 0)
        folder = self.root / "User_File/Application"
        builtin = folder / "Builtin/Monitor"
        (folder / "Custom/Monitor").rename(builtin)
        header = builtin / "Monitor_Config.hpp"
        header.write_text(header.read_text().replace("// float gain", "float gain"))
        self.assertEqual(self.run_qyg("sync").returncode, 0)
        self.assertEqual(self.run_qyg("add", "Monitor").returncode, 0)
        self.assertNotEqual(self.run_qyg("new", "app", "monitor").returncode, 0)
        self.assertEqual(self.run_qyg("gen", "generated").returncode, 0)
        self.assertEqual(self.run_qyg("gen-modules", "generated").returncode, 0)
        output = self.root / "generated"
        self.assertTrue((output / "custom_monitor_config_values.hpp").exists())
        task = (output / "control_task_generated.cpp").read_text()
        self.assertIn("Builtin/Monitor/Monitor.hpp", task)
        self.assertEqual(task.count("Monitor_Update();"), 1)
        cmake = (output / "h7_modules.cmake").read_text()
        self.assertIn("Builtin/Monitor/Monitor.cpp", cmake)
        self.assertIn("Builtin/Monitor/module.yaml", cmake)
        self.assertNotIn("Custom/Monitor/", cmake)

    def test_copy_gimbal_as_custom_app(self) -> None:
        def cli(*args):
            result = self.run_qyg(*args)
            self.assertEqual(result.returncode, 0, result.stderr)
            return result.stdout

        app = self.root / "User_File/Application/Custom/MyHead"
        board = self.root / "Config/modules/dual_gimbal.yaml"
        before = board.read_bytes()
        params = self.root / "Config/robot_params.yaml"
        params.write_text(params.read_text().replace("yaw_angle_kp: 8.0", "yaw_angle_kp: 7.25"))
        original = yaml.safe_load(params.read_text())["gimbal"]
        cli("new", "app", "MyHead", "--from", "Gimbal", "-m", "dual_gimbal")
        self.assertEqual(board.read_bytes(), before)
        self.assertEqual(yaml.safe_load(params.read_text())["custom_myhead"], original)
        self.assertNotIn('"Gimbal.hpp"', (app / "MyHead.cpp").read_text())
        self.assertIn("Gimbal_GetStatus", (app / "MyHead.cpp").read_text())
        self.assertIn("MyHead_Default_Config", (app / "MyHead.hpp").read_text())
        self.assertIn("custom_myhead_config_values.hpp", (app / "MyHead_Config.hpp").read_text())
        data = self.load_yaml("dual_gimbal")
        data["apps"] = ["MyHead", "KeyboardInput"]
        self.write_yaml("bench", data)
        cli("check", "-m", "bench")
        cli("gen", "gen", "-m", "bench")
        cli("gen-modules", "gen", "-m", "bench")
        self.assertIn("Make_MyHead_Config", (self.root / "gen/custom_myhead_config_values.hpp").read_text())
        generated = (self.root / "gen/control_task_generated.cpp").read_text()
        self.assertIn("MyHead_Update();", generated)
        self.assertNotIn("Gimbal_Update();", generated)
        data["motors"]["gimbal_pitch"]["mode"] = "SPEED"
        self.write_yaml("bench", data)
        self.assertIn("MIT", self.run_qyg("check", "-m", "bench").stderr)
        tuned = yaml.safe_load(params.read_text())
        tuned["custom_myhead"]["yaw_angle_kp"] = 5.75
        params.write_text(yaml.safe_dump(tuned, sort_keys=False))
        (app / "MyHead.cpp").write_text("// project changes\n")
        self.assertNotEqual(self.run_qyg("new", "app", "MyHead", "--from", "Gimbal").returncode, 0)
        cli("sync", "-m", "dual_gimbal")
        cli("check", "-m", "dual_gimbal")
        self.assertEqual((app / "MyHead.cpp").read_text(), "// project changes\n")
        self.assertEqual(yaml.safe_load(params.read_text())["gimbal"], original)
        self.assertEqual(yaml.safe_load(params.read_text())["custom_myhead"]["yaw_angle_kp"], 5.75)
        self.assertNotEqual(self.run_qyg("new", "app", "Oops", "--from", "Diagnostics").returncode, 0)
        self.assertFalse((app.parent / "Oops").exists())

    def test_chassis_and_shoot_providers_keep_control_slots_and_transport(self) -> None:
        for role, name in (("Chassis", "Base"), ("Shoot", "Feed")):
            created = self.run_qyg("new", "app", name, "--template", role + ".v1")
            self.assertEqual(created.returncode, 0, created.stderr)
            folder = self.root / "User_File/Application/Custom" / name
            self.assertIn("return false;", (folder / (name + ".cpp")).read_text())

        def resolve():
            self.write_yaml("bench", data)
            return qyg_modules.resolve_manifest(self.root, "bench")

        data = self.load_yaml("dual_chassis")
        data["apps"] = ["Base"]
        board = resolve()
        board.raise_for_errors()
        self.assertNotIn("RobotCmd", board.active_apps)
        self.assertEqual(board.defines["CHASSIS"], 1)
        self.assertNotIn("Chassis", board.active_apps)
        self.assertIn("BoardTransport_Poll();", qyg_modules._render_control_task_cpp(board))
        data["apps"].append("Chassis")
        self.assertIn("同时提供 Chassis.v1", str(resolve().diagnostics))
        data = self.load_yaml("default")
        data["apps"] = ["Base"]
        self.assertIn("缺少本地 ChassisCmd", str(resolve().diagnostics))
        data["peripherals"]["remote"] = self.load_yaml("single_board")["peripherals"]["remote"]
        data["apps"] = ["Feed", "Base", "Diagnostics"]
        board = resolve()
        board.raise_for_errors()
        self.assertIn("RobotCmd", board.active_apps)
        self.assertEqual(board.defines["SHOOT"], 1)
        task = qyg_modules._render_control_task_cpp(board)
        self.assertIn("shoot_output.Bind(), true)", task)
        calls = ["RobotCmd_Update();", "Base_Update();", "Feed_Update();", "Diagnostics_Update();"]
        self.assertEqual([task.count(c) for c in calls], [1] * len(calls))
        self.assertEqual(sorted(calls, key=task.index), calls)
        for name in ("Base", "Feed"):
            self.assertIn(f"if (!app_{name}_initialized) Diagnostics_InitFailed();", task)
            self.assertIn(f"if (app_{name}_initialized)", task)
        data["apps"].append("Shoot")
        self.assertIn("同时提供 Shoot.v1", str(resolve().diagnostics))
        data = self.load_yaml("dual_gimbal")
        data["apps"].append("Base")
        errors = str(resolve().diagnostics)
        self.assertIn("Chassis_Feedback_Topic", errors)
        self.assertIn("转发到远端", errors)
        path = self.root / "User_File/Application/Custom/Base/module.yaml"
        path.write_text(path.read_text().replace("[Chassis.v1]", "[Chassis.v1, Shoot.v1]"))
        self.assertIn("一个机构实现", str(resolve().diagnostics))

    def test_copy_chassis_and_shoot_keeps_sources_tuning_and_frame_ownership(self) -> None:
        def cli(*args):
            result = self.run_qyg(*args)
            self.assertEqual(result.returncode, 0, result.stderr)

        params = self.root / "Config/robot_params.yaml"
        data = self.load_yaml("single_board")
        for role, name in (("Chassis", "MyBase"), ("Shoot", "MyFeed")):
            cli("new", "app", name, "--from", role, "-m", "single_board")
            data["apps"][data["apps"].index(role)] = name
        self.write_yaml("bench", data)
        cli("check", "-m", "bench")
        cli("gen", "gen", "-m", "bench")
        cli("gen-modules", "gen", "-m", "bench")
        gen = self.root / "gen"
        task = (gen / "control_task_generated.cpp").read_text()
        cmake = (gen / "h7_modules.cmake").read_text()
        tuning = yaml.safe_load(params.read_text())
        for role, name in (("Chassis", "MyBase"), ("Shoot", "MyFeed")):
            self.assertEqual(tuning["custom_" + name.lower()], tuning[role.lower()])
            self.assertIn(f"Custom/{name}/{name}.cpp", cmake)
            self.assertNotIn(f"Application/{role}/", cmake)
            self.assertNotIn(role + "_Update();", task)
            self.assertEqual(task.count(name + "_Update();"), 1)
        self.assertIn("Custom/MyBase/SwerveKinematics.cpp", cmake)
        base = self.root / "User_File/Application/Custom/MyBase"
        self.assertTrue((base / "SwerveKinematics.hpp").is_file())
        self.assertIn('#include "SwerveKinematics.hpp"', (base / "MyBase.cpp").read_text())
        self.assertIn("Custom/MyFeed/MyFeedLoaderDji.cpp", cmake)
        self.assertIn("kChassisCommandMaxAgeUs", (gen / "custom_mybase_config_values.hpp").read_text())
        tuning["custom_myfeed"]["loader_gear_ratio"] = -1
        params.write_text(yaml.safe_dump(tuning))
        self.assertIn("custom_myfeed.loader_gear_ratio", self.run_qyg("check", "-m", "bench").stderr)
        tuning["custom_myfeed"]["loader_gear_ratio"] = 1
        params.write_text(yaml.safe_dump(tuning))
        data["motors"]["shoot_loader"]["id"] = 1
        self.write_yaml("bench", data)
        self.assertIn("不能共用 DJI 发送帧", self.run_qyg("check", "-m", "bench").stderr)
        data["motors"]["shoot_loader"]["id"] = 8
        data["motors"]["chassis_wheel_fl"]["model"] = "M2006"
        self.write_yaml("bench", data)
        self.assertIn("custom_mybase.m2006_gear_ratio", self.run_qyg("check", "-m", "bench").stderr)
        tuning["custom_mybase"]["m2006_gear_ratio"] = 36
        tuning["custom_mybase"]["m2006_speed_pid"].update(kp=10, output_limit=1000)
        params.write_text(yaml.safe_dump(tuning))
        cli("check", "-m", "bench")
        cli("check", "-m", "single_board")
        cli("gen-modules", "gen", "-m", "single_board")
        task = (gen / "control_task_generated.cpp").read_text()
        self.assertIn("Chassis_Update();", task)
        self.assertIn("Shoot_Update();", task)
        self.assertNotIn("MyBase", task)
        self.assertNotIn("MyFeed", task)

    def test_gimbal_provider_and_input_phase(self) -> None:
        self.assertNotEqual(self.run_qyg("new", "app", "BadHead", "--template", "unknown").returncode, 0)
        self.assertFalse((self.root / "User_File/Application/Custom/BadHead").exists())
        for name, template in (("MyHead", "Gimbal.v1"), ("ReadInput", "input")):
            created = self.run_qyg("new", "app", name, "--template", template)
            self.assertEqual(created.returncode, 0, created.stderr)
        custom = self.root / "User_File/Application/Custom"
        head = custom / "MyHead/module.yaml"
        descriptor = {
            "name": "MyHead", "sources": ["MyHead.cpp"], "provides": ["Gimbal.v1"],
            "requires": {"motors": ["yaw", "pitch"], "motor_constraints": {
                key: {"driver": "DJIMotor", "models": ["GM6020"], "control_mode": "CURRENT"}
                for key in ("yaw", "pitch")}},
            "control": {"phase": "application"},
        }
        head.write_text(yaml.safe_dump(descriptor))
        inp = custom / "ReadInput/module.yaml"
        inp.write_text(inp.read_text().replace("period_ms: 1", "period_ms: 2"))
        data = self.make_gimbal_only_dict()
        data["peripherals"]["vtm"] = {"uart": "USART1", "type": "legacy"}
        data["apps"] = ["MyHead", "KeyboardInput", "Diagnostics", "ReadInput"]
        data["motors"] = {key: dict(driver="DJIMotor", model="GM6020", control_mode="CURRENT",
                                    bus="FDCAN3", id=i) for i, key in enumerate(("yaw", "pitch"), 6)}

        def resolve():
            self.write_yaml("bench", data)
            return qyg_modules.resolve_manifest(self.root, "bench")

        result = resolve()
        self.assertFalse(result.has_errors, result.diagnostics)
        self.assertIn("RobotCmd", result.active_apps)
        self.assertEqual(result.defines["GIMBAL"], 1)
        self.assertNotIn("User_File/Application/Gimbal/Gimbal.cpp", result.sources)
        self.assertIn("User_File/Application/Custom/MyHead/MyHead.cpp", result.sources)
        self.assertNotIn("DMMotor", result.active_drivers)
        task = qyg_modules._render_control_task_cpp(result)
        self.assertNotIn('"Gimbal.hpp"', task)
        self.assertEqual(task.count("MyHead_Init();"), 1)
        self.assertIn("if (!app_MyHead_initialized) Diagnostics_InitFailed();", task)
        calls = ["VisionInput_Update", "ReadInput_Update", "RobotCmd_Update", "MyHead_Update", "Diagnostics_Update"]
        for call in calls:
            self.assertEqual(task.count(call + "();"), 1)
        offsets = [task.index(call + "();") for call in calls]
        self.assertEqual(offsets, sorted(offsets))
        self.assertIn("++app_ReadInput_ticks >= 2U", task)

        data["peripherals"]["imu"] = False
        self.assertIn("peripherals.imu", str(resolve().diagnostics))
        data["peripherals"]["imu"] = True
        data["motors"]["yaw"]["control_mode"] = "VOLTAGE"
        self.assertIn("CURRENT", str(resolve().diagnostics))
        data["motors"]["yaw"]["control_mode"] = "CURRENT"
        data["apps"] = ["Gimbal", "MyHead"]
        self.assertIn("同时提供 Gimbal.v1", str(resolve().diagnostics))
        data["apps"] = ["ReadInput"]
        self.assertIn("RobotCmd", str(resolve().diagnostics))
        inp.write_text("name: ReadInput\nsources: [ReadInput.cpp]\nrequires: {capabilities: [Gimbal.v1]}\n")
        self.assertIn("Gimbal.v1", str(resolve().diagnostics))
        data["apps"] = ["MyHead", "ReadInput"]
        self.assertFalse(resolve().has_errors)
        data["apps"] = ["MyHead"]
        self.assertIn("RobotCmd", resolve().active_apps)
        for field, value, expected in [
            ("provides", ["Gimbal.v2"], "Gimbal.v2"),
            ("control", {"phase": "input"}, "application"),
            ("control", {"period_ms": 2}, "1 ms"),
            ("requires", {"motor_constraints": {"ghost": {}}}, "ghost"),
            ("requires", {"capabilities": ["Gimbal.v1"]}, "自身"),
        ]:
            head.write_text(yaml.safe_dump({**descriptor, field: value}))
            self.assertIn(expected, str(resolve().diagnostics))

    def test_gimbal_mit_drivers_and_explicit_motion_limits(self) -> None:
        data = self.make_gimbal_only_dict()
        data["motor_bindings"] = {"gimbal_pitch": "tilt"}
        del data["motors"]["gimbal_pitch"]
        data["motors"]["tilt"] = dict(driver="RobStrideMotor", bus="FDCAN1", id=3, model="RS02")
        self.write_yaml("bench", data)
        result = qyg_modules.resolve_manifest(self.root, "bench")
        result.raise_for_errors()
        self.assertEqual(result.active_drivers, {"DMMotor", "RobStrideMotor"})
        self.assertTrue(result.can_extended_effective["FDCAN1"])
        header = qyg_modules._render_board_motors_hpp(result)
        self.assertIn("gimbal_pitch = BoardMotorDriver::RobStrideMotor", header)
        self.assertIn("gimbal_yaw = BoardMotorDriver::DMMotor", header)

        def check():
            return self.run_qyg("check", "-m", "bench")

        self.assertIn("gimbal.pitch.rs_current_limit_a", check().stderr)
        self.assertIn("rs_timeout_ms", self.run_qyg("gen", "gen", "-m", "bench").stderr)
        params = self.root / "Config/robot_params.yaml"
        config = yaml.safe_load(params.read_text())
        pitch = config["gimbal"]["pitch"]
        pitch.update(rs_position_max_rad=12.57, rs_current_limit_a=1, rs_torque_limit_nm=0.5, rs_timeout_ms=20)
        params.write_text(yaml.safe_dump(config))
        result = check()
        self.assertEqual(result.returncode, 0, result.stderr)
        data["motors"]["gimbal_yaw"] = dict(driver="RobStrideMotor", bus="FDCAN1", id=4)
        self.write_yaml("bench", data)
        result = qyg_modules.resolve_manifest(self.root, "bench")
        result.raise_for_errors()
        self.assertEqual(result.active_drivers, {"RobStrideMotor"})
        self.assertIn("gimbal.yaw.rs_timeout_ms", check().stderr)
        config["gimbal"]["yaw"] = pitch.copy()
        params.write_text(yaml.safe_dump(config))
        result = check()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.run_qyg("new", "app", "MyHead", "--from", "Gimbal", "-m", "bench").returncode, 0)
        data["apps"] = ["MyHead"]
        self.write_yaml("bench", data)
        config = yaml.safe_load(params.read_text())
        config["custom_myhead"]["pitch"]["rs_timeout_ms"] = 0
        params.write_text(yaml.safe_dump(config))
        self.assertIn("custom_myhead.pitch.rs_timeout_ms", check().stderr)

    def test_chassis_drive_model_uses_resolved_wheel_and_own_pid(self) -> None:
        data = self.load_yaml("dual_chassis")
        data["motor_bindings"] = {"chassis_wheel_fl": "front_left"}
        data["motors"]["front_left"] = data["motors"].pop("chassis_wheel_fl")
        data["motors"]["front_left"]["model"] = "M2006"
        self.write_yaml("bench", data)
        result = qyg_modules.resolve_manifest(self.root, "bench")
        result.raise_for_errors()
        self.assertIn("User_File/Application/Chassis/Chassis.cpp", result.sources)
        self.assertIn("User_File/Application/Chassis/SwerveKinematics.cpp", result.sources)
        errors = self.run_qyg("check", "-m", "bench").stderr
        self.assertIn("chassis.m2006_gear_ratio", errors)
        self.assertIn("chassis.m2006_speed_pid.kp", errors)
        params = self.root / "Config/robot_params.yaml"
        config = yaml.safe_load(params.read_text())
        config["chassis"]["m2006_gear_ratio"] = 36
        pid = config["chassis"]["m2006_speed_pid"]
        pid.update(kp=10, output_limit=10001)
        params.write_text(yaml.safe_dump(config))
        self.assertIn("m2006_speed_pid.output_limit", self.run_qyg("gen", "gen", "-m", "bench").stderr)
        pid["output_limit"] = 1000
        params.write_text(yaml.safe_dump(config))
        check = self.run_qyg("check", "-m", "bench")
        self.assertEqual(check.returncode, 0, check.stderr)
        data["motors"]["chassis_steer_fl"]["model"] = "M2006"
        self.write_yaml("bench", data)
        self.assertIn("GM6020", self.run_qyg("check", "-m", "bench").stderr)

    def test_motor_roles_resolve_before_ownership_and_frame_checks(self) -> None:
        data = self.load_yaml("dual_gimbal")
        motors = data["motors"]
        motors["left"] = motors.pop("shoot_friction_left")
        data["motor_bindings"] = {
            "gimbal_yaw": "gimbal_pitch", "gimbal_pitch": "gimbal_yaw",
            "shoot_friction_left": "left",
        }

        def resolve():
            self.write_yaml("bench", data)
            return qyg_modules.resolve_manifest(self.root, "bench")

        resolved = resolve()
        self.assertFalse(resolved.has_errors, resolved.diagnostics)
        header = qyg_modules._render_board_motors_hpp(resolved)
        self.assertIn("kCount = 5U", header)
        self.assertIn("#define H7_HAS_APP_MOTOR_GIMBAL_YAW 1", header)
        self.assertIn("shoot_loader() { return BoardMotors::shoot_loader(); }", header)
        self.assertIn("gimbal_yaw() { return BoardMotors::gimbal_pitch(); }", header)
        self.assertIn("shoot_friction_left() { return BoardMotors::left(); }", header)
        data["motor_bindings"].pop("gimbal_pitch")
        self.assertIn("不能共用电机 motors.gimbal_pitch", str(resolve().diagnostics))
        data["motor_bindings"].pop("gimbal_yaw")
        resolve().raise_for_errors()
        self.assertIn("motor_bindings", self.run_qyg("diff", "dual_gimbal", "bench").stdout)
        motors["left"]["id"] = 6
        self.assertIn("同一 DJI 发送帧组", str(resolve().diagnostics))
        motors["left"]["id"] = 3
        data["motor_bindings"]["unused"] = "left"
        self.assertIn("motor_bindings.unused", str(resolve().diagnostics))
        for bad in ({"gimbal_yaw": "missing"}, {"class": "left"}, {"yaw": []}, ["yaw"]):
            data["motor_bindings"] = bad
            self.assertIn("motor_bindings", str(resolve().diagnostics))

    def test_motor_capability_follows_bound_device(self) -> None:
        self.assertEqual(self.run_qyg("new", "app", "TestArm").returncode, 0)
        path = self.root / "User_File/Application/Custom/TestArm/module.yaml"
        app = yaml.safe_load(path.read_text())
        rule = {"capabilities": ["mit"]}
        app["requires"] = {"motors": ["joint"], "motor_constraints": {"joint": rule}}
        data = self.make_gimbal_only_dict()
        data["apps"].append("TestArm")
        data["motor_bindings"] = {"joint": "arm"}
        arm = data["motors"]["arm"] = dict(driver="DMMotor", mode="MIT", bus="FDCAN3", id=1, feedback_id=17)

        def resolve():
            path.write_text(yaml.safe_dump(app))
            self.write_yaml("bench", data)
            return qyg_modules.resolve_manifest(self.root, "bench")

        resolve().raise_for_errors()
        arm["mode"] = "SPEED"
        self.assertIn("mit", str(resolve().diagnostics))
        data["motors"]["arm"] = dict(driver="RobStrideMotor", bus="FDCAN3", id=1)
        resolve().raise_for_errors()
        data["motor_bindings"]["joint"] = "gimbal_yaw"
        self.assertIn("不能共用电机", str(resolve().diagnostics))
        data["motor_bindings"]["joint"] = "arm"
        rule["capabilities"] = ["unknown"]
        self.assertIn("unknown", str(resolve().diagnostics))

    def test_custom_app_motor_and_source_bindings(self) -> None:
        self.assertEqual(self.run_qyg("new", "app", "TestArm").returncode, 0)
        path = self.root / "User_File/Application/Custom/TestArm"
        (path / "src").mkdir()
        (path / "src/relay.c").touch()
        (path / "module.yaml").write_text("""
name: TestArm
sources: [TestArm.cpp, src/relay.c]
requires:
  peripherals: [adc]
  motors: [elbow]
""")
        manifest = self.make_gimbal_only_dict()
        manifest["apps"].append("TestArm")
        manifest["motors"]["elbow"] = {"driver": "DJIMotor", "model": "M3508", "bus": "FDCAN3", "id": 1}
        self.write_yaml("bench", manifest)
        resolved = qyg_modules.resolve_manifest(self.root, "bench")
        self.assertFalse(resolved.has_errors, resolved.diagnostics)
        self.assertIn("DJIMotor", resolved.active_drivers)
        self.assertIn("User_File/Application/Custom/TestArm/src/relay.c", resolved.sources)
        task = qyg_modules._render_control_task_cpp(resolved)
        self.assertLess(task.index("Gimbal_Update();"), task.index("TestArm_Update();"))
        manifest["apps"].append("Shoot")
        manifest["motors"].update(self.load_yaml("dual_gimbal")["motors"])
        self.write_yaml("bench", manifest)
        resolved = qyg_modules.resolve_manifest(self.root, "bench")
        self.assertTrue(any("不能共用 DJI 发送帧" in d.message for d in resolved.diagnostics))

    def test_buzzer_music_is_independent_of_indicators(self) -> None:
        import qyg_bsp
        data = self.load_yaml("default")
        data["peripherals"].update(adc=False, indicators=False)
        self.write_yaml("silent", data)
        silent = qyg_modules.resolve_manifest(self.root, "silent")
        self.assertNotIn("Buzzer", silent.auto_deps)
        self.assertNotIn("Tim1msTask", silent.auto_deps)
        self.assertFalse(any("Buzzer" in source for source in silent.sources))
        self.assertEqual(silent.defines["H7_BUZZER_MUSIC"], 0)

        data["apps"] = ["BuzzerMusic"]
        self.write_yaml("startup", data)
        result = qyg_modules.resolve_manifest(self.root, "startup")
        self.assertFalse(result.has_errors, result.diagnostics)
        self.assertEqual(result.defines["H7_BUZZER_MUSIC"], 1)
        self.assertEqual(result.defines["H7_MOD_BUZZER"], 1)
        self.assertEqual(result.defines["H7_MOD_WS2812"], 0)
        self.assertEqual(result.defines["H7_MOD_KEY"], 0)
        self.assertIn(".buzzer = true,", qyg_modules._render_board_config_cpp(result))
        self.assertIn("TIM1msTask", qyg_modules._render_board_tasks_c(result))
        for suffix in ("bsp_buzzer.cpp", "BuzzerMusic.cpp", "TIM_1ms_Task.cpp"):
            self.assertEqual(sum(path.endswith(suffix) for path in result.sources), 1)
        props = qyg_bsp._parse_ioc_props(self.root / "H7_BSP.ioc")
        self.assertFalse(qyg_bsp.device_binding_errors(props, result.peripherals))
        props.pop("PB15.Signal")
        self.assertTrue(any("BUZZER__PWM" in msg for msg in qyg_bsp.device_binding_errors(props, result.peripherals)))
        legacy = qyg_modules.resolve_manifest(self.root, "single_board")
        self.assertEqual(legacy.defines["H7_MOD_BUZZER"], 1)
        self.assertEqual(legacy.defines["H7_BUZZER_MUSIC"], 0)
        self.assertFalse(any("BuzzerMusic" in path for path in legacy.sources))

    def test_onboard_groups_preserve_defaults_and_gate_outputs(self) -> None:
        data = self.load_yaml("default")
        p = data["peripherals"]

        def render() -> str:
            self.write_yaml("onboard", data)
            result = qyg_modules.resolve_manifest(self.root, "onboard")
            self.assertFalse(result.has_errors, result.diagnostics)
            return qyg_modules._render_board_config_cpp(result)

        p["indicators"] = True
        legacy = render()
        for name in ("dc24_0", "dc24_1", "dc5", "ws2812", "buzzer", "key"):
            self.assertIn(f".{name} = true,", legacy)
        self.assertIn(".ws2812_rgb = {0, 0, 0}", legacy)

        p.update(power_outputs=["dc24_1", "dc5"], indicator_devices=["key", "ws2812"], ws2812_rgb=[255, 0, 7])
        selected = render()
        self.assertIn(".dc24_0 = false,", selected)
        self.assertIn(".dc24_1 = true,", selected)
        self.assertIn(".dc5 = true,", selected)
        self.assertIn(".buzzer = false,", selected)
        self.assertIn(".ws2812_rgb = {255, 0, 7}", selected)
        p.update(power=False, indicators=False)
        disabled = render()
        for name in ("dc24_0", "dc24_1", "dc5", "ws2812", "buzzer", "key"):
            self.assertIn(f".{name} = false,", disabled)
        p.update(power=True, indicators=True, power_outputs=[], indicator_devices=["key"])
        self.assertIn(".dc5 = false,", render())
        result = qyg_modules.resolve_manifest(self.root, "onboard")
        self.assertEqual(result.defines["H7_MOD_KEY"], 1)
        self.assertEqual(result.defines["H7_MOD_WS2812"], 0)

    def test_onboard_rejects_bad_selections_and_rgb(self) -> None:
        for key, value in (("power_outputs", ["dc24"]), ("power_outputs", None),
                           ("indicator_devices", ["key", "key"]), ("indicator_devices", "ws2812"),
                           ("ws2812_rgb", [1, 2]), ("ws2812_rgb", [0, -1, 256]), ("ws2812_rgb", [True, 0, 0])):
            with self.subTest(key=key, value=value):
                data = self.load_yaml("default")
                data["peripherals"][key] = value
                self.write_yaml("bad", data)
                result = qyg_modules.resolve_manifest(self.root, "bad")
                self.assertTrue(any(d.severity == "error" and key in d.message for d in result.diagnostics))

    def make_gimbal_only_dict(self) -> dict:
        data = self.load_yaml("dual_gimbal")
        data["apps"] = ["Gimbal"]
        data["peripherals"]["board_transport"] = None
        data["peripherals"]["vtm"] = None
        data["motors"] = {
            "gimbal_yaw": data["motors"]["gimbal_yaw"],
            "gimbal_pitch": data["motors"]["gimbal_pitch"],
        }
        return data

    def test_bsp_inspect_manifest_errors(self) -> None:
        for flags in ([], ["--json"]):
            result = self.run_qyg("bsp", "inspect", "--manifest", "nonexistent", *flags)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("nonexistent", result.stderr)
            self.assertNotIn("Traceback", result.stderr)
        result = self.run_qyg("bsp", "inspect", "--manifest", "dual_gimbal", "--json")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(json.loads(result.stdout)["diagnostics"])

    def test_referee_protocol_selection(self) -> None:
        data = self.load_yaml("dual_gimbal")
        for name in ("default", "dual_gimbal", "dual_chassis", "single_board"):
            self.assertEqual(qyg_modules.resolve_manifest(self.root, name).defines["H7_REFEREE_PROTOCOL"], 2026)
        del data["peripherals"]["referee_protocol"]
        self.write_yaml("legacy", data)
        self.assertEqual(qyg_modules.resolve_manifest(self.root, "legacy").defines["H7_REFEREE_PROTOCOL"], 2026)
        data["peripherals"]["referee_protocol"] = 2027
        data["peripherals"]["vtm"] = {"uart": "USART1", "type": "new"}
        self.write_yaml("new", data)
        res = qyg_modules.resolve_manifest(self.root, "new")
        self.assertFalse(res.has_errors, [d.message for d in res.diagnostics])
        self.assertEqual(res.defines["H7_REFEREE_PROTOCOL"], 2027)
        self.assertEqual(res.defines["H7_VTM_TYPE_NEW"], 1)
        fragment = qyg_modules._render_cmake_fragment(res, self.root, self.root)
        (self.root / "h7_modules.cmake").write_text(fragment, encoding="utf-8")
        self.assertEqual(qyg_modules.parse_generated_cmake_fragment(self.root)["defines"]["H7_REFEREE_PROTOCOL"], 2027)

        # 2026 supports both legacy (115200) and new (921600) VTM.
        data["peripherals"]["referee_protocol"] = 2026
        data["peripherals"]["vtm"] = {"uart": "USART1", "type": "new"}
        self.write_yaml("vtm_26_new", data)
        res_26_new = qyg_modules.resolve_manifest(self.root, "vtm_26_new")
        self.assertFalse(res_26_new.has_errors, [d.message for d in res_26_new.diagnostics])
        self.assertEqual(res_26_new.defines["H7_VTM_TYPE_NEW"], 1)

        # RM2027 forbids legacy VTM.
        data["peripherals"]["referee_protocol"] = 2027
        data["peripherals"]["vtm"] = {"uart": "USART1", "type": "legacy"}
        self.write_yaml("vtm_27_legacy", data)
        res_27_legacy = qyg_modules.resolve_manifest(self.root, "vtm_27_legacy")
        self.assertTrue(res_27_legacy.has_errors)
        self.assertTrue(any("legacy" in d.message and "2027" in d.message for d in res_27_legacy.diagnostics))

        data["peripherals"]["vtm"] = {"uart": "USART1", "type": "new"}
        for invalid in (2025, "2027", None, 2027.0):
            data["peripherals"]["referee_protocol"] = invalid
            self.write_yaml("invalid", data)
            res = qyg_modules.resolve_manifest(self.root, "invalid")
            self.assertTrue(any("peripherals.referee_protocol" in d.message for d in res.diagnostics))

    def test_onboard_settings_defaults_and_generated_bindings(self) -> None:
        base = qyg_modules.resolve_manifest(self.root, "dual_chassis")
        self.assertEqual(base.defines["H7_ADC_PERIOD_MS"], 10)
        self.assertIn("TIM1msTask", qyg_modules._render_board_tasks_c(base))
        self.assertEqual(base.peripherals["imu_config"]["tau_accel_s"], 3.0)
        self.assertEqual(base.peripherals["flash_config"]["timeout_ms"], 5000)
        self.assertEqual(base.peripherals["usb_debug_config"]["channels"], ["yaw", "pitch", "roll"])
        self.assertNotIn("Debug_IMU_Data", qyg_modules._render_board_config_cpp(base))

        data = self.load_yaml("dual_chassis")
        p = data["peripherals"]
        p.update(imu=True, flash=True, usb_debug=True,
                 imu_config={"tau_accel_s": 2, "motion_bias": False},
                 flash_config={"mode": "memory_mapped", "timeout_ms": 750},
                 adc_config={"period_ms": 25, "vref_v": 3.2, "divider_ratio": 10},
                 usb_debug_config={"frequency_hz": 125, "channels": ["gyro_z", "yaw"]})
        self.write_yaml("custom", data)
        res = qyg_modules.resolve_manifest(self.root, "custom")
        self.assertFalse(res.has_errors, [d.message for d in res.diagnostics])
        self.assertEqual(res.defines["H7_ADC_PERIOD_MS"], 25)
        cpp = qyg_modules._render_board_config_cpp(res)
        for expected in (".imu_tau_accel_s = 2.0f", ".imu_motion_bias = false", ".imu_rest_bias = true",
                         ".flash_memory_mapped = true", ".flash_timeout_ms = 750U", ".adc_vref_v = 3.2f",
                         ".adc_divider_ratio = 10.0f", ".usb_period_ms = 8U", ".usb_channel_count = 2U",
                         "&Debug_IMU_Data.Corrected_Gyro_Z_rad_s, &Debug_IMU_Data.Euler_Yaw_rad"):
            self.assertIn(expected, cpp)

        p.update(imu=False, flash=False, usb_debug=False, adc=False)
        self.write_yaml("disabled", data)
        off = qyg_modules.resolve_manifest(self.root, "disabled")
        self.assertEqual(off.defines["H7_ADC_PERIOD_MS"], 0)
        self.assertNotIn("TIM1msTask", qyg_modules._render_board_tasks_c(off))
        self.assertNotIn("Debug_IMU_Data", qyg_modules._render_board_config_cpp(off))

    def test_indicator_timing_and_extended_imu_settings(self) -> None:
        data = self.load_yaml("dual_gimbal")
        base = qyg_modules.resolve_manifest(self.root, "dual_gimbal")
        self.assertEqual(base.defines["H7_LED_PERIOD_MS"], 10)
        self.assertEqual(base.defines["H7_KEY_PERIOD_MS"], 50)
        self.assertIn(".buzzer_hz = 4000U", qyg_modules._render_board_config_cpp(base))
        data["peripherals"].update(
            indicators_config={"key_period_ms": 8, "led_period_ms": 20, "buzzer_hz": 1500},
            imu_config={"rest_filter_s": 0.25, "rest_gyro_deg_s": 3, "rest_accel_m_s2": 0.3, "bias_clip_deg_s": 1},
            usb_debug_config={"channels": ["quat_w", "bias_z", "dt"]})
        self.write_yaml("timing", data)
        res = qyg_modules.resolve_manifest(self.root, "timing")
        self.assertFalse(res.has_errors, [d.message for d in res.diagnostics])
        self.assertEqual(res.defines["H7_LED_PERIOD_MS"], 20)
        self.assertEqual(res.defines["H7_KEY_PERIOD_MS"], 8)
        cpp = qyg_modules._render_board_config_cpp(res)
        for field in (".buzzer_hz = 1500U", ".imu_rest_filter_s = 0.25f", ".imu_rest_gyro_deg_s = 3.0f",
                      ".imu_rest_accel_m_s2 = 0.3f", ".imu_bias_clip_deg_s = 1.0f",
                      "&Debug_IMU_Data.Quaternion_W, &Debug_IMU_Data.VQF_Gyro_Bias_Z_rad_s, &Debug_IMU_Data.D_T_s"):
            self.assertIn(field, cpp)
        debug = (REPO_ROOT / "User_File/System/debug/sys_debug.h").read_text()
        for member in qyg_modules.USB_CHANNELS.values():
            self.assertIn(f"float {member};", debug)

    def test_reject_invalid_onboard_settings_even_when_disabled(self) -> None:
        for key, value in [
            ("indicators_config", {"key_period_ms": 0}), ("indicators_config", {"led_period_ms": 1.5}),
            ("indicators_config", {"buzzer_hz": 0}), ("imu_config", {"rest_filter_s": -1}),
            ("imu_config", None), ("imu_config", {"typo": True}), ("imu_config", {"motion_bias": 1}),
            ("imu_config", {"rest_min_s": float("nan")}), ("adc_config", {"vref_v": True}),
            ("adc_config", {"period_ms": 51}), ("adc_config", {"period_ms": 1.5}),
            ("flash_config", {"mode": "other"}), ("flash_config", {"timeout_ms": 0}),
            ("usb_debug_config", {"channels": []}), ("usb_debug_config", {"channels": ["yaw", "yaw"]}),
            ("usb_debug_config", {"channels": ["other"]}), ("usb_debug_config", {"frequency_hz": 333}),
            ("usb_debug_config", {"frequency_hz": True}),
        ]:
            with self.subTest(key=key, value=value):
                data = self.load_yaml("dual_chassis")
                data["peripherals"][key] = value
                self.write_yaml("invalid", data)
                res = qyg_modules.resolve_manifest(self.root, "invalid")
                self.assertTrue(any(f"peripherals.{key}" in d.message for d in res.diagnostics))

    def test_supercap_and_usb_debug_optional_peripherals(self) -> None:
        # Default manifest: SuperCap and EricTool/UsbTelemetry are NOT compiled.
        gen_def = self.root / "gen_def"
        res_def = qyg_modules.generate_module_artifacts(self.root, "default", gen_def)
        self.assertFalse(res_def.has_errors, [d.message for d in res_def.diagnostics])
        self.assertEqual(res_def.defines["H7_MOD_SUPERCAP"], 0)
        self.assertEqual(res_def.defines["H7_MOD_USB_DEBUG"], 0)
        cmake_def = (gen_def / "h7_modules.cmake").read_text(encoding="utf-8")
        ctrl_def = (gen_def / "control_task_generated.cpp").read_text(encoding="utf-8")
        self.assertNotIn("super_cap.cpp", cmake_def)
        self.assertNotIn("dvc_erictool.cpp", cmake_def)
        self.assertNotIn("TransportTask.cpp", cmake_def)
        self.assertNotIn("SuperCap_Init", ctrl_def)

        # Enable SuperCap on FDCAN1 + usb_debug=true
        d = self.load_yaml("dual_chassis")
        d["peripherals"]["supercap"] = {"bus": "FDCAN1"}
        d["peripherals"]["usb_debug"] = True
        self.write_yaml("chassis_sc", d)
        gen_sc = self.root / "gen_sc"
        res_sc = qyg_modules.generate_module_artifacts(self.root, "chassis_sc", gen_sc)
        self.assertFalse(res_sc.has_errors, [d.message for d in res_sc.diagnostics])
        self.assertEqual(res_sc.defines["H7_MOD_SUPERCAP"], 1)
        self.assertEqual(res_sc.defines["H7_MOD_USB_DEBUG"], 1)
        cmake_sc = (gen_sc / "h7_modules.cmake").read_text(encoding="utf-8")
        ctrl_sc = (gen_sc / "control_task_generated.cpp").read_text(encoding="utf-8")
        bc_sc = (gen_sc / "board_config_generated.cpp").read_text(encoding="utf-8")
        self.assertIn("super_cap.cpp", cmake_sc)
        self.assertIn("dvc_erictool.cpp", cmake_sc)
        self.assertIn("TransportTask.cpp", cmake_sc)
        self.assertIn("SuperCap_Init(BoardConfig_Get().supercap_bus);", ctrl_sc)
        self.assertIn(".supercap_bus = &hfdcan1,", bc_sc)

    def test_custom_motors_auto_drivers_extended_can_and_codegen(self) -> None:
        # Custom developer board: NO built-in apps, only peripherals + custom LK / VESC / RobStride motors!
        d = self.load_yaml("default")
        d["peripherals"]["supercap"] = {"bus": "FDCAN1"}
        d["motors"] = {
            "arm_joint": {"driver": "LKMotor", "bus": "FDCAN1", "id": 1},
            "flywheel": {"driver": "VESCMotor", "bus": "FDCAN2", "id": 12},
            "leg_hip": {"driver": "RobStrideMotor", "bus": "FDCAN3", "id": 5, "model": "RS02", "host_id": 0xFD},
        }
        d["motor_drivers"] = ["DMMotor"]  # extra standalone driver for bring-up testing
        self.write_yaml("custom_bot", d)

        gen_dir = self.root / "gen_custom_bot"
        res = qyg_modules.generate_module_artifacts(self.root, "custom_bot", gen_dir)
        self.assertFalse(res.has_errors, [diag.message for diag in res.diagnostics])
        # Auto-derived drivers + extra standalone driver
        self.assertEqual(res.auto_drivers, ["LKMotor", "RobStrideMotor", "VESCMotor"])
        self.assertEqual(res.active_drivers, {"DMMotor", "LKMotor", "RobStrideMotor", "VESCMotor"})
        # Extended CAN automatically enabled on FDCAN2 & FDCAN3, remains off on FDCAN1
        self.assertEqual(res.defines["H7_CAN1_EXTENDED"], 0)
        self.assertEqual(res.defines["H7_CAN2_EXTENDED"], 1)
        self.assertEqual(res.defines["H7_CAN3_EXTENDED"], 1)
        self.assertEqual(res.defines["H7_HAS_LK_MOTOR"], 1)
        self.assertEqual(res.defines["H7_HAS_VESC_MOTOR"], 1)
        self.assertEqual(res.defines["H7_HAS_ROBSTRIDE_MOTOR"], 1)
        self.assertEqual(res.defines["H7_HAS_DM_MOTOR"], 1)
        self.assertEqual(res.defines["H7_HAS_DJI_MOTOR"], 0)

        motors_hpp = (gen_dir / "board_motors_generated.hpp").read_text(encoding="utf-8")
        self.assertIn("#define H7_HAS_MOTOR_ARM_JOINT 1", motors_hpp)
        self.assertIn("#define H7_HAS_MOTOR_FLYWHEEL 1", motors_hpp)
        self.assertIn("#define H7_HAS_MOTOR_LEG_HIP 1", motors_hpp)
        self.assertIn("inline const BoardMotorBinding &arm_joint()", motors_hpp)
        self.assertIn("BoardMotorDriver::LKMotor", motors_hpp)
        self.assertIn("BoardRobStrideModel::RS02", motors_hpp)

        # Explicitly forcing can_extended.FDCAN2=false with VESCMotor on FDCAN2 must fail.
        d["peripherals"]["can_extended"] = {"FDCAN2": False}
        self.write_yaml("custom_bot_bad_ext", d)
        res_bad = qyg_modules.resolve_manifest(self.root, "custom_bot_bad_ext")
        self.assertTrue(res_bad.has_errors)
        self.assertTrue(any("扩展帧" in diag.message for diag in res_bad.diagnostics))

    def test_builtin_motor_modes_and_group_ownership(self) -> None:
        data = self.load_yaml("dual_gimbal")
        data["motors"]["gimbal_pitch"]["mode"] = "SPEED"
        data["motors"]["shoot_loader"]["id"] = 1  # Same TX group as the two friction motors.
        self.write_yaml("invalid_groups", data)
        res = qyg_modules.resolve_manifest(self.root, "invalid_groups")
        errors = [d.message for d in res.diagnostics if d.severity == "error"]
        self.assertTrue(any("gimbal_pitch" in e and "MIT" in e for e in errors), errors)
        self.assertTrue(any("拨弹盘" in e and "摩擦轮" in e for e in errors), errors)
        data["motors"]["gimbal_pitch"]["mode"] = "MIT"
        data["motors"]["shoot_loader"]["bus"] = "FDCAN2"
        self.write_yaml("split_groups", data)
        self.assertFalse(qyg_modules.resolve_manifest(self.root, "split_groups").has_errors)

    def test_robstride_ids_match_driver(self) -> None:
        data = self.load_yaml("default")
        for node, host, valid in ((1, 1, False), (1, 254, False), (1, 255, False), (253, 0, True)):
            with self.subTest(node=node, host=host):
                data["motors"] = {"arm": {"driver": "RobStrideMotor", "bus": "FDCAN1", "id": node, "host_id": host}}
                self.write_yaml("rs", data)
                self.assertEqual(qyg_modules.resolve_manifest(self.root, "rs").has_errors, not valid)

    def test_can_cross_direction_conflicts(self) -> None:
        data = self.load_yaml("default")
        data["peripherals"]["supercap"] = {"bus": "FDCAN1"}
        data["motors"] = {
            "arm": {"driver": "DMMotor", "bus": "FDCAN1", "id": 0x51, "feedback_id": 0x61},
            "lk": {"driver": "LKMotor", "bus": "FDCAN2", "id": 1, "mode": "BROADCAST"},
            "joint": {"driver": "DMMotor", "bus": "FDCAN2", "id": 0x88, "feedback_id": 2, "mode": "SPEED"},
        }
        self.write_yaml("cross", data)
        res = qyg_modules.resolve_manifest(self.root, "cross")
        for can_id in ("0x051", "0x061", "0x288"):
            self.assertTrue(any(can_id in d.message for d in res.diagnostics), can_id)

    def test_can_id_conflict_detection(self) -> None:
        # 1. DJI M3508 id=5 (RX 0x205) vs GM6020 id=1 (RX 0x205) on same bus
        d = self.load_yaml("default")
        d["motors"] = {
            "m1": {"driver": "DJIMotor", "model": "M3508", "bus": "FDCAN1", "id": 5},
            "m2": {"driver": "DJIMotor", "model": "GM6020", "bus": "FDCAN1", "id": 1},
        }
        self.write_yaml("cid_dji_rx", d)
        res = qyg_modules.resolve_manifest(self.root, "cid_dji_rx")
        self.assertTrue(any("0x205" in diag.message for diag in res.diagnostics))

        # 2. DJI M3508 id=5 (TX 0x1FF slot 0) vs GM6020 VOLTAGE id=1 (TX 0x1FF slot 0)
        d = self.load_yaml("default")
        d["motors"] = {
            "m1": {"driver": "DJIMotor", "model": "M3508", "bus": "FDCAN1", "id": 5},
            "m2": {"driver": "DJIMotor", "model": "GM6020", "control_mode": "VOLTAGE", "bus": "FDCAN1", "id": 1},
        }
        self.write_yaml("cid_dji_slot", d)
        res = qyg_modules.resolve_manifest(self.root, "cid_dji_slot")
        self.assertTrue(any("0x1FF" in diag.message and "slot=0" in diag.message for diag in res.diagnostics))

        # 3. LKMotor id=1 (0x141) vs BoardTransport ChassisCmd (0x141) on same bus
        d = self.load_yaml("default")
        d["peripherals"]["remote"] = {"uart": "UART5", "protocol": "sbus"}
        d["peripherals"]["board_transport"] = {"bus": "FDCAN2", "send": ["ChassisCmd"], "receive": []}
        d["motors"] = {"lk1": {"driver": "LKMotor", "bus": "FDCAN2", "id": 1}}
        self.write_yaml("cid_lk_transport", d)
        res = qyg_modules.resolve_manifest(self.root, "cid_lk_transport")
        self.assertTrue(any("0x141" in diag.message for diag in res.diagnostics))

        # 4. DMMotor feedback_id=0x051 vs SuperCap RX 0x051, and id=0x061 (MIT TX) vs SuperCap TX 0x061
        d = self.load_yaml("default")
        d["peripherals"]["supercap"] = {"bus": "FDCAN1"}
        d["motors"] = {
            "dm1": {"driver": "DMMotor", "bus": "FDCAN1", "id": 0x61, "feedback_id": 0x051, "mode": "MIT"},
        }
        self.write_yaml("cid_dm_sc", d)
        res = qyg_modules.resolve_manifest(self.root, "cid_dm_sc")
        self.assertTrue(any("0x051" in diag.message for diag in res.diagnostics))
        self.assertTrue(any("0x061" in diag.message for diag in res.diagnostics))

        # 5. Duplicate VESC ID on same bus
        d = self.load_yaml("default")
        d["motors"] = {
            "v1": {"driver": "VESCMotor", "bus": "FDCAN2", "id": 7},
            "v2": {"driver": "VESCMotor", "bus": "FDCAN2", "id": 7},
        }
        self.write_yaml("cid_vesc", d)
        res = qyg_modules.resolve_manifest(self.root, "cid_vesc")
        self.assertTrue(any("扩展帧电机节点冲突" in diag.message for diag in res.diagnostics))

    def test_manifest_schema_sync_check_and_modeline_preserved(self) -> None:
        modeline = qyg_modules.MANIFEST_SCHEMA_HEADER
        for name in ("default", "dual_gimbal", "dual_chassis", "single_board"):
            first_line = (self.root / f"Config/modules/{name}.yaml").read_text(encoding="utf-8").splitlines()[0]
            self.assertEqual(first_line, modeline, name)

        schema_path = self.root / qyg_modules.MANIFEST_SCHEMA_REL
        schema_obj = json.loads(schema_path.read_text(encoding="utf-8"))
        self.assertEqual(schema_obj["$schema"], "http://json-schema.org/draft-07/schema#")
        self.assertFalse(schema_obj["additionalProperties"])
        app_consts = {item["const"] for item in schema_obj["properties"]["apps"]["items"]["oneOf"]}
        drv_consts = {item["const"] for item in schema_obj["properties"]["motor_drivers"]["items"]["oneOf"]}
        bt_props = schema_obj["properties"]["peripherals"]["properties"]["board_transport"]["oneOf"][1]["properties"]
        msg_consts = {item["const"] for item in bt_props["send"]["items"]["oneOf"]}
        self.assertEqual(app_consts, set(qyg_modules.app_registry(self.root)))
        self.assertEqual(drv_consts, set(qyg_modules.MOTOR_DRIVERS))
        self.assertEqual(msg_consts, set(qyg_modules.TRANSPORT_MESSAGES))
        can_enum = bt_props["bus"]["enum"]
        uart_enum = schema_obj["properties"]["peripherals"]["properties"]["remote"]["oneOf"][1]["properties"]["uart"]["enum"]
        self.assertEqual(can_enum, ["FDCAN1", "FDCAN2", "FDCAN3"])
        self.assertIn("UART5", uart_enum)
        self.assertIn("USART1", uart_enum)

        # qyg remove/add preserves the schema modeline and leading description comment.
        self.assertEqual(self.run_qyg("select", "dual_gimbal").returncode, 0)
        self.assertEqual(self.run_qyg("remove", "Shoot").returncode, 0)
        lines_after_rm = (self.root / "Config/modules/dual_gimbal.yaml").read_text(encoding="utf-8").splitlines()
        self.assertEqual(lines_after_rm[0], modeline)
        self.assertTrue(lines_after_rm[1].startswith("# 双板云台端清单"))
        self.assertEqual(self.run_qyg("add", "Shoot").returncode, 0)
        lines_after_add = (self.root / "Config/modules/dual_gimbal.yaml").read_text(encoding="utf-8").splitlines()
        self.assertEqual(lines_after_add[0], modeline)
        self.assertTrue(lines_after_add[1].startswith("# 双板云台端清单"))

        # Corrupting or deleting the schema fails qyg check; qyg sync restores it.
        schema_path.write_text("{}\n", encoding="utf-8")
        stale_res = self.run_qyg("check")
        self.assertNotEqual(stale_res.returncode, 0)
        self.assertIn("qyg sync", stale_res.stderr)

        schema_path.unlink()
        missing_res = self.run_qyg("check")
        self.assertNotEqual(missing_res.returncode, 0)
        self.assertIn("qyg sync", missing_res.stderr)

        sync_res = self.run_qyg("sync")
        self.assertEqual(sync_res.returncode, 0, sync_res.stderr)
        self.assertTrue(schema_path.is_file())
        self.assertEqual(self.run_qyg("check").returncode, 0)

    def test_new_manifest_and_custom_params_flow(self) -> None:
        create_res = self.run_qyg(
            "new",
            "manifest",
            "bench",
            "--from",
            "dual_gimbal",
            "--params",
            "Config/params/bench.yaml",
            "--select",
        )
        self.assertEqual(create_res.returncode, 0, create_res.stderr)
        self.assertIn("qyg sync", create_res.stdout)

        dup_res = self.run_qyg("new", "manifest", "bench")
        self.assertNotEqual(dup_res.returncode, 0)
        self.assertIn("已存在", dup_res.stderr)

        bench_params = self.root / "Config/params/bench.yaml"
        default_params_before = (self.root / "Config/robot_params.yaml").read_text(encoding="utf-8")
        sync_res = self.run_qyg("sync")
        self.assertEqual(sync_res.returncode, 0, sync_res.stderr)
        self.assertTrue(bench_params.is_file())
        bench_text = bench_params.read_text(encoding="utf-8")
        self.assertTrue(bench_text.splitlines()[0].startswith("# yaml-language-server: $schema=../robot_params.schema.json"))

        bench_params.write_text(bench_text.replace("yaw_angle_kp: 8.0", "yaw_angle_kp: 12.5", 1), encoding="utf-8")
        self.assertEqual(self.run_qyg("check").returncode, 0)
        self.assertEqual(self.run_qyg("gen", "out_bench").returncode, 0)
        gimbal_hpp = (self.root / "out_bench/gimbal_config_values.hpp").read_text(encoding="utf-8")
        self.assertIn("cfg.yaw_angle_kp = {12.5f}", gimbal_hpp)
        self.assertIn("Config/params/bench.yaml", gimbal_hpp)

        self.assertEqual(self.run_qyg("gen-modules", "mod_bench").returncode, 0)
        cmake_frag = (self.root / "mod_bench/h7_modules.cmake").read_text(encoding="utf-8")
        self.assertIn('set(H7_ROBOT_PARAMS "${CMAKE_SOURCE_DIR}/Config/params/bench.yaml")', cmake_frag)
        self.assertEqual((self.root / "Config/robot_params.yaml").read_text(encoding="utf-8"), default_params_before)

    def test_qyg_diff_manifests_and_params(self) -> None:
        m_diff = self.run_qyg("diff", "dual_gimbal", "dual_chassis")
        self.assertEqual(m_diff.returncode, 0, m_diff.stderr)
        self.assertIn("diff manifest: dual_gimbal -> dual_chassis", m_diff.stdout)
        self.assertIn("- Gimbal", m_diff.stdout)
        self.assertIn("+ Chassis", m_diff.stdout)
        self.assertIn("~ board_transport.bus: FDCAN2 -> FDCAN3", m_diff.stdout)

        self.assertEqual(
            self.run_qyg("new", "manifest", "comp", "--from", "dual_gimbal", "--params", "Config/params/comp.yaml").returncode,
            0,
        )
        self.assertEqual(self.run_qyg("sync", "--manifest", "comp").returncode, 0)
        comp_params = self.root / "Config/params/comp.yaml"
        comp_params.write_text(
            comp_params.read_text(encoding="utf-8").replace("yaw_angle_kp: 8.0", "yaw_angle_kp: 10.25", 1),
            encoding="utf-8",
        )
        mc_diff = self.run_qyg("diff", "dual_gimbal", "comp")
        self.assertEqual(mc_diff.returncode, 0, mc_diff.stderr)
        self.assertIn("params_file: Config/robot_params.yaml -> Config/params/comp.yaml", mc_diff.stdout)
        self.assertIn("gimbal.yaw_angle_kp: 8.0 -> 10.25", mc_diff.stdout)

        base_params = self.root / "Config/robot_params.yaml"
        comment_only = self.root / "Config/params/comment_only.yaml"
        comment_only.write_text(base_params.read_text(encoding="utf-8") + "\n# trailing comment\n", encoding="utf-8")
        same_diff = self.run_qyg("diff", str(base_params), str(comment_only))
        self.assertEqual(same_diff.returncode, 0, same_diff.stderr)
        self.assertIn("无差异", same_diff.stdout)

        array_mod = self.root / "Config/params/array_mod.yaml"
        array_mod.write_text(
            base_params.read_text(encoding="utf-8").replace(
                "steer_offset_deg: [0.0, 0.0, 0.0, 0.0]",
                "steer_offset_deg: [0.0, 73.25, 0.0, 0.0]",
                1,
            ),
            encoding="utf-8",
        )
        arr_diff = self.run_qyg("diff", str(base_params), str(array_mod))
        self.assertEqual(arr_diff.returncode, 0, arr_diff.stderr)
        self.assertIn("chassis.steer_offset_deg[1]: 0.0 -> 73.25", arr_diff.stdout)
        self.assertNotIn("steer_offset_deg[0]", arr_diff.stdout)

    def test_starter_manifests_are_valid(self) -> None:
        for name in ("default", "dual_gimbal", "dual_chassis", "single_board"):
            with self.subTest(manifest=name):
                res = qyg_modules.generate_module_artifacts(self.root, name, self.root / f"gen_{name}")
                self.assertFalse(res.has_errors, [d.message for d in res.diagnostics])
                cmake_text = (self.root / f"gen_{name}/h7_modules.cmake").read_text(encoding="utf-8")
                self.assertIn(f'set(H7_ACTIVE_MANIFEST "{name}")', cmake_text)
                self.assertTrue((self.root / f"gen_{name}/board_motors_generated.hpp").is_file())

    def test_select_add_remove_list_independent_manifests(self) -> None:
        self.write_yaml("gimbal_only", self.make_gimbal_only_dict())
        self.assertEqual(self.run_qyg("select", "gimbal_only").returncode, 0)
        listed = self.run_qyg("list")
        self.assertEqual(listed.returncode, 0, listed.stderr)
        self.assertIn("Active manifest: gimbal_only", listed.stdout)
        self.assertIn("Apps:\n  - Gimbal", listed.stdout)
        self.assertIn("DMMotor", listed.stdout)
        self.assertIn("(auto)", listed.stdout)
        self.assertIn("Auto dependencies:", listed.stdout)
        self.assertIn("RobotCmd", listed.stdout)
        self.assertIn("IMU", listed.stdout)

        custom = self.load_yaml("dual_gimbal")
        self.write_yaml("custom_test", custom)
        before_dual = (self.root / "Config/modules/dual_gimbal.yaml").read_text(encoding="utf-8")

        self.assertEqual(self.run_qyg("select", "custom_test").returncode, 0)
        rm_res = self.run_qyg("remove", "Shoot")
        self.assertEqual(rm_res.returncode, 0, rm_res.stderr)
        self.assertEqual((self.root / "Config/modules/dual_gimbal.yaml").read_text(encoding="utf-8"), before_dual)

        gen_dir = self.root / "gen_custom"
        gen_res = self.run_qyg("gen-modules", str(gen_dir))
        self.assertEqual(gen_res.returncode, 0, gen_res.stderr)
        cmake_text = (gen_dir / "h7_modules.cmake").read_text(encoding="utf-8")
        control_text = (gen_dir / "control_task_generated.cpp").read_text(encoding="utf-8")
        for source in ("Shoot.cpp", "ShootFrictionDji.cpp", "ShootLoaderDji.cpp"):
            self.assertNotIn(source, cmake_text)
        self.assertIn("SHOOT=0", cmake_text)
        self.assertNotIn("Shoot_Init", control_text)
        self.assertNotIn("Shoot_Update", control_text)
        self.assertIn("RobotCmd_Init(gimbal_output.Bind(), chassis_output.Bind(), shoot_output.Bind(), false)", control_text)

        add_res = self.run_qyg("add", "Shoot")
        self.assertEqual(add_res.returncode, 0, add_res.stderr)
        self.assertEqual(self.run_qyg("gen-modules", str(gen_dir)).returncode, 0)
        cmake_text = (gen_dir / "h7_modules.cmake").read_text(encoding="utf-8")
        for source in ("Shoot.cpp", "ShootFrictionDji.cpp", "ShootLoaderDji.cpp"):
            self.assertIn(source, cmake_text)
        self.assertIn("SHOOT=1", cmake_text)

    def test_gimbal_missing_or_wrong_motor_fails_without_modifying_yaml(self) -> None:
        data = self.make_gimbal_only_dict()
        data["motors"]["gimbal_yaw"] = {"driver": "DJIMotor", "model": "M3508", "bus": "FDCAN1", "id": 1}
        path = self.write_yaml("gimbal_bad_motor", data)
        before = path.read_text(encoding="utf-8")

        self.run_qyg("select", "gimbal_bad_motor")
        check_res = self.run_qyg("check")
        self.assertNotEqual(check_res.returncode, 0)
        self.assertIn("DMMotor", check_res.stderr)
        self.assertIn("gimbal_yaw", check_res.stderr)

        gen_res = self.run_qyg("gen-modules", str(self.root / "gen_bad"))
        self.assertNotEqual(gen_res.returncode, 0)
        self.assertEqual(path.read_text(encoding="utf-8"), before)

    def test_validation_blocks_errors(self) -> None:
        # 1. KeyboardInput without Gimbal
        d = self.load_yaml("default")
        d["apps"] = ["KeyboardInput"]
        d["peripherals"]["vtm"] = {"uart": "USART1"}
        d["peripherals"]["remote"] = {"uart": "UART5", "protocol": "sbus"}
        self.write_yaml("err_kbd", d)
        res = qyg_modules.resolve_manifest(self.root, "err_kbd")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("Gimbal" in diag.message for diag in res.diagnostics))

        # 2. UART conflict
        d = self.load_yaml("single_board")
        d["peripherals"]["remote"]["uart"] = "USART1"
        self.write_yaml("err_uart", d)
        res = qyg_modules.resolve_manifest(self.root, "err_uart")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("串口冲突" in diag.message for diag in res.diagnostics))

        # 3. Duplicate local publisher for ChassisCmd (RobotCmd + board_transport.receive[ChassisCmd])
        d = self.load_yaml("dual_chassis")
        d["apps"] = ["Chassis", "RobotCmd"]
        d["peripherals"]["remote"] = {"uart": "UART5", "protocol": "sbus"}
        self.write_yaml("err_dup_cmd", d)
        res = qyg_modules.resolve_manifest(self.root, "err_dup_cmd")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("Chassis_Command_Topic" in diag.message and "重复发布者" in diag.message for diag in res.diagnostics))

        # 4. Duplicate local publisher for ChassisFeedback
        d = self.load_yaml("dual_chassis")
        d["peripherals"]["board_transport"]["send"] = []
        d["peripherals"]["board_transport"]["receive"] = ["ChassisCmd", "ChassisFeedback"]
        self.write_yaml("err_dup_fb", d)
        res = qyg_modules.resolve_manifest(self.root, "err_dup_fb")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("Chassis_Feedback_Topic" in diag.message and "重复发布者" in diag.message for diag in res.diagnostics))

        # 5. Unknown transport message
        d = self.load_yaml("dual_chassis")
        d["peripherals"]["board_transport"]["receive"] = ["UnknownMsg"]
        self.write_yaml("err_unknown_msg", d)
        res = qyg_modules.resolve_manifest(self.root, "err_unknown_msg")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("UnknownMsg" in diag.message for diag in res.diagnostics))

        # 6. Loopback message in both send and receive
        d = self.load_yaml("dual_gimbal")
        d["peripherals"]["board_transport"]["receive"] = ["ChassisCmd"]
        self.write_yaml("err_loopback", d)
        res = qyg_modules.resolve_manifest(self.root, "err_loopback")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("自环" in diag.message for diag in res.diagnostics))

        # 7. ChassisFeedback send without Chassis
        d = self.load_yaml("default")
        d["peripherals"]["board_transport"] = {"bus": "FDCAN3", "send": ["ChassisFeedback"], "receive": []}
        self.write_yaml("err_fb_no_chassis", d)
        res = qyg_modules.resolve_manifest(self.root, "err_fb_no_chassis")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("Chassis" in diag.message for diag in res.diagnostics))

        # 8. Chassis without any local ChassisCmd publisher
        d = self.load_yaml("dual_chassis")
        d["peripherals"]["board_transport"] = None
        self.write_yaml("err_chassis_no_cmd", d)
        res = qyg_modules.resolve_manifest(self.root, "err_chassis_no_cmd")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("ChassisCmd" in diag.message for diag in res.diagnostics))

        # 9. Chassis wheel motors split across two buses (violates single DJI TX group)
        d = self.load_yaml("dual_chassis")
        d["motors"]["chassis_wheel_rr"]["bus"] = "FDCAN3"
        self.write_yaml("err_chassis_group", d)
        res = qyg_modules.resolve_manifest(self.root, "err_chassis_group")
        self.assertTrue(res.has_errors)
        self.assertTrue(any("底盘行走轮组" in diag.message for diag in res.diagnostics))

    def enable_fd(self, index: int, mode: str = "FDCAN_FRAME_FD_NO_BRS") -> None:
        ioc = self.root / "H7_BSP.ioc"
        ioc.write_text(ioc.read_text() + f"\nFDCAN{index}.FrameFormat={mode}\n")
        source = self.root / "Core/Src/fdcan.c"
        source.write_text(source.read_text().replace(
            f"hfdcan{index}.Init.FrameFormat = FDCAN_FRAME_CLASSIC;",
            f"hfdcan{index}.Init.FrameFormat = {mode};",
        ))

    def test_fd_requires_cubemx_and_generated_code(self) -> None:
        data = self.load_yaml("dual_chassis")
        p = data["peripherals"]
        p["board_transport"]["fd"] = True
        self.write_yaml("fd", data)

        def check_error(message: str) -> None:
            result = qyg_modules.resolve_manifest(self.root, "fd")
            self.assertTrue(any(message in d.message for d in result.diagnostics), result.diagnostics)

        check_error("CubeMX")
        source = self.root / "Core/Src/fdcan.c"
        classic = source.read_text()
        self.enable_fd(3)
        generated = source.read_text()
        source.write_text(classic)
        check_error("重新生成代码")
        source.write_text(generated)
        res = qyg_modules.resolve_manifest(self.root, "fd")
        self.assertFalse(res.has_errors, res.diagnostics)
        self.assertNotIn("H7_CAN3_FD", res.defines)
        inspect = self.run_qyg("bsp", "inspect", "--json", "-m", "fd")
        self.assertEqual(inspect.returncode, 0, inspect.stderr)
        bus = json.loads(inspect.stdout)["fdcans"][2]
        self.assertEqual(bus["frame_format"], "FDCAN_FRAME_FD_NO_BRS")
        self.assertEqual(bus["ram_words"], 97)  # CubeMX still uses 8-byte elements.

        p["can_fd"] = {"FDCAN3": True}
        self.write_yaml("fd", data)
        check_error("请删除 peripherals.can_fd")
        del p["can_fd"]
        p["board_transport"]["fd"] = 1
        self.write_yaml("fd", data)
        check_error("必须是 bool")
        p["board_transport"].update(bus="FDCAN1", fd=True)
        self.enable_fd(1)
        self.write_yaml("fd", data)
        check_error("共线")

    def test_fd_bus_allows_classic_and_fd_without_brs(self) -> None:
        self.enable_fd(3, "FDCAN_FRAME_FD_BRS")
        data = self.load_yaml("dual_chassis")
        for fd in (False, True):
            data["peripherals"]["board_transport"]["fd"] = fd
            self.write_yaml("fd", data)
            res = qyg_modules.resolve_manifest(self.root, "fd")
            self.assertFalse(res.has_errors, res.diagnostics)
            self.assertEqual(res.transport_fd, fd)
        ioc = self.root / "H7_BSP.ioc"
        ioc.write_text(ioc.read_text().replace("FDCAN3.RxFifo0ElmtsNbr=16", "FDCAN3.RxFifo0ElmtsNbr=0"))
        res = qyg_modules.resolve_manifest(self.root, "fd")
        self.assertTrue(any("RX FIFO0" in d.message for d in res.diagnostics), res.diagnostics)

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
            "struct Struct_CAN_FD_Tx_Msg { FDCAN_HandleTypeDef *hfdcan; uint32_t id; uint8_t len; uint8_t data[64]; bool brs; };\n"
            "inline bool BSP_CAN_IsFdEnabled(FDCAN_HandleTypeDef *bus) { return bus && TEST_FD; }\n"
            "bool CAN_Tx_PerformFd(Struct_CAN_FD_Tx_Msg *msg);\n"
            "using CAN_Callback = void(*)(FDCAN_HandleTypeDef*, uint32_t, uint8_t*, uint32_t, void*);\n"
            "bool BSP_CAN_RegisterFrameCallback(uint32_t id, FDCAN_HandleTypeDef *bus, bool fd, CAN_Callback cb, void *ctx);\n"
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

        # Case A: TX-only ChassisCmd
        tx_only = self.load_yaml("default")
        tx_only["peripherals"]["board_transport"] = {"bus": "FDCAN2", "send": ["ChassisCmd"], "receive": []}
        tx_only["peripherals"]["remote"] = {"uart": "UART5", "protocol": "sbus"}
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
            "bool BSP_CAN_RegisterFrameCallback(uint32_t, FDCAN_HandleTypeDef*, bool, CAN_Callback, void*) { ++g_rx_regs; return true; }\n"
            "bool CAN_Tx_Perform(Struct_CAN_Tx_Msg *m) { assert(!TEST_FD); ++g_tx_count; g_last_tx = *m; return true; }\n"
            "bool CAN_Tx_PerformFd(Struct_CAN_FD_Tx_Msg *m) { assert(TEST_FD && !m->brs && m->len == 8); ++g_tx_count;\n"
            "  g_last_tx.hfdcan=m->hfdcan; g_last_tx.id=m->id; for(int i=0; i<8; ++i) g_last_tx.data[i]=m->data[i]; return true; }\n"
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
        for fd in (False, True):
            if fd:
                config = tx_only
                self.enable_fd(2)
                config["peripherals"]["board_transport"]["fd"] = True
                self.write_yaml("tx_only_fd", config)
                resolved = qyg_modules.generate_module_artifacts(self.root, "tx_only_fd", gen_tx)
                self.assertFalse(resolved.has_errors, resolved.diagnostics)
            bin_tx = self.root / "bin_tx_only"
            subprocess.run(
                [
                    compiler,
                    "-std=c++20",
                    f"-DTEST_FD={int(fd)}",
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
            "bool BSP_CAN_RegisterFrameCallback(uint32_t id, FDCAN_HandleTypeDef*, bool fd, CAN_Callback cb, void *ctx) { assert(fd == TEST_FD); g_reg_id = id; g_cb = cb; g_ctx = ctx; return true; }\n"
            "bool CAN_Tx_Perform(Struct_CAN_Tx_Msg *m) { assert(!TEST_FD); ++g_tx_count; g_last_tx = *m; return true; }\n"
            "bool CAN_Tx_PerformFd(Struct_CAN_FD_Tx_Msg *m) { assert(TEST_FD && !m->brs && m->len == 8); ++g_tx_count;\n"
            "  g_last_tx.hfdcan=m->hfdcan; g_last_tx.id=m->id; for(int i=0; i<8; ++i) g_last_tx.data[i]=m->data[i]; return true; }\n"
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
            "  g_cb(&hfdcan3, 0x141U, buf, 8U, g_ctx);\n"
            "  BoardTransport_Poll();\n"
            "  assert(BoardTransport_IsOnline());\n"
            "  assert(MessageCenter::Chassis_Command_Topic.seq_ == 1U);\n"
            "  assert(TransportProtocol::EncodeChassisCmd(cmd, 11U, buf));\n"
            "  g_cb(&hfdcan3, 0x141U, buf, 8U, g_ctx);\n"
            "  g_test_now_us += 100001ULL;\n"
            "  BoardTransport_Poll();\n"
            "  assert(MessageCenter::Chassis_Command_Topic.seq_ == 1U);\n"
            "  assert(TransportProtocol::EncodeChassisCmd(cmd, 2U, buf));\n"
            "  g_cb(&hfdcan3, 0x141U, buf, 8U, g_ctx);\n"
            "  BoardTransport_Poll();\n"
            "  assert(MessageCenter::Chassis_Command_Topic.seq_ == 2U);\n"
            "  assert(BoardTransport_IsOnline());\n"
            "  ChassisFeedback fb{true, true, 0.25f, -0.25f, 0.5f};\n"
            "  MessageCenter::Chassis_Feedback_Topic.PublishAt(fb, g_test_now_us);\n"
            "  BoardTransport_Poll();\n"
            "  assert(g_tx_count == 1 && g_last_tx.id == 0x222U && g_last_tx.hfdcan == &hfdcan3);\n"
            "  uint8_t bad[8]{}; assert(TransportProtocol::EncodeChassisFeedback(fb, 0U, bad)); bad[1] |= 0x04U;\n"
            "  ChassisFeedback dec_fb{}; uint8_t seq = 0U;\n"
            "  assert(!TransportProtocol::DecodeChassisFeedback(bad, 8U, dec_fb, seq));\n"
            "  assert(!TransportProtocol::SequenceNewer(5U, 5U));\n"
            "  assert(TransportProtocol::SequenceNewer(0U, 255U));\n"
            "  return 0;\n"
            "}\n",
            encoding="utf-8",
        )
        for fd in (False, True):
            if fd:
                config = self.load_yaml("dual_chassis")
                self.enable_fd(3)
                config["peripherals"]["board_transport"]["fd"] = True
                self.write_yaml("dual_chassis_fd", config)
                resolved = qyg_modules.generate_module_artifacts(self.root, "dual_chassis_fd", gen_rx)
                self.assertFalse(resolved.has_errors, resolved.diagnostics)
            bin_rx = self.root / "bin_rx_tx"
            subprocess.run(
                [
                    compiler,
                    "-std=c++20",
                    f"-DTEST_FD={int(fd)}",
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

    def test_usb_stacks_ports_validation_and_codegen(self) -> None:
        # 1. Legacy compatibility: usb_debug=true without usb -> st_usb single erictool port
        d = self.load_yaml("dual_gimbal")
        res = qyg_modules.resolve_manifest(self.root, "dual_gimbal")
        self.assertFalse(res.has_errors, [x.message for x in res.diagnostics])
        self.assertEqual(res.usb.stack, "st_usb")
        self.assertEqual(len(res.usb.ports), 1)
        self.assertEqual(res.usb.ports[0].role, "erictool")
        self.assertEqual(res.defines["H7_USB_STACK_ST"], 1)
        self.assertEqual(res.defines["H7_USB_PORT_COUNT"], 1)
        self.assertIn("User_File/Middleware/BSP/USB/bsp_usb_st.cpp", res.sources)

        # 2. Legacy compatibility: usb_debug=false without usb -> none
        res_none = qyg_modules.resolve_manifest(self.root, "dual_chassis")
        self.assertEqual(res_none.usb.stack, "none")
        self.assertEqual(res_none.defines["H7_USB_STACK_NONE"], 1)
        self.assertEqual(res_none.defines["H7_USB_ENABLED"], 0)
        self.assertIn("User_File/Middleware/BSP/USB/bsp_usb_none.cpp", res_none.sources)

        # 3. CherryUSB multi-port: raw_cdc + erictool + uart_bridge
        d = self.load_yaml("default")
        d["peripherals"]["usb_debug"] = True
        d["peripherals"]["usb"] = {
            "stack": "cherryusb",
            "vid": 0x0483,
            "pid": 0x5741,
            "manufacturer": "Sentinel",
            "product": "Sentinel Multi",
            "ports": [
                {"id": "nav", "role": "raw_cdc", "label": "Navigation CDC"},
                {"id": "erictool", "role": "erictool", "label": "EricTool CDC"},
                {"id": "u8", "role": "uart_bridge", "uart": "UART8", "label": "UART8 Bridge"},
            ],
        }
        self.write_yaml("cherry_multi", d)
        gen = self.root / "gen_cherry"
        res_c = qyg_modules.generate_module_artifacts(self.root, "cherry_multi", gen)
        self.assertFalse(res_c.has_errors, [x.message for x in res_c.diagnostics])
        self.assertEqual(res_c.usb.stack, "cherryusb")
        self.assertEqual(res_c.usb.erictool_port, 1)
        self.assertEqual(res_c.usb.in_eps_used, 6)
        self.assertEqual(res_c.usb.out_eps_used, 3)
        self.assertEqual(res_c.usb.fifo_words_used, 800)
        self.assertEqual(res_c.defines["H7_USB_ERICTOOL_PORT"], 1)
        self.assertEqual(res_c.defines["H7_USB_BRIDGE_COUNT"], 1)
        self.assertIn("User_File/Middleware/BSP/USB/bsp_usb_cherry.cpp", res_c.sources)
        self.assertIn("User_File/Middleware/BSP/USB/bsp_usb_bridge.cpp", res_c.sources)
        usb_h = (gen / "usb_generated.h").read_text(encoding="utf-8")
        usb_cpp = (gen / "usb_generated.cpp").read_text(encoding="utf-8")
        udev = (gen / "99-h7-usb.rules").read_text(encoding="utf-8")
        cmake_frag = (gen / "h7_modules.cmake").read_text(encoding="utf-8")
        self.assertIn("USB_PORT_NAV = 0", usb_h)
        self.assertIn("USB_PORT_ERICTOOL = 1", usb_h)
        self.assertIn("USB_PORT_U8 = 2", usb_h)
        self.assertIn("CDC_ACM_DESCRIPTOR_INIT(0x04, 0x86, 0x05, 0x85, 64, 0x06)", usb_cpp)
        self.assertIn("&huart8", usb_cpp)
        self.assertIn('ENV{ID_USB_INTERFACE_NUM}=="04", SYMLINK+="h7_u8"', udev)
        self.assertIn('set(H7_USB_STACK "cherryusb")', cmake_frag)
        state, changed = qyg_modules.check_generated_module_artifacts(self.root, res_c, gen)
        self.assertEqual(state, "synced", changed)

        # 4. Validation errors: st_usb > 1 port, cherryusb > 4 ports, bridge UART conflict, usb_debug mismatch
        bad_st = self.load_yaml("default")
        bad_st["peripherals"]["usb"] = {
            "stack": "st_usb",
            "ports": [
                {"id": "a", "role": "raw_cdc"},
                {"id": "b", "role": "raw_cdc"},
            ],
        }
        self.write_yaml("bad_st_multi", bad_st)
        r = qyg_modules.resolve_manifest(self.root, "bad_st_multi")
        self.assertTrue(r.has_errors)
        self.assertTrue(any("最多支持 1" in x.message for x in r.diagnostics))

        bad_cherry = self.load_yaml("default")
        bad_cherry["peripherals"]["usb"] = {
            "stack": "cherryusb",
            "ports": [{"id": f"p{i}", "role": "raw_cdc"} for i in range(5)],
        }
        self.write_yaml("bad_cherry_5", bad_cherry)
        r = qyg_modules.resolve_manifest(self.root, "bad_cherry_5")
        self.assertTrue(r.has_errors)
        self.assertTrue(any("最多支持 4" in x.message for x in r.diagnostics))

        bad_uart = self.load_yaml("default")
        bad_uart["peripherals"]["referee"] = {"uart": "USART1"}
        bad_uart["peripherals"]["usb"] = {
            "stack": "cherryusb",
            "ports": [{"id": "br", "role": "uart_bridge", "uart": "USART1"}],
        }
        self.write_yaml("bad_usb_uart_conflict", bad_uart)
        r = qyg_modules.resolve_manifest(self.root, "bad_usb_uart_conflict")
        self.assertTrue(r.has_errors)
        self.assertTrue(any("串口冲突" in x.message for x in r.diagnostics))

        bad_none = self.load_yaml("default")
        bad_none["peripherals"]["usb_debug"] = True
        bad_none["peripherals"]["usb"] = {"stack": "none", "ports": []}
        self.write_yaml("bad_usb_none", bad_none)
        r = qyg_modules.resolve_manifest(self.root, "bad_usb_none")
        self.assertTrue(r.has_errors)
        self.assertTrue(any("usb_debug" in x.message for x in r.diagnostics))


if __name__ == "__main__":
    unittest.main()
