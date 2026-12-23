"""Test the real CLI against an isolated copy of the five configuration headers."""
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[2]


class ConfigTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        headers = (ROOT / "User_File/Application").rglob("*_Config.hpp")
        for src in [
            ROOT / "Config/robot_params.yaml",
            ROOT / "Config/robot_params.schema.json",
            ROOT / "Tools/ConfigGen/qyg.py",
            *headers,
        ]:
            target = self.root / src.relative_to(ROOT)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(src, target)
        self.params = self.root / "Config/robot_params.yaml"
        self.schema = self.params.with_suffix(".schema.json")
        self.original = self.params.read_text(encoding="utf-8")

    def run_qyg(self, *args, cwd=None):
        script = self.root / "Tools/ConfigGen/qyg.py"
        return subprocess.run(
            [sys.executable, str(script), *args],
            cwd=cwd or self.root,
            capture_output=True,
            text=True,
        )

    def qyg(self, *args, error=None, cwd=None):
        result = self.run_qyg(*args, cwd=cwd)
        if error:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)
        else:
            self.assertEqual(result.returncode, 0, result.stderr)
        return result

    def line_col_of(self, needle, occurrence=1):
        lines = self.original.splitlines()
        count = 0
        for idx, line in enumerate(lines, start=1):
            col = line.find(needle)
            if col != -1:
                count += 1
                if count == occurrence:
                    return idx, col + 1
        self.fail(f"Could not find {needle!r} in robot_params.yaml")

    def write_cmake_cache(self, build_rel, entries):
        build_dir = self.root / build_rel
        build_dir.mkdir(parents=True, exist_ok=True)
        defaults = {
            "CMAKE_HOME_DIRECTORY": ("INTERNAL", self.root.resolve().as_posix()),
            "CMAKE_BUILD_TYPE": ("STRING", "Debug"),
            "H7_BOARD": ("STRING", "SingleBoard"),
            "H7_APP_GIMBAL": ("BOOL", "OFF"),
            "H7_APP_CHASSIS": ("BOOL", "OFF"),
            "H7_APP_SHOOT": ("BOOL", "OFF"),
            "H7_APP_CLIENT_UI": ("BOOL", "OFF"),
            "H7_INPUT_KEYBOARD": ("BOOL", "OFF"),
        }
        defaults.update(entries)
        lines = [f"{k}:{t}={v}" for k, (t, v) in defaults.items()]
        (build_dir / "CMakeCache.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
        return build_dir

    def test_sync_preserves_tuning_and_adds_nested_defaults(self):
        header = self.root / "User_File/Application/Gimbal/Gimbal_Config.hpp"
        source = header.read_text(encoding="utf-8")
        source = source.replace("float yaw_angle_kp =", "float extra_gain = 0.15f;\n    float yaw_angle_kp =")
        source = source.replace("uint8_t id =", "uint16_t extra_ms = 25U;\n    uint8_t id =")
        header.write_text(source, encoding="utf-8")
        tuned = self.original.replace("yaw_angle_kp:", "yaw_angle_kp: 9.125  # keep this\n  #")
        self.params.write_text(tuned, encoding="utf-8")
        self.qyg("gen", "out", error="qyg sync")
        self.assertFalse((self.root / "out").exists())
        self.qyg("sync")
        text = self.params.read_text(encoding="utf-8")
        self.assertEqual(text.replace("  extra_gain: 0.15\n", "").replace("    extra_ms: 25\n", ""), tuned)
        self.qyg("sync")
        self.assertEqual(text, self.params.read_text(encoding="utf-8"))
        self.qyg("gen", "out")
        header_text = (self.root / "out/gimbal_config_values.hpp").read_text(encoding="utf-8")
        self.assertIn("cfg.extra_gain = {0.15f}", header_text)
        self.assertIn("cfg.pitch.extra_ms = {25U}", header_text)
        self.assertIn("cfg.yaw.extra_ms = {25U}", header_text)
        self.assertIn("cfg.yaw_angle_kp = {9.125f}", header_text)
        schema = json.loads(self.schema.read_text(encoding="utf-8"))
        self.assertIn("extra_gain", schema["properties"]["gimbal"]["required"])

    def test_only_changed_module_is_regenerated(self):
        self.qyg("sync")
        self.assertEqual(self.params.read_text(encoding="utf-8"), self.original)
        self.assertEqual(self.schema.read_bytes(), (ROOT / "Config/robot_params.schema.json").read_bytes())
        self.qyg("gen", "out")
        headers = list((self.root / "out").glob("*.hpp"))
        self.assertEqual(len(headers), 5)
        stamps = {p: p.stat().st_mtime_ns for p in headers}
        updated = self.original.replace(
            "steer_offset_deg: [0.0, 0.0, 0.0, 0.0]",
            "steer_offset_deg: [0.0, 73.25, 0.0, 0.0]",
            1,
        )
        self.assertNotEqual(updated, self.original)
        self.params.write_text(updated, encoding="utf-8")
        self.qyg("gen", "out")
        for path in headers:
            if path.name == "chassis_config_values.hpp":
                self.assertIn("cfg.steer_offset_rad[1] = {ConfigDegToRad(73.25)}", path.read_text(encoding="utf-8"))
            else:
                self.assertEqual(path.stat().st_mtime_ns, stamps[path])

    def test_check_valid_readonly_and_safe_default_note(self):
        params_before = self.params.read_bytes()
        schema_before = self.schema.read_bytes()
        params_mtime = self.params.stat().st_mtime_ns
        schema_mtime = self.schema.stat().st_mtime_ns

        res = self.qyg("check")
        self.assertEqual(res.stderr, "")
        self.assertIn("note:", res.stdout)
        self.assertIn("chassis.calibration_confirmed", res.stdout)
        self.assertIn("允许保留的安全默认状态", res.stdout)
        self.assertEqual(self.params.read_bytes(), params_before)
        self.assertEqual(self.schema.read_bytes(), schema_before)
        self.assertEqual(self.params.stat().st_mtime_ns, params_mtime)
        self.assertEqual(self.schema.stat().st_mtime_ns, schema_mtime)

    def test_check_detects_stale_and_missing_schema(self):
        header = self.root / "User_File/Application/Gimbal/Gimbal_Config.hpp"
        source = header.read_text(encoding="utf-8")
        header.write_text(
            source.replace("float yaw_angle_kp =", "float extra_gain = 0.15f;\n    float yaw_angle_kp ="),
            encoding="utf-8",
        )
        params_mtime = self.params.stat().st_mtime_ns
        schema_mtime = self.schema.stat().st_mtime_ns
        res = self.run_qyg("check")
        self.assertNotEqual(res.returncode, 0)
        self.assertIn("Config/robot_params.schema.json", res.stderr)
        self.assertIn("qyg sync", res.stderr)
        self.assertEqual(self.params.stat().st_mtime_ns, params_mtime)
        self.assertEqual(self.schema.stat().st_mtime_ns, schema_mtime)

        self.schema.unlink()
        res_missing = self.run_qyg("check")
        self.assertNotEqual(res_missing.returncode, 0)
        self.assertIn("Config/robot_params.schema.json", res_missing.stderr)
        self.assertIn("Schema 文件缺失", res_missing.stderr)
        self.assertFalse(self.schema.exists())

    def test_invalid_tuning_is_never_written(self):
        cases = [
            ("loader_id:", "383", "shoot.loader_id", "超出 uint8_t 范围"),
            ("loader_id:", "-1", "shoot.loader_id", "超出 uint8_t 范围"),
            ("loader_id:", '"8"', "shoot.loader_id", "类型错误"),
            ("yaw_gyro_axis:", "A", "gimbal.yaw_gyro_axis", "GimbalGyroAxis"),
            ("normal_scale:", "0", "keyboard.slow_scale", "0 < slow_scale <= normal_scale <= 1"),
            ("steer_offset_deg:", "[0, 1]", "chassis.steer_offset_deg", "数组长度错误"),
            ("wheel_reverse:", "[true, false, 0, false]", "chassis.wheel_reverse[2]", "类型错误"),
            ("yaw_angle_kp:", ".nan", "gimbal.yaw_angle_kp", "类型错误"),
            ("robot_id:", "1\n  robot_id: 2", "client_ui.robot_id", "重复键"),
            ("default_rate_hz:", "1\n  typo: 2", "shoot.typo", "未知键"),
            ("loader_id:", "&a 8", "Config/robot_params.yaml:", "锚点"),
        ]
        for key, value, path_hint, error in cases:
            with self.subTest(key=key, value=value):
                text = self.original.replace(key, key + " " + value + " #", 1)
                self.params.write_text(text, encoding="utf-8")
                check_res = self.qyg("check", error=error)
                gen_res = self.qyg("gen", "out", error=error)
                sync_res = self.qyg("sync", error=error)
                self.assertIn(path_hint, check_res.stderr)
                self.assertIn(path_hint, gen_res.stderr)
                self.assertRegex(check_res.stderr, r"Config/robot_params\.yaml:\d+:\d+: error:")
                self.assertRegex(gen_res.stderr, r"Config/robot_params\.yaml:\d+:\d+: error:")
                self.assertRegex(sync_res.stderr, r"Config/robot_params\.yaml:\d+:\d+: error:")
                self.assertEqual(self.params.read_text(encoding="utf-8"), text)
                self.assertFalse((self.root / "out").exists())

        with self.subTest(missing="shoot.loader_id"):
            shoot_line, shoot_col = self.line_col_of("shoot:")
            text = self.original.replace("  loader_id: 8\n", "", 1)
            self.params.write_text(text, encoding="utf-8")
            check_res = self.qyg("check", error="shoot.loader_id 缺失")
            gen_res = self.qyg("gen", "out", error="shoot.loader_id 缺失")
            expected_loc = f"Config/robot_params.yaml:{shoot_line}:{shoot_col}: error:"
            self.assertIn(expected_loc, check_res.stderr)
            self.assertIn(expected_loc, gen_res.stderr)
            self.assertIn("qyg sync", check_res.stderr)
            self.assertEqual(self.params.read_text(encoding="utf-8"), text)

    def test_status_root_and_subdir_and_build_dirs(self):
        subdir = self.root / "User_File/Application/Gimbal"

        # 1. No build directory
        root_out = self.qyg("status").stdout
        sub_out = self.qyg("status", cwd=subdir).stdout
        self.assertEqual(root_out, sub_out)
        self.assertIn("Build dir:    未配置", root_out)
        self.assertIn("Schema:       Config/robot_params.schema.json (已同步)", root_out)
        self.assertIn("gimbal     参数已配置 | 固件未配置", root_out)

        # 2. Single build directory with SingleBoard and selective app switches
        self.write_cmake_cache(
            "build/SingleBoard",
            {
                "H7_BOARD": ("STRING", "SingleBoard"),
                "H7_APP_GIMBAL": ("BOOL", "ON"),
            },
        )
        single_out = self.qyg("status").stdout
        self.assertEqual(single_out, self.qyg("status", cwd=subdir).stdout)
        self.assertIn("Build dir:    build/SingleBoard", single_out)
        self.assertIn("Board:        SingleBoard", single_out)
        self.assertIn("Build type:   Debug", single_out)
        self.assertIn("gimbal     参数已配置 | 固件已编入 (H7_APP_GIMBAL)", single_out)
        self.assertIn("shoot      参数已配置 | 固件未编入 (H7_APP_SHOOT)", single_out)
        self.assertIn("未生成（需执行构建）", single_out)

        # Generate headers and confirm status transitions to synced, then stale
        self.qyg("gen", "build/SingleBoard/generated")
        self.assertIn("已同步", self.qyg("status").stdout)
        self.params.write_text(
            self.original.replace("yaw_angle_kp: 8.0", "yaw_angle_kp: 9.0", 1),
            encoding="utf-8",
        )
        stale_out = self.qyg("status").stdout
        self.assertIn("已过期（gimbal；需重新构建）", stale_out)
        self.params.write_text(self.original, encoding="utf-8")

        # 3. Multiple build directories (including GimbalBoard where CMakeLists overrides cache defaults)
        self.write_cmake_cache(
            "build/GimbalBoard",
            {
                "H7_BOARD": ("STRING", "GimbalBoard"),
                "CMAKE_BUILD_TYPE": ("STRING", "Release"),
                "H7_APP_GIMBAL": ("BOOL", "OFF"),
                "H7_APP_SHOOT": ("BOOL", "OFF"),
                "H7_APP_CLIENT_UI": ("BOOL", "ON"),
            },
        )
        ambiguous_out = self.qyg("status").stdout
        self.assertIn("存在多个候选，请使用 --build <目录> 指定", ambiguous_out)
        self.assertIn("Board:        未指定", ambiguous_out)
        self.assertIn("固件未指定", ambiguous_out)

        gimbal_out = self.qyg("status", "--build", "build/GimbalBoard").stdout
        self.assertEqual(gimbal_out, self.qyg("status", "--build", "build/GimbalBoard", cwd=subdir).stdout)
        self.assertIn("Board:        GimbalBoard", gimbal_out)
        self.assertIn("Build type:   Release", gimbal_out)
        self.assertIn("gimbal     参数已配置 | 固件已编入 (GimbalBoard 固定启用)", gimbal_out)
        self.assertIn("shoot      参数已配置 | 固件已编入 (GimbalBoard 固定启用)", gimbal_out)
        self.assertIn("chassis    参数已配置 | 固件未编入 (GimbalBoard 固定关闭)", gimbal_out)
        self.assertIn("client_ui  参数已配置 | 固件未编入 (GimbalBoard 固定关闭)", gimbal_out)

        bad_build = self.run_qyg("status", "--build", "build/Missing")
        self.assertNotEqual(bad_build.returncode, 0)
        self.assertIn("build/Missing", bad_build.stderr)

    def test_line_directives_and_compiler_traceback(self):
        build_dir = self.root / "build/SingleBoard"
        gen_dir = build_dir / "generated"
        self.qyg("gen", str(gen_dir))

        shoot_header = (gen_dir / "shoot_config_values.hpp").read_text(encoding="utf-8")
        chassis_header = (gen_dir / "chassis_config_values.hpp").read_text(encoding="utf-8")
        keyboard_header = (gen_dir / "keyboard_config_values.hpp").read_text(encoding="utf-8")

        def logical_map(header_text):
            cur_file = None
            cur_line = 0
            mapped = {}
            for raw in header_text.splitlines():
                m = re.fullmatch(r'#line (\d+) "([^"]+)"', raw)
                if m:
                    cur_line = int(m[1])
                    cur_file = m[2]
                    continue
                mapped[raw] = (cur_file, cur_line)
                cur_line += 1
            return mapped

        shoot_map = logical_map(shoot_header)
        chassis_map = logical_map(chassis_header)
        keyboard_map = logical_map(keyboard_header)

        loader_id_line, _ = self.line_col_of("loader_id: 8")
        steer_offset_line, _ = self.line_col_of("steer_offset_deg: [0.0, 0.0, 0.0, 0.0]")
        normal_scale_line, _ = self.line_col_of("normal_scale: 0.5")

        self.assertEqual(
            shoot_map["    cfg.loader_id = {8U};"],
            ("../../Config/robot_params.yaml", loader_id_line),
        )
        self.assertEqual(
            keyboard_map["inline constexpr float NormalScale = 0.5f;"],
            ("../../Config/robot_params.yaml", normal_scale_line),
        )
        # Every element on a flow array line must retain its exact YAML line number.
        for idx in range(4):
            self.assertEqual(
                chassis_map[f"    cfg.steer_offset_rad[{idx}] = {{ConfigDegToRad(0.0)}};"],
                ("../../Config/robot_params.yaml", steer_offset_line),
            )

        # Nested PID line mapping check
        kp_line = next(
            i
            for i, line in enumerate(self.original.splitlines(), start=1)
            if line.strip() == "kp: 10.0"
        )
        self.assertEqual(
            shoot_map["    cfg.loader_angle_pid.kp = {10.0f};"],
            ("../../Config/robot_params.yaml", kp_line),
        )

        # Generator-owned code restores to exact physical line number in generated header.
        shoot_lines = shoot_header.splitlines()
        restore_idx = next(i for i, line in enumerate(shoot_lines) if line.startswith('#line ') and '"generated/shoot_config_values.hpp"' in line)
        expected_phys_line = restore_idx + 2
        self.assertEqual(shoot_lines[restore_idx], f'#line {expected_phys_line} "generated/shoot_config_values.hpp"')
        self.assertEqual(shoot_lines[restore_idx + 1], "    return cfg;")

        compiler = shutil.which("arm-none-eabi-g++") or shutil.which("g++")
        if not compiler:
            self.skipTest("no C++ compiler available")

        # 1. Compiler error on a nested PID field maps back to the exact YAML line.
        stub = (
            "#include <cstdint>\n"
            "constexpr float ConfigDegToRad(double d) { return static_cast<float>(d); }\n"
            "struct ShootPidConfig { int* kp; float ki; float kd; float integral_limit; float output_limit; };\n"
            "struct ShootConfig {\n"
            "    float default_friction_speed_rad_s; float default_rate_hz;\n"
            "    float one_bullet_angle_rad; float reverse_speed_rad_s; float friction_gear_ratio;\n"
            "    uint8_t friction_left_id; uint8_t friction_right_id; uint8_t loader_id;\n"
            "    ShootPidConfig friction_speed_pid; ShootPidConfig loader_current_pid;\n"
            "    ShootPidConfig loader_speed_pid; ShootPidConfig loader_angle_pid;\n"
            "};\n"
            '#include "shoot_config_values.hpp"\n'
        )
        res = subprocess.run(
            [compiler, "-std=c++20", "-fsyntax-only", "-Igenerated", "-x", "c++", "-"],
            input=stub,
            cwd=build_dir,
            capture_output=True,
            text=True,
        )
        self.assertNotEqual(res.returncode, 0)
        self.assertIn(f"../../Config/robot_params.yaml:{kp_line}:", res.stderr)

        # 2. Error after the restore #line maps to the generated header's physical line.
        broken_lines = list(shoot_lines)
        broken_lines[restore_idx + 1] = "    return 123;"
        (gen_dir / "shoot_config_values.hpp").write_text("\n".join(broken_lines) + "\n", encoding="utf-8")
        stub_ok_types = stub.replace("int* kp;", "float kp;")
        res_hdr = subprocess.run(
            [compiler, "-std=c++20", "-fsyntax-only", "-Igenerated", "-x", "c++", "-"],
            input=stub_ok_types,
            cwd=build_dir,
            capture_output=True,
            text=True,
        )
        self.assertNotEqual(res_hdr.returncode, 0)
        self.assertIn(f"generated/shoot_config_values.hpp:{expected_phys_line}:", res_hdr.stderr)

    def test_bootstrap(self):
        self.params.unlink()
        self.schema.unlink()
        self.qyg("sync")
        self.qyg("gen", "out")
        self.assertFalse(yaml.safe_load(self.params.read_text(encoding="utf-8"))["chassis"]["calibration_confirmed"])


if __name__ == "__main__":
    unittest.main()
