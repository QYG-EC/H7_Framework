"""Test the real CLI against an isolated copy of the five configuration headers."""
import json
import os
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
        shutil.copytree(ROOT / "User_File/Application", self.root / "User_File/Application")
        for src in [
            ROOT / "Config/robot_params.yaml",
            ROOT / "Config/robot_params.schema.json",
            ROOT / "H7_BSP.ioc",
            ROOT / "Tools/ConfigGen/qyg.py",
            ROOT / "Tools/ConfigGen/qyg_modules.py",
            ROOT / "Tools/ConfigGen/qyg_bsp.py",
            *(ROOT / "Config/modules").glob("*.yaml"),
            ROOT / "Config/modules/module_manifest.schema.json",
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
            "H7_ACTIVE_MANIFEST": ("INTERNAL", "default"),
        }
        defaults.update(entries)
        lines = [f"{k}:{t}={v}" for k, (t, v) in defaults.items()]
        (build_dir / "CMakeCache.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
        return build_dir

    def test_sync_preserves_tuning_and_adds_nested_defaults(self):
        header = self.root / "User_File/Application/Gimbal/Gimbal_Config.hpp"
        source = header.read_text(encoding="utf-8")
        source = source.replace("float yaw_angle_kp =", "float extra_gain = 0.15f;\n    float yaw_angle_kp =")
        source = source.replace("bool reverse =", "uint16_t extra_ms = 25U;\n    bool reverse =")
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
            ("robot_id:", "70000", "client_ui.robot_id", "超出 uint16_t 范围"),
            ("robot_id:", "-1", "client_ui.robot_id", "超出 uint16_t 范围"),
            ("robot_id:", '"3"', "client_ui.robot_id", "类型错误"),
            ("yaw_gyro_axis:", "A", "gimbal.yaw_gyro_axis", "GimbalGyroAxis"),
            ("normal_scale:", "0", "keyboard.slow_scale", "0 < slow_scale <= normal_scale <= 1"),
            ("steer_offset_deg:", "[0, 1]", "chassis.steer_offset_deg", "数组长度错误"),
            ("wheel_reverse:", "[true, false, 0, false]", "chassis.wheel_reverse[2]", "类型错误"),
            ("loader_gear_ratio:", "-1", "shoot.loader_gear_ratio", "型号默认减速比"),
            ("friction_right_reverse:", "1", "shoot.friction_right_reverse", "类型错误"),
            ("yaw_angle_kp:", ".nan", "gimbal.yaw_angle_kp", "类型错误"),
            ("robot_id:", "1\n  robot_id: 2", "client_ui.robot_id", "重复键"),
            ("default_rate_hz:", "1\n  typo: 2", "shoot.typo", "未知键"),
            ("default_rate_hz:", "&a 10.0", "Config/robot_params.yaml:", "锚点"),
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

        with self.subTest(missing="shoot.default_rate_hz"):
            shoot_line, shoot_col = self.line_col_of("shoot:")
            text = self.original.replace("  default_rate_hz: 10.0  # 连发备用弹数/s。\n", "", 1)
            self.params.write_text(text, encoding="utf-8")
            check_res = self.qyg("check", error="shoot.default_rate_hz 缺失")
            gen_res = self.qyg("gen", "out", error="shoot.default_rate_hz 缺失")
            expected_loc = f"Config/robot_params.yaml:{shoot_line}:{shoot_col}: error:"
            self.assertIn(expected_loc, check_res.stderr)
            self.assertIn(expected_loc, gen_res.stderr)
            self.assertIn("qyg sync", check_res.stderr)
            self.assertEqual(self.params.read_text(encoding="utf-8"), text)

    def test_invalid_manifest_does_not_fall_back_to_default_params(self):
        incomplete = self.original.replace("  yaw_angle_kp: 8.0\n", "", 1)
        self.assertNotEqual(incomplete, self.original)
        self.params.write_text(incomplete, encoding="utf-8")
        self.qyg("sync", "--manifest", "typo", error="模块清单不存在")
        self.assertEqual(self.params.read_text(encoding="utf-8"), incomplete)
        self.qyg("gen", "out", "--manifest", "typo", error="模块清单不存在")
        self.assertFalse((self.root / "out").exists())

        bad = self.root / "Config/modules/bad.yaml"
        template = (bad.parent / "default.yaml").read_text(encoding="utf-8")
        bad.write_text("params: ../wrong.yaml\n" + template, encoding="utf-8")
        (self.root / "Config/.qyg_active").write_text("bad\n", encoding="utf-8")
        self.qyg("sync", error="params 路径不能越出")
        self.assertEqual(self.params.read_text(encoding="utf-8"), incomplete)
        self.qyg("diff", "default", "bad", error="params 路径不能越出")

    def test_status_uses_build_manifest_override_and_its_params(self):
        self.qyg("new", "manifest", "bench", "--from", "dual_chassis", "--params", "Config/bench.yaml")
        self.qyg("sync", "--manifest", "bench")
        build = self.write_cmake_cache(
            "build/Debug",
            {
                "H7_MODULE_MANIFEST": ("STRING", "bench"),
                "H7_ACTIVE_MANIFEST": ("INTERNAL", "bench"),
            },
        )
        self.qyg("gen-modules", "build/Debug/generated", "--manifest", "bench")
        self.qyg("gen", "build/Debug/generated", "--manifest", "bench")
        (build / "H7_Framework.elf").write_bytes(b"\x7fELF")
        self.qyg("select", "dual_gimbal")
        out = self.qyg("status", "--build", "build/Debug").stdout
        self.assertIn("H7_MODULE_MANIFEST=bench", out)
        self.assertIn("dual_gimbal", out)
        self.assertIn("YAML config:  Config/bench.yaml", out)
        self.assertIn("Firmware:     build/Debug/H7_Framework.elf (最新)", out)
        self.assertIn("chassis    参数已配置 | 固件已编入 (bench)", out)
        self.assertNotIn("下次构建将重新配置", out)
        self.assertNotIn("需重新构建", out)
        self.assertIn("dual_gimbal", self.qyg("select").stdout.splitlines()[0])

        self.write_cmake_cache("build/Debug", {"H7_MODULE_MANIFEST": ("STRING", "")})
        cleared = self.qyg("status").stdout
        self.assertNotIn("CMake override", cleared)
        self.assertIn("与当前选中清单 dual_gimbal 不同", cleared)

    def test_status_root_and_subdir_and_build_dirs(self):
        subdir = self.root / "User_File/Application/Gimbal"

        def touch_elf(build_dir: Path, mtime_s: float) -> Path:
            elf = build_dir / "H7_Framework.elf"
            elf.write_bytes(b"\x7fELF")
            os.utime(elf, (mtime_s, mtime_s))
            return elf

        def set_dir_mtimes(gen_dir: Path, mtime_s: float) -> None:
            for p in gen_dir.iterdir():
                if p.is_file():
                    os.utime(p, (mtime_s, mtime_s))

        # 1. No build directory
        root_out = self.qyg("status").stdout
        sub_out = self.qyg("status", cwd=subdir).stdout
        self.assertEqual(root_out, sub_out)
        self.assertIn("Build dir:    未配置", root_out)
        self.assertIn("Schema:       Config/robot_params.schema.json (已同步)", root_out)
        self.assertIn("Manifest:     Config/modules/default.yaml (有效)", root_out)
        self.assertIn("Firmware:     未配置", root_out)
        self.assertIn("gimbal     参数已配置 | 固件未配置", root_out)

        # 2. Configured build dir WITHOUT H7_Framework.elf must NEVER claim 固件已编入
        self.qyg("select", "dual_chassis")
        debug_dir = self.write_cmake_cache(
            "build/Debug",
            {
                "H7_ACTIVE_MANIFEST": ("INTERNAL", "dual_chassis"),
            },
        )
        debug_gen = debug_dir / "generated"
        self.qyg("gen-modules", str(debug_gen))
        no_elf_out = self.qyg("status").stdout
        self.assertEqual(no_elf_out, self.qyg("status", cwd=subdir).stdout)
        self.assertIn("Build dir:    build/Debug", no_elf_out)
        self.assertIn("Build manifest: dual_chassis", no_elf_out)
        self.assertIn("Build type:   Debug", no_elf_out)
        self.assertIn("Firmware:     build/Debug/H7_Framework.elf (未构建)", no_elf_out)
        self.assertIn("chassis    参数已配置 | 尚未构建（已配置启用 dual_chassis，需执行构建）", no_elf_out)
        self.assertIn("gimbal     参数已配置 | 尚未构建（未启用 dual_chassis）", no_elf_out)
        self.assertNotIn("固件已编入", no_elf_out)

        # 3. After param headers + ELF built (newer than generated files) -> 最新 & exact built flags
        self.qyg("gen", str(debug_gen))
        set_dir_mtimes(debug_gen, 1000.0)
        touch_elf(debug_dir, 2000.0)
        built_out = self.qyg("status").stdout
        self.assertIn("Module gen:   build/Debug/generated (已同步)", built_out)
        self.assertIn("Generated:    build/Debug/generated (已同步)", built_out)
        self.assertIn("Firmware:     build/Debug/H7_Framework.elf (最新)", built_out)
        self.assertIn("chassis    参数已配置 | 固件已编入 (dual_chassis)", built_out)
        self.assertIn("gimbal     参数已配置 | 固件未编入 (dual_chassis)", built_out)
        self.assertIn("shoot      参数已配置 | 固件未编入 (dual_chassis)", built_out)

        # 4. Exact bug regression: edit active manifest YAML in-place (add valid ClientUI) WITHOUT rebuilding
        dc_path = self.root / "Config/modules/dual_chassis.yaml"
        dc_orig = dc_path.read_text(encoding="utf-8")
        dc_edited = dc_orig.replace("  - Chassis\n", "  - Chassis\n  - ClientUI\n", 1)
        dc_path.write_text(dc_edited, encoding="utf-8")
        yaml_edited_out = self.qyg("status").stdout
        self.assertIn("Module gen:   build/Debug/generated (已过期", yaml_edited_out)
        self.assertIn("Firmware:     build/Debug/H7_Framework.elf (已过期（清单已变更，需重新构建）)", yaml_edited_out)
        self.assertIn("client_ui  参数已配置 | 固件未编入（清单已新增，需重新构建）", yaml_edited_out)
        self.assertIn("chassis    参数已配置 | 固件已编入（dual_chassis；配置已变更，需重新构建）", yaml_edited_out)

        # 5. Reconfigure (gen-modules updates h7_modules.cmake) WITHOUT relinking ELF
        self.qyg("gen-modules", str(debug_gen))
        set_dir_mtimes(debug_gen, 3000.0)
        reconf_out = self.qyg("status").stdout
        self.assertIn("Module gen:   build/Debug/generated (已同步)", reconf_out)
        self.assertIn("Firmware:     build/Debug/H7_Framework.elf (已过期（生成文件已更新，需重新构建）)", reconf_out)
        self.assertIn("client_ui  参数已配置 | 待重新构建（已配置启用 dual_chassis，ELF 已过期）", reconf_out)
        self.assertNotIn("固件已编入", reconf_out)

        # Restore dual_chassis and confirm param-edit-without-rebuild
        dc_path.write_text(dc_orig, encoding="utf-8")
        self.qyg("gen-modules", str(debug_gen))
        set_dir_mtimes(debug_gen, 1000.0)
        touch_elf(debug_dir, 2000.0)
        self.params.write_text(
            self.original.replace("yaw_angle_kp: 8.0", "yaw_angle_kp: 9.0", 1),
            encoding="utf-8",
        )
        stale_out = self.qyg("status").stdout
        self.assertIn("Generated:    build/Debug/generated (已过期（gimbal；需重新构建）)", stale_out)
        self.assertIn("Firmware:     build/Debug/H7_Framework.elf (已过期（参数已变更，需重新构建）)", stale_out)
        self.params.write_text(self.original, encoding="utf-8")

        # 6. Multiple build dirs: switch to dual_gimbal while build/Release was built with dual_chassis
        rel_dir = self.write_cmake_cache(
            "build/Release",
            {
                "H7_ACTIVE_MANIFEST": ("INTERNAL", "dual_chassis"),
                "CMAKE_BUILD_TYPE": ("STRING", "Release"),
            },
        )
        rel_gen = rel_dir / "generated"
        self.qyg("gen-modules", str(rel_gen))
        self.qyg("gen", str(rel_gen))
        set_dir_mtimes(rel_gen, 1000.0)
        touch_elf(rel_dir, 2000.0)
        self.qyg("select", "dual_gimbal")

        ambiguous_out = self.qyg("status").stdout
        self.assertIn("存在多个候选，请使用 --build <目录> 指定", ambiguous_out)
        self.assertIn("Build manifest: 未指定", ambiguous_out)
        self.assertIn("固件未指定", ambiguous_out)

        rel_out = self.qyg("status", "--build", "build/Release").stdout
        self.assertEqual(rel_out, self.qyg("status", "--build", "build/Release", cwd=subdir).stdout)
        self.assertIn("Build manifest: dual_chassis", rel_out)
        self.assertIn("与当前选中清单 dual_gimbal 不同", rel_out)
        self.assertIn("Build type:   Release", rel_out)
        self.assertIn("gimbal     参数已配置 | 固件未编入（已切至 dual_gimbal，需重新构建）", rel_out)
        self.assertIn("shoot      参数已配置 | 固件未编入（已切至 dual_gimbal，需重新构建）", rel_out)
        self.assertIn("chassis    参数已配置 | 固件已编入（旧产物 dual_chassis；已切至 dual_gimbal，需重新构建）", rel_out)
        self.assertIn("client_ui  参数已配置 | 固件未编入 (dual_chassis)", rel_out)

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

        rate_line, _ = self.line_col_of("default_rate_hz: 10.0")
        steer_offset_line, _ = self.line_col_of("steer_offset_deg: [0.0, 0.0, 0.0, 0.0]")
        normal_scale_line, _ = self.line_col_of("normal_scale: 0.5")

        self.assertEqual(
            shoot_map["    cfg.default_rate_hz = {10.0f};"],
            ("../../Config/robot_params.yaml", rate_line),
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
            "    bool friction_left_reverse; bool friction_right_reverse; bool loader_reverse; float loader_gear_ratio;\n"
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
