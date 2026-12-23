"""Test the real CLI against an isolated copy of the five configuration headers."""
import json
from pathlib import Path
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
        for src in [ROOT / "Config/robot_params.yaml", ROOT / "Tools/ConfigGen/qyg.py", *headers]:
            target = self.root / src.relative_to(ROOT)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(src, target)
        self.params = self.root / "Config/robot_params.yaml"
        self.original = self.params.read_text(encoding="utf-8")

    def qyg(self, *args, error=None):
        result = subprocess.run([sys.executable, "Tools/ConfigGen/qyg.py", *args], cwd=self.root,
                                capture_output=True, text=True)
        if error:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)
        else:
            self.assertEqual(result.returncode, 0, result.stderr)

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
        header = (self.root / "out/gimbal_config_values.hpp").read_text()
        self.assertIn("cfg.extra_gain = {0.15f}", header)
        self.assertIn("cfg.pitch.extra_ms = {25U}", header)
        self.assertIn("cfg.yaw.extra_ms = {25U}", header)
        self.assertIn("cfg.yaw_angle_kp = {9.125f}", header)
        schema = json.loads(self.params.with_suffix(".schema.json").read_text())
        self.assertIn("extra_gain", schema["properties"]["gimbal"]["required"])

    def test_only_changed_module_is_regenerated(self):
        self.qyg("sync")
        self.assertEqual(self.params.read_text(encoding="utf-8"), self.original)
        self.assertEqual(self.params.with_suffix(".schema.json").read_bytes(),
                         (ROOT / "Config/robot_params.schema.json").read_bytes())
        self.qyg("gen", "out")
        headers = list((self.root / "out").glob("*.hpp"))
        self.assertEqual(len(headers), 5)
        stamps = {p: p.stat().st_mtime_ns for p in headers}
        data = yaml.safe_load(self.original)
        data["chassis"]["steer_offset_deg"][1] = 73.25
        self.params.write_text(yaml.safe_dump(data), encoding="utf-8")
        self.qyg("gen", "out")
        for path in headers:
            if path.name == "chassis_config_values.hpp":
                self.assertIn("cfg.steer_offset_rad[1] = {ConfigDegToRad(73.25)}", path.read_text())
            else:
                self.assertEqual(path.stat().st_mtime_ns, stamps[path])

    def test_invalid_tuning_is_never_written(self):
        for key, value, error in [
            ("loader_id:", "256", "expected uint8_t"),
            ("yaw_gyro_axis:", "A", "expected GimbalGyroAxis"),
            ("normal_scale:", "0", "keyboard requires"),
            ("steer_offset_deg:", "[0, 1]", "exactly 4 items"),
            ("wheel_reverse:", "[true, false, 0, false]", "expected bool"),
            ("yaw_angle_kp:", ".nan", "expected float"),
            ("robot_id:", "1\n  robot_id: 2", "duplicate field"),
            ("default_rate_hz:", "1\n  typo: 2", "unknown field"),
        ]:
            with self.subTest(key=key):
                text = self.original.replace(key, key + " " + value + " #", 1)
                self.params.write_text(text, encoding="utf-8")
                self.qyg("sync", error=error)
                self.assertEqual(self.params.read_text(encoding="utf-8"), text)

    def test_bootstrap(self):
        self.params.unlink()
        self.qyg("sync")
        self.qyg("gen", "out")
        self.assertFalse(yaml.safe_load(self.params.read_text(encoding="utf-8"))["chassis"]["calibration_confirmed"])


if __name__ == "__main__":
    unittest.main()
