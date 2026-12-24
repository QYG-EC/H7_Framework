#!/usr/bin/env python3
"""Unit tests for qyg_board (CubeMX IOC sync and board consistency checks)."""
from __future__ import annotations

from contextlib import redirect_stderr, redirect_stdout
import io
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ConfigGen"))
import qyg_board  # noqa: E402


REPO_ROOT = Path(__file__).resolve().parents[2]
MIN_PROJECT_FILES = (
    "H7_BSP.ioc",
    "CMakeLists.txt",
    "Config/board_resources.yaml",
    "cmake/stm32cubemx/CMakeLists.txt",
    "Drivers/CMSIS/RTOS2/Include/cmsis_os2.h",
    "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c",
    "Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c",
    "Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_5.c",
    "Core/Src/main.c",
    "Core/Src/freertos.c",
    "Core/Src/fdcan.c",
    "User_File/Task/TransportTask.cpp",
    "User_Config/Board/board_config.h",
    "User_Config/Board/single_board_config.cpp",
    "User_Config/Board/gimbal_board_config.cpp",
    "User_Config/Board/chassis_board_config.cpp",
)


def _copy_min_project(dst: Path) -> None:
    for rel in MIN_PROJECT_FILES:
        src = REPO_ROOT / rel
        out = dst / rel
        out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, out)


def _run_check_captured(root: Path) -> tuple[int, str, str]:
    out_buf, err_buf = io.StringIO(), io.StringIO()
    with redirect_stdout(out_buf), redirect_stderr(err_buf):
        rc = qyg_board.run_board_check(root)
    return rc, out_buf.getvalue(), err_buf.getvalue()


class QygBoardCheckTests(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)
        _copy_min_project(self.root)

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_normal_project_passes(self) -> None:
        rc, out, err = _run_check_captured(self.root)
        self.assertEqual(rc, 0, err)
        self.assertEqual(err, "")
        self.assertIn("全部通过", out)

    def test_default_task_in_ioc_fails(self) -> None:
        ioc = self.root / "H7_BSP.ioc"
        ioc.write_text(
            ioc.read_text(encoding="utf-8")
            + "\nFREERTOS.Tasks01=defaultTask,24,1024,StartDefaultTask,Default,NULL,Dynamic,NULL,NULL\n",
            encoding="utf-8",
        )
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("defaultTask", err)

    def test_duplicate_usb_init_in_core_src_fails(self) -> None:
        main_c = self.root / "Core/Src/main.c"
        text = main_c.read_text(encoding="utf-8")
        main_c.write_text(text.replace("System_Init();", "System_Init();\n  MX_USB_DEVICE_Init();"), encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("MX_USB_DEVICE_Init", err)

    def test_ioc_fdcan_ram_overlap_and_divergence_fails(self) -> None:
        ioc = self.root / "H7_BSP.ioc"
        ioc.write_text(
            ioc.read_text(encoding="utf-8").replace("FDCAN2.MessageRAMOffset=853", "FDCAN2.MessageRAMOffset=10"),
            encoding="utf-8",
        )
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("重叠", err)
        self.assertIn("不一致", err)

    def test_board_config_designated_initializer_parses_and_passes(self) -> None:
        cfg = self.root / "User_Config/Board/single_board_config.cpp"
        cfg.write_text(
            '#include "board_config.h"\n'
            "const BoardHardware &BoardConfig_Get(void)\n"
            "{\n"
            "    static const BoardHardware hw = {\n"
            "        .gimbal_yaw_bus = &hfdcan2,\n"
            "        .gimbal_pitch_bus = &hfdcan1,\n"
            "        .chassis_wheel_bus = &hfdcan1,\n"
            "        .chassis_steer_bus = &hfdcan2,\n"
            "        .shoot_bus = &hfdcan3,\n"
            "        .imu = true,\n"
            "        .flash = true,\n"
            "        .adc = true,\n"
            "        .power = true,\n"
            "        .indicators = true,\n"
            "        .usb_debug = true,\n"
            "        .referee_uart = &huart1,\n"
            "        .vtm_uart = nullptr,\n"
            "    };\n"
            "    return hw;\n"
            "}\n",
            encoding="utf-8",
        )
        manifest = qyg_board.build_board_manifest(self.root)
        boards = manifest["boards"]
        assert isinstance(boards, dict)
        self.assertIn("SingleBoard", boards)
        self.assertEqual(boards["SingleBoard"]["referee_uart"], "USART1")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 0, err)

    def test_unparseable_board_config_fails_instead_of_dropping_board(self) -> None:
        cfg = self.root / "User_Config/Board/single_board_config.cpp"
        cfg.write_text(
            '#include "board_config.h"\n'
            "const BoardHardware &BoardConfig_Get(void) { return external_board(); }\n",
            encoding="utf-8",
        )
        with self.assertRaises(ValueError):
            qyg_board.build_board_manifest(self.root)
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("无法解析 SingleBoard", err)

    def test_missing_cmsis_rtos2_include_dir_fails(self) -> None:
        cm = self.root / "cmake/stm32cubemx/CMakeLists.txt"
        cm.write_text(
            cm.read_text(encoding="utf-8").replace(
                "    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/CMSIS/RTOS2/Include\n", ""
            ),
            encoding="utf-8",
        )
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("Drivers/CMSIS/RTOS2/Include", err)

    def test_fdcan_frame_format_mismatch(self) -> None:
        path = self.root / "Core/Src/fdcan.c"
        text = path.read_text(encoding="utf-8")
        path.write_text(text.replace("FDCAN_FRAME_CLASSIC", "FDCAN_FRAME_FD_BRS", 1), encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("FDCAN1.FrameFormat", err)

    def test_two_usb_calls_on_one_line(self) -> None:
        path = self.root / "User_File/Task/TransportTask.cpp"
        call = "MX_USB_DEVICE_Init();"
        path.write_text(path.read_text(encoding="utf-8").replace(call, f"{call} {call}"), encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("MX_USB_DEVICE_Init", err)

    def test_wrong_port_path_with_same_filename(self) -> None:
        path = self.root / "cmake/stm32cubemx/CMakeLists.txt"
        text = path.read_text(encoding="utf-8")
        path.write_text(text.replace("ARM_CM4F/port.c", "missing/port.c"), encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("port.c", err)

    def test_missing_heap_source_on_disk(self) -> None:
        (self.root / "Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_5.c").unlink()
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("heap_5.c", err)

    def test_new_task_with_usb_init_fails_until_removed(self) -> None:
        task = self.root / "User_File/Task/ExtraTask.cpp"
        task.write_text("void ExtraTask() { MX_USB_DEVICE_Init(); }\n", encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("ExtraTask.cpp:1", err)
        task.unlink()
        self.assertEqual(_run_check_captured(self.root)[0], 0)

    def test_missing_board_manifest_fails(self) -> None:
        (self.root / "Config/board_resources.yaml").unlink()
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("缺少板级资源清单", err)
        self.assertIn("qyg board sync", err)

    def test_dma_stream_collision_fails(self) -> None:
        ioc = self.root / "H7_BSP.ioc"
        ioc.write_text(
            ioc.read_text(encoding="utf-8").replace(
                "Dma.SPI2_TX.1.Instance=DMA1_Stream1", "Dma.SPI2_TX.1.Instance=DMA1_Stream0"
            ),
            encoding="utf-8",
        )
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("DMA 流冲突", err)


if __name__ == "__main__":
    unittest.main()
