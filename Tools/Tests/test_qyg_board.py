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
    "cmake/stm32cubemx/CMakeLists.txt",
    "Drivers/CMSIS/RTOS2/Include/cmsis_os2.h",
    "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c",
    "Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c",
    "Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_5.c",
    "Core/Src/main.c",
    "Core/Src/freertos.c",
    "Core/Src/fdcan.c",
    "Core/Src/stm32h7xx_it.c",
    "Core/Inc/FreeRTOSConfig.h",
    "User_File/Task/TransportTask.cpp",
    "Config/modules/default.yaml",
    "Config/modules/dual_gimbal.yaml",
    "Config/modules/dual_chassis.yaml",
    "Config/modules/single_board.yaml",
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

    def test_referee_and_vtm_dma_requirements(self) -> None:
        path = self.root / "Config/modules/default.yaml"
        template = path.read_text(encoding="utf-8").replace("referee_protocol: 2026", "referee_protocol: 2027")
        for field, uart, missing in (
            ("referee", "UART5", "TX DMA"),
            ("referee", "USART3", "RX DMA"),
            ("vtm", "USART3", "RX DMA"),
            ("vtm", "UART5", None),
        ):
            with self.subTest(field=field, uart=uart):
                path.write_text(
                    template.replace(f"  {field}: null", f"  {field}:\n    uart: {uart}"),
                    encoding="utf-8",
                )
                rc, _, err = _run_check_captured(self.root)
                self.assertEqual(rc, int(missing is not None), err)
                if missing:
                    self.assertIn(missing, err)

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

    def test_manifest_uart_conflict_fails(self) -> None:
        path = self.root / "Config/modules/single_board.yaml"
        path.write_text(
            path.read_text(encoding="utf-8").replace("uart: UART5", "uart: USART1"),
            encoding="utf-8",
        )
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("串口冲突", err)

    def test_unparseable_manifest_fails_instead_of_dropping(self) -> None:
        path = self.root / "Config/modules/default.yaml"
        path.write_text("modules: [Gimbal\n", encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("YAML 语法错误", err)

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

    def test_fd_transport_requires_cubemx_fd(self) -> None:
        path = self.root / "Config/modules/dual_chassis.yaml"
        path.write_text(path.read_text().replace("  board_transport:", "  board_transport:\n    fd: true"))
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("peripherals.board_transport.fd 需要 FDCAN3", err)
        ioc = self.root / "H7_BSP.ioc"
        ioc.write_text(ioc.read_text() + "\nFDCAN3.FrameFormat=FDCAN_FRAME_FD_NO_BRS\n")
        source = self.root / "Core/Src/fdcan.c"
        source.write_text(source.read_text().replace(
            "hfdcan3.Init.FrameFormat = FDCAN_FRAME_CLASSIC;",
            "hfdcan3.Init.FrameFormat = FDCAN_FRAME_FD_NO_BRS;",
        ))
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 0, err)

    def test_fdcan_hal_message_ram_limit(self) -> None:
        ioc = self.root / "H7_BSP.ioc"
        # 97 words starting at 2463 would put HAL EndAddress one word past the limit.
        ioc.write_text(ioc.read_text().replace("FDCAN3.MessageRAMOffset=1706", "FDCAN3.MessageRAMOffset=2463"))
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("HAL 上限", err)

    def test_fdcan_frame_format_mismatch(self) -> None:
        path = self.root / "Core/Src/fdcan.c"
        text = path.read_text(encoding="utf-8")
        path.write_text(text.replace("FDCAN_FRAME_CLASSIC", "FDCAN_FRAME_FD_BRS", 1), encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("FDCAN1.FrameFormat", err)

    def test_two_usb_calls_on_one_line(self) -> None:
        path = self.root / "User_File/Task/TransportTask.cpp"
        call = "USB_Device_Init();"
        path.write_text(path.read_text(encoding="utf-8").replace(call, f"{call} {call}"), encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("USB_Device_Init", err)

    def test_missing_usb_irq_dispatch_in_it_fails(self) -> None:
        it_c = self.root / "Core/Src/stm32h7xx_it.c"
        it_c.write_text(
            it_c.read_text(encoding="utf-8").replace("BSP_USB_OTG_HS_IRQHandler();", ""),
            encoding="utf-8",
        )
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("BSP_USB_OTG_HS_IRQHandler", err)

    def test_usb_bridge_requires_rx_and_tx_dma(self) -> None:
        path = self.root / "Config/modules/default.yaml"
        text = path.read_text(encoding="utf-8").replace(
            "  usb_debug: false\n",
            "  usb_debug: false\n"
            "  usb:\n"
            "    stack: cherryusb\n"
            "    ports:\n"
            "      - id: br\n"
            "        role: uart_bridge\n"
            "        uart: UART5\n",
        )
        path.write_text(text, encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("TX DMA", err)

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

    def test_bsp_autogen_tracks_ioc_peripherals_and_dma(self) -> None:
        import qyg_bsp

        inv = qyg_bsp.parse_bsp_inventory(self.root)
        h_text = qyg_bsp.render_bsp_generated_h(inv)
        cpp_text = qyg_bsp.render_bsp_generated_cpp(inv)

        # Only IOC-enabled SPI/ADC/OSPI and DMA-managed UARTs are generated.
        self.assertIn("SPI2_Manage_Object", cpp_text)
        self.assertIn("SPI6_Manage_Object", cpp_text)
        self.assertNotIn("SPI1_Manage_Object", cpp_text)
        self.assertIn("ADC1_Manage_Object", cpp_text)
        self.assertNotIn("ADC2_Manage_Object", cpp_text)
        self.assertIn("OSPI2_Manage_Object", cpp_text)
        self.assertNotIn("OSPI1_Manage_Object", cpp_text)
        self.assertIn("USART1_Manage_Object", h_text)
        self.assertNotIn("USART3_Manage_Object", cpp_text)

        # Adding RX DMA to USART3 in IOC automatically registers USART3_Manage_Object.
        ioc = self.root / "H7_BSP.ioc"
        text = ioc.read_text(encoding="utf-8").replace(
            "Dma.Request12=UART8_RX", "Dma.Request12=USART3_RX"
        ).replace(
            "Dma.UART8_RX.12.", "Dma.USART3_RX.12."
        )
        ioc.write_text(text, encoding="utf-8")
        inv2 = qyg_bsp.parse_bsp_inventory(self.root)
        cpp2 = qyg_bsp.render_bsp_generated_cpp(inv2)
        self.assertIn("USART3_Manage_Object", cpp2)
        self.assertIn("if (huart->Instance == USART3)", cpp2)

    def test_bsp_device_requirements(self) -> None:
        ioc = self.root / "H7_BSP.ioc"
        orig = ioc.read_text(encoding="utf-8")
        for old, new, expected in (
            ("USART1_RX.7.MemDataAlignment=DMA_MDATAALIGN_BYTE", "USART1_RX.7.MemDataAlignment=DMA_MDATAALIGN_WORD", "USART1_RX"),
            ("USART1_TX.8.PeriphDataAlignment=DMA_PDATAALIGN_BYTE", "USART1_TX.8.PeriphDataAlignment=DMA_PDATAALIGN_HALFWORD", "USART1_TX"),
            ("USART1_RX.7.MemInc=DMA_MINC_ENABLE", "USART1_RX.7.MemInc=DMA_MINC_DISABLE", "USART1_RX"),
            ("ADC_CONVERSIONDATA_DMA_CIRCULAR", "ADC_CONVERSIONDATA_DR", "ADC1"),
            ("Dma.Request11=ADC1", "", "ADC1"),
            ("ADC1.11.MemDataAlignment=DMA_MDATAALIGN_HALFWORD", "ADC1.11.MemDataAlignment=DMA_MDATAALIGN_WORD", "ADC1"),
            ("Dma.Request2=UART5_RX", "", "UART5"),
            ("UART5.BaudRate=100000", "UART5.BaudRate=115200", "100000"),
            ("UART5.Mode=MODE_RX", "UART5.Mode=MODE_TX", "S.BUS"),
            ("UART5.Parity=PARITY_EVEN", "UART5.Parity=PARITY_NONE", "S.BUS"),
            ("UART5.WordLength=WORDLENGTH_9B", "UART5.WordLength=WORDLENGTH_8B", "S.BUS"),
            ("UART5.StopBits=UART_STOPBITS_2", "UART5.StopBits=UART_STOPBITS_1", "S.BUS"),
            ("NVIC.OCTOSPI2_IRQn=true", "NVIC.OCTOSPI2_IRQn=false", "OCTOSPI2_IRQn"),
            ("NVIC.EXTI15_10_IRQn=true", "NVIC.EXTI15_10_IRQn=false", "EXTI15_10_IRQn"),
        ):
            with self.subTest(old=old):
                self.assertIn(old, orig)
                ioc.write_text(orig.replace(old, new), encoding="utf-8")
                rc, _, err = _run_check_captured(self.root)
                self.assertEqual(rc, 1, err)
                self.assertIn(expected, err)

    def test_uart_role_errors_match_board_checks(self) -> None:
        import qyg_bsp
        inventory = qyg_bsp.parse_bsp_inventory(self.root, "dual_chassis", inspect=True)
        ports = {u.name: u.role_errors for u in inventory.uarts}
        self.assertNotIn("remote", ports["UART5"])
        self.assertIn("TX DMA", ports["UART5"]["referee"])
        self.assertIn("S.BUS", ports["UART7"]["remote"])
        self.assertIn("RX DMA", ports["USART3"]["vtm"])
        self.assertNotIn("vtm", ports["USART1"])
        props = qyg_board.parse_ioc(self.root / "H7_BSP.ioc")
        for role, uart in (("referee", "UART5"), ("remote", "UART7"), ("vtm", "USART3")):
            errors = qyg_bsp.device_binding_errors(props, {role: {"uart": uart}})
            self.assertIn(ports[uart][role], errors[0])

    def test_remote_binding_checks_actual_uart(self) -> None:
        path = self.root / "Config/modules/dual_gimbal.yaml"
        path.write_text(path.read_text().replace("uart: UART5", "uart: UART7"))
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("UART7", err)
        self.assertIn("S.BUS", err)

    def test_spi2_requires_both_dma_channels(self) -> None:
        ioc = self.root / "H7_BSP.ioc"
        orig = ioc.read_text(encoding="utf-8")
        for missing in (("RX",), ("TX",), ("RX", "TX")):
            with self.subTest(missing=missing):
                lines = [line for line in orig.splitlines() if not any(
                    line.endswith(f"=SPI2_{direction}") for direction in missing
                )]
                ioc.write_text("\n".join(lines) + "\n", encoding="utf-8")
                rc, _, err = _run_check_captured(self.root)
                self.assertEqual(rc, 1, err)
                for direction in missing:
                    self.assertIn(f"SPI2 {direction} DMA", err)

    def test_tim4_irq_must_be_present_and_enabled(self) -> None:
        ioc = self.root / "H7_BSP.ioc"
        orig = ioc.read_text(encoding="utf-8")
        irq = next(line for line in orig.splitlines() if line.startswith("NVIC.TIM4_IRQn="))
        for replacement in ("", irq.replace("=true", "=false")):
            with self.subTest(replacement=replacement):
                ioc.write_text(orig.replace(irq, replacement), encoding="utf-8")
                rc, _, err = _run_check_captured(self.root)
                self.assertEqual(rc, 1, err)
                self.assertIn("TIM4_IRQn", err)

    def test_dma_direction_matches_request(self) -> None:
        ioc = self.root / "H7_BSP.ioc"
        orig = ioc.read_text(encoding="utf-8")
        for request in ("USART1_RX", "USART1_TX", "SPI2_RX", "SPI2_TX", "ADC1"):
            line = next(s for s in orig.splitlines() if s.startswith(f"Dma.{request}.") and ".Direction=" in s)
            key, expected = line.split("=")
            wrong = "DMA_PERIPH_TO_MEMORY" if request.endswith("_TX") else "DMA_MEMORY_TO_PERIPH"
            for replacement in ("", f"{key}={wrong}"):
                with self.subTest(request=request, replacement=replacement):
                    ioc.write_text(orig.replace(line, replacement), encoding="utf-8")
                    rc, _, err = _run_check_captured(self.root)
                    self.assertEqual(rc, 1, err)
                    self.assertIn(request, err)
                    self.assertIn(expected, err)

    def test_nvic_missing_uart_irq_and_bad_dma_mode_and_rtos_priority_fail(self) -> None:
        # 1. Disabling USART1_IRQn when USART1 has RX/TX DMA must fail.
        ioc = self.root / "H7_BSP.ioc"
        orig = ioc.read_text(encoding="utf-8")
        ioc.write_text(orig.replace("NVIC.USART1_IRQn=true", "NVIC.USART1_IRQn=false"), encoding="utf-8")
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("USART1_IRQn", err)

        # 2. UART RX DMA set to DMA_CIRCULAR must fail.
        ioc.write_text(
            orig.replace("Dma.USART1_RX.7.Mode=DMA_NORMAL", "Dma.USART1_RX.7.Mode=DMA_CIRCULAR"),
            encoding="utf-8",
        )
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("DMA_NORMAL", err)

        # 3. FDCAN1_IT0_IRQn preempt priority < 5 (FreeRTOS max syscall priority) must fail.
        ioc.write_text(
            orig.replace("NVIC.FDCAN1_IT0_IRQn=true\\:7", "NVIC.FDCAN1_IT0_IRQn=true\\:3"),
            encoding="utf-8",
        )
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY", err)

        # 4. ADC1 circular conversion with DMA_NORMAL must fail.
        ioc.write_text(
            orig.replace("Dma.ADC1.11.Mode=DMA_CIRCULAR", "Dma.ADC1.11.Mode=DMA_NORMAL"),
            encoding="utf-8",
        )
        rc, _, err = _run_check_captured(self.root)
        self.assertEqual(rc, 1)
        self.assertIn("DMA_CIRCULAR", err)


if __name__ == "__main__":
    unittest.main()
