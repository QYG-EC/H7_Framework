#!/usr/bin/env python3
"""Environment diagnostics and CubeMX IOC / manifest binding checks for qyg."""
from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

import yaml


IOC_NAME = "H7_BSP.ioc"
# HAL compares the exclusive EndAddress against the address of the last word.
FDCAN_RAM_LIMIT_WORDS = 2560 - 1
FDCAN_DATA_WORDS = {
    "FDCAN_DATA_BYTES_8": 2,
    "FDCAN_DATA_BYTES_12": 3,
    "FDCAN_DATA_BYTES_16": 4,
    "FDCAN_DATA_BYTES_20": 5,
    "FDCAN_DATA_BYTES_24": 6,
    "FDCAN_DATA_BYTES_32": 8,
    "FDCAN_DATA_BYTES_48": 12,
    "FDCAN_DATA_BYTES_64": 16,
}
FDCAN_RAM_INT_FIELDS = (
    "MessageRAMOffset",
    "StdFiltersNbr",
    "ExtFiltersNbr",
    "RxFifo0ElmtsNbr",
    "RxFifo1ElmtsNbr",
    "RxBuffersNbr",
    "TxEventsNbr",
    "TxBuffersNbr",
    "TxFifoQueueElmtsNbr",
)
FDCAN_RAM_SIZE_FIELDS = (
    "RxFifo0ElmtSize",
    "RxFifo1ElmtSize",
    "RxBufferSize",
    "TxElmtSize",
)


@dataclass(frozen=True)
class BoardDiagnostic:
    severity: str  # "error" | "warning"
    location: str
    message: str


def _rel_posix(path: Path, root: Path) -> str:
    try:
        return os.path.relpath(path.resolve(), root.resolve()).replace("\\", "/")
    except ValueError:
        return path.resolve().as_posix()


def _strip_c_comments(text: str) -> str:
    def _repl(match: re.Match[str]) -> str:
        block = match.group(0)
        if block.startswith("/*"):
            return "\n" * block.count("\n")
        return ""

    return re.sub(r"/\*.*?\*/|//[^\n]*", _repl, text, flags=re.S)


def _strip_cmake_comments(text: str) -> str:
    return "\n".join(re.sub(r"#.*$", "", line) for line in text.splitlines())


def _natural_key(text: str) -> tuple[tuple[int, int | str], ...]:
    parts = re.split(r"(\d+)", text)
    return tuple((0, int(p)) if p.isdigit() else (1, p) for p in parts if p)


def _parse_version_tuple(text: str) -> tuple[int, ...] | None:
    match = re.search(r"(\d+)\.(\d+)(?:\.(\d+))?", text)
    if not match:
        return None
    return tuple(int(g) for g in match.groups() if g is not None)


def _probe_command(executable: str, version_arg: str = "--version") -> tuple[str | None, str | None]:
    resolved = shutil.which(executable)
    if not resolved:
        return None, None
    try:
        proc = subprocess.run(
            [resolved, version_arg],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return resolved, None
    output = (proc.stdout or proc.stderr or "").strip()
    first_line = output.splitlines()[0].strip() if output else ""
    return resolved, first_line or None


def parse_ioc(ioc_path: Path) -> dict[str, str]:
    props: dict[str, str] = {}
    for raw_line in ioc_path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        props[key.strip()] = value.strip()
    return props


def _extract_ips(props: dict[str, str]) -> list[str]:
    ips = [value for key, value in props.items() if re.fullmatch(r"Mcu\.IP\d+", key) and value]
    return sorted(set(ips), key=_natural_key)


def _extract_dma_requests(props: dict[str, str]) -> list[dict[str, str]]:
    requests: list[dict[str, str]] = []
    for key, req_name in props.items():
        match = re.fullmatch(r"Dma\.Request(\d+)", key)
        if not match or not req_name:
            continue
        idx = match.group(1)
        prefix = f"Dma.{req_name}.{idx}."
        entry = {
            "request": req_name,
            "instance": props.get(prefix + "Instance", ""),
            "direction": props.get(prefix + "Direction", ""),
            "mode": props.get(prefix + "Mode", ""),
            "priority": props.get(prefix + "Priority", ""),
        }
        requests.append(entry)
    requests.sort(key=lambda item: (_natural_key(item["request"]), _natural_key(item["instance"])))
    return requests


def _fdcan_ram_words_from_params(params: dict[str, int | str]) -> int:
    def _data_words(key: str) -> int:
        val = str(params.get(key, "FDCAN_DATA_BYTES_8"))
        return FDCAN_DATA_WORDS.get(val, 2)

    std_filters = int(params.get("StdFiltersNbr", 0))
    ext_filters = int(params.get("ExtFiltersNbr", 0))
    rx_fifo0 = int(params.get("RxFifo0ElmtsNbr", 0))
    rx_fifo1 = int(params.get("RxFifo1ElmtsNbr", 0))
    rx_bufs = int(params.get("RxBuffersNbr", 0))
    tx_events = int(params.get("TxEventsNbr", 0))
    tx_bufs = int(params.get("TxBuffersNbr", 0))
    tx_fifo_q = int(params.get("TxFifoQueueElmtsNbr", 0))

    return (
        std_filters * 1
        + ext_filters * 2
        + rx_fifo0 * (2 + _data_words("RxFifo0ElmtSize"))
        + rx_fifo1 * (2 + _data_words("RxFifo1ElmtSize"))
        + rx_bufs * (2 + _data_words("RxBufferSize"))
        + tx_events * 2
        + (tx_bufs + tx_fifo_q) * (2 + _data_words("TxElmtSize"))
    )


def parse_fdcan_ioc(props: dict[str, str]) -> dict[str, dict[str, int | str]]:
    instances: dict[str, dict[str, int | str]] = {}
    for ip in _extract_ips(props):
        if not re.fullmatch(r"FDCAN\d+", ip):
            continue
        params: dict[str, int | str] = {
            "FrameFormat": props.get(f"{ip}.FrameFormat", "FDCAN_FRAME_CLASSIC"),
        }
        for field in FDCAN_RAM_INT_FIELDS:
            raw = props.get(f"{ip}.{field}", "0")
            params[field] = int(raw) if re.fullmatch(r"\d+", raw) else 0
        for field in FDCAN_RAM_SIZE_FIELDS:
            params[field] = props.get(f"{ip}.{field}", "FDCAN_DATA_BYTES_8")
        instances[ip] = params
    return instances


def parse_fdcan_c(fdcan_c_path: Path) -> dict[str, dict[str, int | str]]:
    if not fdcan_c_path.is_file():
        return {}
    text = _strip_c_comments(fdcan_c_path.read_text(encoding="utf-8", errors="replace"))
    instances: dict[str, dict[str, int | str]] = {}
    for match in re.finditer(r"\bhfdcan(\d+)\.Init\.(\w+)\s*=\s*([^;]+);", text):
        idx, field, raw_val = match.groups()
        name = f"FDCAN{idx}"
        val = raw_val.strip()
        if re.fullmatch(r"\d+", val):
            parsed: int | str = int(val)
        else:
            parsed = val
        instances.setdefault(name, {})[field] = parsed
    for params in instances.values():
        for field in FDCAN_RAM_INT_FIELDS:
            params.setdefault(field, 0)
        for field in FDCAN_RAM_SIZE_FIELDS:
            params.setdefault(field, "FDCAN_DATA_BYTES_8")
    return instances


def _load_manifest_bindings(root: Path, props: dict[str, str], manifest: str | None) -> tuple[dict[str, dict[str, object]], list[BoardDiagnostic]]:
    import qyg_bsp
    import qyg_modules

    bindings: dict[str, dict[str, object]] = {}
    diags: list[BoardDiagnostic] = []
    names = qyg_modules.list_manifest_names(root)
    if manifest is not None:
        if manifest not in names:
            return bindings, [BoardDiagnostic("error", manifest, "未找到指定清单")]
        names = [manifest]
    if not names:
        diags.append(
            BoardDiagnostic(
                "error",
                qyg_modules.MODULES_DIR_REL.as_posix(),
                f"未找到任何模块清单（{qyg_modules.MODULES_DIR_REL.as_posix()}/*.yaml）。",
            )
        )
        return bindings, diags

    for name in names:
        path = qyg_modules.manifest_path(root, name)
        rel = _rel_posix(path, root)
        raw, parse_diags = qyg_modules._parse_yaml_strict(path.read_text(encoding="utf-8"), rel)
        for pd in parse_diags:
            if pd.severity == "error":
                diags.append(BoardDiagnostic("error", pd.location, pd.message))
        if raw is None or any(d.severity == "error" for d in parse_diags):
            continue
        resolved = qyg_modules.resolve_manifest(root, name)
        periph = resolved.peripherals
        if resolved.transport_fd and resolved.transport_bus:
            error = transport_fd_error(props, resolved.transport_bus, resolved.transport_sizes)
            if error:
                diags.append(BoardDiagnostic("error", rel, error))
        for msg in qyg_bsp.device_binding_errors(props, periph):
            diags.append(BoardDiagnostic("error", rel, msg))
        remote = periph.get("remote") if isinstance(periph.get("remote"), dict) else None
        referee = periph.get("referee") if isinstance(periph.get("referee"), dict) else None
        vtm = periph.get("vtm") if isinstance(periph.get("vtm"), dict) else None
        can_bindings: list[tuple[str, str]] = []
        if resolved.supercap_bus:
            can_bindings.append(("peripherals.supercap.bus", resolved.supercap_bus))
        if resolved.transport_enabled and resolved.transport_bus:
            can_bindings.append(("peripherals.board_transport.bus", resolved.transport_bus))
        for m_name, m in resolved.motors.items():
            can_bindings.append((f"motors.{m_name}.bus", m.bus))
        bindings[name] = {
            "can_bindings": can_bindings,
            "referee_uart": referee.get("uart") if referee else None,
            "vtm_uart": vtm.get("uart") if vtm else None,
            "remote_uart": remote.get("uart") if remote else None,
        }

    return bindings, diags


def _extract_freertos_tasks(props: dict[str, str]) -> list[str]:
    tasks: list[str] = []
    for key in sorted(props, key=_natural_key):
        if re.fullmatch(r"FREERTOS\.Tasks\d+", key) and props[key]:
            tasks.append(f"{key}={props[key]}")
    return tasks


def run_doctor(root: Path) -> int:
    print("qyg doctor — 开发环境检查")
    failed = False

    def _row(status: str, label: str, detail: str) -> None:
        tag = f"[{status}]"
        print(f"  {tag:<6} {label:<13} {detail}")

    py_ver = sys.version_info[:3]
    py_ok = py_ver >= (3, 9, 0)
    _row("OK" if py_ok else "FAIL", "Python", f"{py_ver[0]}.{py_ver[1]}.{py_ver[2]} ({sys.executable})")
    if not py_ok:
        failed = True

    yaml_ver = getattr(yaml, "__version__", "unknown")
    _row("OK", "PyYAML", yaml_ver)

    cmake_path, cmake_line = _probe_command("cmake")
    cmake_ver = _parse_version_tuple(cmake_line or "")
    cmake_ok = bool(cmake_path and cmake_ver and cmake_ver >= (3, 22))
    cmake_desc = f"{cmake_line} ({cmake_path})" if cmake_path else "未在 PATH 中找到（需要 >= 3.22）"
    _row("OK" if cmake_ok else "FAIL", "CMake", cmake_desc)
    if not cmake_ok:
        failed = True

    ninja_path, ninja_line = _probe_command("ninja")
    ninja_ok = bool(ninja_path)
    ninja_desc = f"{ninja_line} ({ninja_path})" if ninja_path else "未在 PATH 中找到"
    _row("OK" if ninja_ok else "FAIL", "Ninja", ninja_desc)
    if not ninja_ok:
        failed = True

    arm_path, arm_line = _probe_command("arm-none-eabi-gcc")
    arm_ok = bool(arm_path)
    arm_desc = f"{arm_line} ({arm_path})" if arm_path else "未在 PATH 中找到"
    _row("OK" if arm_ok else "FAIL", "GNU Arm GCC", arm_desc)
    if not arm_ok:
        failed = True

    git_path, git_line = _probe_command("git")
    _row("OK" if git_path else "INFO", "Git", git_line or "未找到（可选）")

    node_path, node_line = _probe_command("node")
    _row("OK" if node_path else "INFO", "Node.js", node_line or "未找到（仅导出架构图需要）")

    ioc_path = root / IOC_NAME
    if ioc_path.is_file():
        props = parse_ioc(ioc_path)
        cube_ver = props.get("MxCube.Version", "unknown")
        fw_pkg = props.get("ProjectManager.FirmwarePackage", "unknown")
        _row("INFO", "CubeMX IOC", f"{IOC_NAME} (CubeMX {cube_ver}, {fw_pkg})")
    else:
        _row("FAIL", "CubeMX IOC", f"缺少 {IOC_NAME}")
        failed = True

    if failed:
        print("doctor: 存在未满足的必需环境项。", file=sys.stderr)
        return 1
    print("doctor: 所有必需工具链与环境项检查通过。")
    return 0


def _find_call_lines(path: Path, symbol: str) -> list[int]:
    if not path.is_file():
        return []
    stripped = _strip_c_comments(path.read_text(encoding="utf-8", errors="replace"))
    lines: list[int] = []
    call_pat = re.compile(rf"(?<!\w){re.escape(symbol)}\s*\(")
    decl_pat = re.compile(rf"^\s*(?:static\s+|extern\s+(?:\"C\"\s+)?|__weak\s+)?void\s+{re.escape(symbol)}\s*\(")
    for lineno, line in enumerate(stripped.splitlines(), 1):
        declaration = decl_pat.search(line)
        start = declaration.end() if declaration else 0
        lines.extend(lineno for _ in call_pat.finditer(line, start))
    return lines


def _check_default_task_and_startup(root: Path, props: dict[str, str], diags: list[BoardDiagnostic]) -> None:
    for entry in _extract_freertos_tasks(props):
        if "defaultTask" in entry or "StartDefaultTask" in entry:
            diags.append(
                BoardDiagnostic(
                    "error",
                    IOC_NAME,
                    f"检测到 CubeMX 默认任务 ({entry})；请在 CubeMX 任务列表中删除 defaultTask 后重新生成。",
                )
            )

    freertos_c = root / "Core/Src/freertos.c"
    if freertos_c.is_file():
        stripped = _strip_c_comments(freertos_c.read_text(encoding="utf-8", errors="replace"))
        for lineno, line in enumerate(stripped.splitlines(), 1):
            if re.search(r"\b(?:defaultTask|StartDefaultTask)\b", line):
                diags.append(
                    BoardDiagnostic(
                        "error",
                        f"Core/Src/freertos.c:{lineno}",
                        "检测到 CubeMX 默认任务符号 (defaultTask/StartDefaultTask)，会额外占用 4 KiB 栈并可能重复初始化 USB。",
                    )
                )
        board_task_calls = _find_call_lines(freertos_c, "Board_CreateTasks")
        if len(board_task_calls) != 1:
            diags.append(
                BoardDiagnostic(
                    "error",
                    "Core/Src/freertos.c",
                    f"期望调用 Board_CreateTasks() 1 次，实际检测到 {len(board_task_calls)} 次。",
                )
            )
    else:
        diags.append(BoardDiagnostic("error", "Core/Src/freertos.c", "缺少 Core/Src/freertos.c。"))

    main_c = root / "Core/Src/main.c"
    if main_c.is_file():
        for symbol in ("System_Init", "MX_FREERTOS_Init"):
            calls = _find_call_lines(main_c, symbol)
            if len(calls) != 1:
                diags.append(
                    BoardDiagnostic(
                        "error",
                        "Core/Src/main.c",
                        f"期望调用 {symbol}() 1 次，实际检测到 {len(calls)} 次。",
                    )
                )
    else:
        diags.append(BoardDiagnostic("error", "Core/Src/main.c", "缺少 Core/Src/main.c。"))


def _check_usb_init(root: Path, diags: list[BoardDiagnostic]) -> None:
    core_src = root / "Core/Src"
    if core_src.is_dir():
        for path in sorted(core_src.glob("*.c")):
            for sym in ("MX_USB_DEVICE_Init", "USB_Device_Init"):
                calls = _find_call_lines(path, sym)
                for lineno in calls:
                    diags.append(
                        BoardDiagnostic(
                            "error",
                            f"{_rel_posix(path, root)}:{lineno}",
                            f"Core/Src 中不应直接调用 {sym}()，框架 USB 初始化应仅由 Transport_Task 执行。",
                        )
                    )
        it_c = core_src / "stm32h7xx_it.c"
        if it_c.is_file():
            irq_calls = _find_call_lines(it_c, "BSP_USB_OTG_HS_IRQHandler")
            if len(irq_calls) != 1:
                diags.append(
                    BoardDiagnostic(
                        "error",
                        "Core/Src/stm32h7xx_it.c",
                        f"期望在 OTG_HS_IRQHandler 中调用 BSP_USB_OTG_HS_IRQHandler() 1 次，实际检测到 {len(irq_calls)} 次。",
                    )
                )

    task_dir = root / "User_File/Task"
    usb_init_calls: list[tuple[str, int]] = []
    if task_dir.is_dir():
        for path in sorted(task_dir.glob("*.c*")):
            for lineno in _find_call_lines(path, "MX_USB_DEVICE_Init"):
                diags.append(
                    BoardDiagnostic(
                        "error",
                        f"{_rel_posix(path, root)}:{lineno}",
                        "Task 中不应直接调用 MX_USB_DEVICE_Init()，请统一调用 USB_Device_Init() 以支持切换 USB 协议栈。",
                    )
                )
            for lineno in _find_call_lines(path, "USB_Device_Init"):
                usb_init_calls.append((_rel_posix(path, root), lineno))
    if len(usb_init_calls) != 1 or not usb_init_calls[0][0].endswith("TransportTask.cpp"):
        detail = ", ".join(f"{p}:{ln}" for p, ln in usb_init_calls) or "0 次"
        diags.append(
            BoardDiagnostic(
                "error",
                "User_File/Task/TransportTask.cpp",
                f"期望仅在 TransportTask.cpp 中调用 USB_Device_Init() 1 次，实际检测到: {detail}。",
            )
        )


def _validate_fdcan_ranges(
    source_label: str,
    instances: dict[str, dict[str, int | str]],
    diags: list[BoardDiagnostic],
) -> None:
    ranges: list[tuple[int, int, str]] = []
    for name in sorted(instances, key=_natural_key):
        params = instances[name]
        offset = int(params.get("MessageRAMOffset", 0))
        words = _fdcan_ram_words_from_params(params)
        end = offset + words
        if end > FDCAN_RAM_LIMIT_WORDS:
            diags.append(
                BoardDiagnostic(
                    "error",
                    source_label,
                    f"{name} Message RAM 区间 [{offset}, {end}) 超出 STM32H7 HAL 上限 {FDCAN_RAM_LIMIT_WORDS} words。",
                )
            )
        ranges.append((offset, end, name))

    ranges.sort()
    for (s1, e1, n1), (s2, e2, n2) in zip(ranges, ranges[1:]):
        if e1 > s2:
            diags.append(
                BoardDiagnostic(
                    "error",
                    source_label,
                    f"{n1} [{s1}, {e1}) 与 {n2} [{s2}, {e2}) 的 Message RAM 区间重叠。",
                )
            )


def transport_fd_error(props: dict[str, str], bus: str, sizes: dict[str, int]) -> str | None:
    params = parse_fdcan_ioc(props).get(bus)
    if not params or params["FrameFormat"] not in ("FDCAN_FRAME_FD_NO_BRS", "FDCAN_FRAME_FD_BRS"):
        return (f"peripherals.board_transport.fd 需要 {bus} 支持 CAN-FD，请在 CubeMX 中启用 FD "
                "并重新生成代码，或将板间帧格式改为 Classic CAN")
    if not params["RxFifo0ElmtsNbr"] or not params["TxFifoQueueElmtsNbr"]:
        return f"peripherals.board_transport.fd 需要在 CubeMX 为 {bus} 配置非空 RX FIFO0 和 TX FIFO/Queue"
    for field, needed in sizes.items():
        if FDCAN_DATA_WORDS.get(str(params[field]), 0) * 4 < needed:
            return f"peripherals.board_transport: 请在 CubeMX 将 {bus}.{field} 设为至少 {needed} 字节并重新生成代码"
    return None


def _check_fdcan_message_ram(root: Path, props: dict[str, str], diags: list[BoardDiagnostic]) -> None:
    ioc_instances = parse_fdcan_ioc(props)
    c_instances = parse_fdcan_c(root / "Core/Src/fdcan.c")

    if ioc_instances:
        _validate_fdcan_ranges(IOC_NAME, ioc_instances, diags)
    if c_instances:
        _validate_fdcan_ranges("Core/Src/fdcan.c", c_instances, diags)

    if ioc_instances and not c_instances:
        diags.append(
            BoardDiagnostic("error", "Core/Src/fdcan.c", f"{IOC_NAME} 启用了 FDCAN，但未在 Core/Src/fdcan.c 中找到初始化配置。")
        )
        return

    ioc_names = set(ioc_instances)
    c_names = set(c_instances)
    if ioc_names != c_names:
        diags.append(
            BoardDiagnostic(
                "error",
                "Core/Src/fdcan.c",
                f"{IOC_NAME} ({', '.join(sorted(ioc_names, key=_natural_key)) or '无'}) 与 "
                f"Core/Src/fdcan.c ({', '.join(sorted(c_names, key=_natural_key)) or '无'}) 的 FDCAN 实例不一致，请重新生成代码。",
            )
        )

    for name in sorted(ioc_names & c_names, key=_natural_key):
        ioc_p = ioc_instances[name]
        c_p = c_instances[name]
        for field in ("FrameFormat", *FDCAN_RAM_INT_FIELDS, *FDCAN_RAM_SIZE_FIELDS):
            if ioc_p.get(field) != c_p.get(field):
                diags.append(
                    BoardDiagnostic(
                        "error",
                        "Core/Src/fdcan.c",
                        f"{name}.{field} 在 {IOC_NAME} ({ioc_p.get(field)}) 与 Core/Src/fdcan.c ({c_p.get(field)}) 中不一致，请重新生成代码。",
                    )
                )


def _check_dma_and_board_bindings(root: Path, props: dict[str, str], diags: list[BoardDiagnostic], manifest: str | None) -> None:
    ips = set(_extract_ips(props))
    enabled_uarts = {ip for ip in ips if re.fullmatch(r"U(?:S)?ART\d+", ip)}
    usart_c = root / "Core/Src/usart.c"
    if usart_c.is_file():
        source = _strip_c_comments(usart_c.read_text(encoding="utf-8"))
        for port in sorted(enabled_uarts):
            handle = "huart" + re.search(r"\d+", port)[0]
            for field, default in (("BaudRate", "115200"), ("WordLength", "WORDLENGTH_8B"),
                                   ("StopBits", "STOPBITS_1"), ("Parity", "PARITY_NONE"), ("Mode", "MODE_TX_RX")):
                value = props.get(f"{port}.{field}", default).removeprefix("UART_")
                match = re.search(rf"\b{handle}\.Init\.{field}\s*=\s*(\w+)\s*;", source)
                if not match or match[1].removeprefix("UART_").rstrip("UL") != value:
                    diags.append(BoardDiagnostic("error", "Core/Src/usart.c",
                        f"{port}.{field} 与 IOC 不一致，请用 CubeMX 重新生成代码。"))
    dma_requests = _extract_dma_requests(props)

    stream_owners: dict[str, list[str]] = {}
    for item in dma_requests:
        stream = item["instance"]
        if stream:
            stream_owners.setdefault(stream, []).append(item["request"])
    for stream, reqs in sorted(stream_owners.items(), key=lambda kv: _natural_key(kv[0])):
        if len(reqs) > 1:
            diags.append(
                BoardDiagnostic(
                    "error",
                    IOC_NAME,
                    f"DMA 流冲突: {stream} 同时分配给 {', '.join(reqs)}。",
                )
            )

    manifests, manifest_parse_diags = _load_manifest_bindings(root, props, manifest)
    diags.extend(manifest_parse_diags)

    for manifest_name, cfg in manifests.items():
        rel = f"Config/modules/{manifest_name}.yaml"
        can_bindings = cfg.get("can_bindings", [])
        assert isinstance(can_bindings, list)
        for bus_field, bus in can_bindings:
            if isinstance(bus, str) and bus not in ips:
                diags.append(
                    BoardDiagnostic(
                        "error",
                        rel,
                        f"{manifest_name}.{bus_field} 引用了 {bus}，但 {IOC_NAME} 未启用该外设。",
                    )
                )

        uart_owners: dict[str, list[str]] = {}
        for uart_field in ("referee_uart", "vtm_uart", "remote_uart"):
            handle = cfg.get(uart_field)
            if not isinstance(handle, str):
                continue
            uart_owners.setdefault(handle, []).append(uart_field)
            if handle not in enabled_uarts:
                diags.append(
                    BoardDiagnostic(
                        "error",
                        rel,
                        f"{manifest_name}.{uart_field} 引用了 {handle}，但 {IOC_NAME} 未启用对应串口。",
                    )
                )
        for uart_name, owners in sorted(uart_owners.items()):
            if len(owners) > 1:
                diags.append(
                    BoardDiagnostic(
                        "error",
                        rel,
                        f"{manifest_name} 串口冲突: {', '.join(owners)} 均绑定到 {uart_name}。",
                    )
                )


def _extract_cmake_set_block(text: str, var_name: str) -> str | None:
    match = re.search(rf"\bset\s*\(\s*{re.escape(var_name)}\b(.*?)\)", text, flags=re.S)
    return match.group(1) if match else None


def _check_cmake_and_linker(root: Path, diags: list[BoardDiagnostic]) -> None:
    cube_cmake = root / "cmake/stm32cubemx/CMakeLists.txt"
    if cube_cmake.is_file():
        cleaned = _strip_cmake_comments(cube_cmake.read_text(encoding="utf-8", errors="replace"))
        freertos = "Middlewares/Third_Party/FreeRTOS/Source"
        required = {
            "MX_Include_Dirs": (
                f"{freertos}/CMSIS_RTOS_V2",
                "Drivers/CMSIS/RTOS2/Include",
            ),
            "FreeRTOS_Src": (
                f"{freertos}/CMSIS_RTOS_V2/cmsis_os2.c",
                f"{freertos}/portable/GCC/ARM_CM4F/port.c",
                f"{freertos}/portable/MemMang/heap_5.c",
            ),
        }
        location = _rel_posix(cube_cmake, root)
        for variable, expected in required.items():
            block = _extract_cmake_set_block(cleaned, variable)
            if block is None:
                diags.append(BoardDiagnostic("error", location, f"未找到 {variable} 定义。"))
                continue
            # 只解析 CubeMX 生成的路径，不执行 CMake 脚本。
            configured = set()
            for token in block.split():
                path = token.strip('"').replace("${CMAKE_CURRENT_SOURCE_DIR}", str(cube_cmake.parent))
                path = path.replace("${CMAKE_SOURCE_DIR}", str(root))
                configured.add((cube_cmake.parent / path).resolve())
            for rel in expected:
                target = (root / rel).resolve()
                if target not in configured:
                    diags.append(BoardDiagnostic("error", location, f"{variable} 缺少路径 {rel}。"))
                elif not (target.is_dir() if variable == "MX_Include_Dirs" else target.is_file()):
                    diags.append(BoardDiagnostic("error", location, f"{variable} 引用的路径不存在或类型错误: {rel}。"))
    else:
        diags.append(
            BoardDiagnostic("error", "cmake/stm32cubemx/CMakeLists.txt", "缺少 CubeMX 生成的 CMakeLists.txt。")
        )

    root_cmake = root / "CMakeLists.txt"
    if root_cmake.is_file():
        cleaned = _strip_cmake_comments(root_cmake.read_text(encoding="utf-8", errors="replace"))
        for token, desc in (
            ("heap_regions_patched.c", "框架 heap_5 堆分区文件"),
            ("h7_linker.cmake", "框架自定义链接脚本配置"),
        ):
            if token not in cleaned:
                diags.append(
                    BoardDiagnostic("error", "CMakeLists.txt", f"缺少 {desc} ({token})。")
                )

    ld_groups: dict[str, list[str]] = {}
    for path in root.glob("*.ld"):
        ld_groups.setdefault(path.name.lower(), []).append(path.name)
    for names in ld_groups.values():
        if len(names) > 1:
            diags.append(
                BoardDiagnostic(
                    "error",
                    ".",
                    f"检测到仅大小写不同的链接脚本: {', '.join(sorted(names))}，跨平台检出会冲突。",
                )
            )


def _check_timers(root: Path, props: dict[str, str], diags: list[BoardDiagnostic]) -> None:
    from qyg_bsp import timer_value

    clock = timer_value(props.get("RCC.Tim1OutputFreq_Value", ""))
    source = root / "Core/Src/tim.c"
    text = _strip_c_comments(source.read_text(encoding="utf-8")) if source.is_file() else ""
    for timer in ("TIM4", "TIM5"):
        values = {}
        for field in ("Prescaler", "Period"):
            key = f"{timer}.{field}"
            value = timer_value(props.get(key, "0" if field == "Prescaler" else ""))
            if value is None or value < 0:
                diags.append(BoardDiagnostic("error", IOC_NAME, f"{key} 缺失或无法解析，请检查 CubeMX 定时器配置。"))
                continue
            values[field] = value + 1
            if source.is_file():
                match = re.search(rf"\bh{timer.lower()}\.Init\.{field}\s*=\s*([^;]+);", text)
                if not match or timer_value(match[1]) != value:
                    diags.append(BoardDiagnostic("error", "Core/Src/tim.c", f"{key} 与 IOC 不一致，请重新生成代码。"))
        if len(values) != 2:
            continue
        div, period = values["Prescaler"], values["Period"]
        if timer == "TIM4" and clock != 1000 * div * period:
            diags.append(BoardDiagnostic("error", IOC_NAME, "TIM4 控制调度需要 1 kHz，请核对 APB1 定时器时钟、Prescaler 和 Period。"))
        if timer == "TIM5" and (clock != 1000000 * div or period != 3600000000):
            diags.append(BoardDiagnostic("error", IOC_NAME, "TIM5 时间戳需要 1 MHz 计数且 Period = 3600000000-1。"))


def run_board_check(root: Path, manifest: str | None = None) -> int:
    ioc_path = root / IOC_NAME
    if not ioc_path.is_file():
        print(f"{IOC_NAME}: error: 缺少 CubeMX 工程文件。", file=sys.stderr)
        return 1

    props = parse_ioc(ioc_path)
    diags: list[BoardDiagnostic] = []

    _check_default_task_and_startup(root, props, diags)
    _check_usb_init(root, diags)
    _check_fdcan_message_ram(root, props, diags)
    _check_timers(root, props, diags)
    _check_dma_and_board_bindings(root, props, diags, manifest)
    _check_cmake_and_linker(root, diags)

    import qyg_bsp

    bsp_inv = qyg_bsp.parse_bsp_inventory(root)
    for sev, loc, msg in qyg_bsp.validate_bsp_dma_and_nvic(bsp_inv):
        diags.append(BoardDiagnostic(sev, loc, msg))

    errors = [d for d in diags if d.severity == "error"]
    warnings = [d for d in diags if d.severity == "warning"]

    for d in errors:
        print(f"{d.location}: error: {d.message}", file=sys.stderr)
    for d in warnings:
        print(f"{d.location}: warning: {d.message}", file=sys.stderr)

    if errors:
        return 1

    if warnings:
        print(f"board check: 无错误，{len(warnings)} 条提示。")
    else:
        print("board check: CubeMX 生成集成、FDCAN Message RAM、DMA 与清单硬件绑定全部通过。")
    return 0
