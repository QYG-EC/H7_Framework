#!/usr/bin/env python3
"""Environment diagnostics, CubeMX IOC resource sync, and board consistency checks for qyg."""
from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from tempfile import NamedTemporaryFile

import yaml


IOC_NAME = "H7_BSP.ioc"
BOARD_MANIFEST_REL = Path("Config/board_resources.yaml")
FDCAN_RAM_LIMIT_WORDS = 2560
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
BOARD_CONFIG_HEADER = Path("User_Config/Board/board_config.h")
BOARD_CONFIG_FILES = {
    "SingleBoard": Path("User_Config/Board/single_board_config.cpp"),
    "GimbalBoard": Path("User_Config/Board/gimbal_board_config.cpp"),
    "ChassisBoard": Path("User_Config/Board/chassis_board_config.cpp"),
}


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


def _write_changed(path: Path, content: str) -> bool:
    if path.exists() and path.read_text(encoding="utf-8") == content:
        return False
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, delete=False, newline="\n") as tmp:
        tmp.write(content)
        tmp_path = Path(tmp.name)
    os.replace(tmp_path, path)
    return True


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


def _extract_mdma_requests(props: dict[str, str]) -> list[dict[str, str]]:
    seen: dict[tuple[str, str], dict[str, str]] = {}
    for key, value in props.items():
        match = re.fullmatch(r"Mdma\.(MDMA_Channel\d+)\.([^.]+)\.(\d+)\.(\w+)", key)
        if not match:
            continue
        channel, req_name, idx, field = match.groups()
        slot = seen.setdefault(
            (channel, f"{req_name}.{idx}"),
            {"channel": channel, "request": req_name, "mode": "", "priority": ""},
        )
        if field == "CircularMode":
            slot["mode"] = value
        elif field == "Priority":
            slot["priority"] = value
    result = list(seen.values())
    result.sort(key=lambda item: (_natural_key(item["channel"]), _natural_key(item["request"])))
    return result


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


def _parse_board_hardware_fields(root: Path) -> tuple[list[tuple[str, str]], str | None]:
    header_path = root / BOARD_CONFIG_HEADER
    if not header_path.is_file():
        return [], f"缺少 {BOARD_CONFIG_HEADER.as_posix()}"
    text = _strip_c_comments(header_path.read_text(encoding="utf-8", errors="replace"))
    match = re.search(r"struct\s+BoardHardware\s*\{(.*?)\}\s*;", text, flags=re.S)
    if not match:
        return [], f"{BOARD_CONFIG_HEADER.as_posix()} 中未找到 struct BoardHardware 定义"
    fields: list[tuple[str, str]] = []
    for raw_stmt in match.group(1).split(";"):
        stmt = raw_stmt.strip()
        if not stmt:
            continue
        field_match = re.search(r"^(.*?)\b([A-Za-z_]\w*)\s*(?:=.*)?$", stmt, flags=re.S)
        if not field_match:
            return [], f"{BOARD_CONFIG_HEADER.as_posix()} 无法解析成员声明: {stmt!r}"
        type_str = " ".join(field_match.group(1).split())
        name = field_match.group(2)
        fields.append((name, type_str))
    if not fields:
        return [], f"{BOARD_CONFIG_HEADER.as_posix()} 中 struct BoardHardware 成员为空"
    return fields, None


def _extract_brace_block(text: str, open_idx: int) -> tuple[str, int] | None:
    if open_idx < 0 or open_idx >= len(text) or text[open_idx] != "{":
        return None
    depth = 0
    for idx in range(open_idx, len(text)):
        ch = text[idx]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return text[open_idx + 1 : idx], idx
    return None


def _split_top_level_commas(text: str) -> list[str]:
    items: list[str] = []
    depth = 0
    start = 0
    for idx, ch in enumerate(text):
        if ch in "({[":
            depth += 1
        elif ch in ")}]":
            depth -= 1
        elif ch == "," and depth == 0:
            part = text[start:idx].strip()
            if part:
                items.append(part)
            start = idx + 1
    tail = text[start:].strip()
    if tail:
        items.append(tail)
    return items


def _parse_board_value_token(token: str, type_str: str) -> tuple[object, str | None]:
    tok = token.strip()
    if tok == "true":
        return True, None
    if tok == "false":
        return False, None
    if tok in ("nullptr", "NULL", "0") and "*" in type_str:
        return None, None
    if tok == "0" and type_str == "bool":
        return False, None
    if tok == "1" and type_str == "bool":
        return True, None
    m_can = re.fullmatch(r"&\s*hfdcan(\d+)", tok)
    if m_can:
        return f"FDCAN{m_can.group(1)}", None
    m_uart = re.fullmatch(r"&\s*huart(\d+)", tok)
    if m_uart:
        return f"huart{m_uart.group(1)}", None
    return None, f"无法识别的 BoardHardware 字段值: {tok!r}"


def _default_for_board_type(type_str: str) -> object:
    if type_str == "bool":
        return False
    return None


def _extract_board_initializer(cpp_text: str) -> str | None:
    fn_match = re.search(r"BoardConfig_Get\s*\([^)]*\)\s*\{", cpp_text, flags=re.S)
    if not fn_match:
        return None
    fn_block = _extract_brace_block(cpp_text, fn_match.end() - 1)
    if not fn_block:
        return None
    body = fn_block[0]

    # Match: BoardHardware var{...}; | BoardHardware var = {...}; | BoardHardware var = BoardHardware{...};
    patterns = (
        r"\bBoardHardware\s+[A-Za-z_]\w*\s*(?:=\s*(?:BoardHardware\s*)?)?\{",
        r"\bBoardHardware\s*\{",
        r"\breturn\s*\{",
    )
    for pat in patterns:
        match = re.search(pat, body, flags=re.S)
        if match:
            block = _extract_brace_block(body, match.end() - 1)
            if block:
                return block[0]
    return None


def parse_board_configs(root: Path) -> tuple[dict[str, dict[str, object]], list[BoardDiagnostic]]:
    fields, header_err = _parse_board_hardware_fields(root)
    diags: list[BoardDiagnostic] = []
    if header_err:
        diags.append(BoardDiagnostic("error", BOARD_CONFIG_HEADER.as_posix(), header_err))
        return {}, diags

    field_names = [name for name, _ in fields]
    field_types = dict(fields)
    boards: dict[str, dict[str, object]] = {}

    for board_name, rel_path in BOARD_CONFIG_FILES.items():
        path = root / rel_path
        rel_str = rel_path.as_posix()
        if not path.is_file():
            diags.append(BoardDiagnostic("error", rel_str, f"缺少 {board_name} 板级配置文件。"))
            continue

        text = _strip_c_comments(path.read_text(encoding="utf-8", errors="replace"))
        init_body = _extract_board_initializer(text)
        if init_body is None:
            diags.append(
                BoardDiagnostic(
                    "error",
                    rel_str,
                    f"无法解析 {board_name} 的 BoardHardware 初始化列表，请检查 BoardConfig_Get() 写法。",
                )
            )
            continue

        raw_items = _split_top_level_commas(init_body)
        if not raw_items:
            diags.append(
                BoardDiagnostic("error", rel_str, f"{board_name} 的 BoardHardware 初始化列表为空。")
            )
            continue

        is_designated = any(re.match(r"^\.\s*[A-Za-z_]\w*\s*=", item) for item in raw_items)
        parsed: dict[str, object] = {name: _default_for_board_type(t) for name, t in fields}
        board_ok = True

        if is_designated:
            seen_fields: set[str] = set()
            for item in raw_items:
                m_des = re.match(r"^\.\s*([A-Za-z_]\w*)\s*=\s*(.+)$", item, flags=re.S)
                if not m_des:
                    diags.append(
                        BoardDiagnostic(
                            "error",
                            rel_str,
                            f"{board_name} 混用了指定初始化与位置初始化或语法无效: {item!r}",
                        )
                    )
                    board_ok = False
                    continue
                fname, fval = m_des.group(1), m_des.group(2).strip()
                if fname not in field_types:
                    diags.append(
                        BoardDiagnostic("error", rel_str, f"{board_name} 包含未知 BoardHardware 字段: .{fname}")
                    )
                    board_ok = False
                    continue
                if fname in seen_fields:
                    diags.append(
                        BoardDiagnostic("error", rel_str, f"{board_name} 重复初始化字段: .{fname}")
                    )
                    board_ok = False
                    continue
                seen_fields.add(fname)
                val, err = _parse_board_value_token(fval, field_types[fname])
                if err:
                    diags.append(BoardDiagnostic("error", rel_str, f"{board_name}.{fname}: {err}"))
                    board_ok = False
                    continue
                parsed[fname] = val
        else:
            if len(raw_items) > len(field_names):
                diags.append(
                    BoardDiagnostic(
                        "error",
                        rel_str,
                        f"{board_name} 初始化项数量 ({len(raw_items)}) 超过 BoardHardware 字段数 ({len(field_names)})。",
                    )
                )
                board_ok = False
            else:
                for fname, token in zip(field_names, raw_items):
                    val, err = _parse_board_value_token(token, field_types[fname])
                    if err:
                        diags.append(BoardDiagnostic("error", rel_str, f"{board_name}.{fname}: {err}"))
                        board_ok = False
                        continue
                    parsed[fname] = val

        if board_ok:
            boards[board_name] = parsed

    return boards, diags


def _huart_to_ip_name(handle: str, enabled_uarts: set[str]) -> str | None:
    match = re.fullmatch(r"huart(\d+)", handle)
    if not match:
        return None
    num = match.group(1)
    for prefix in ("USART", "UART"):
        candidate = f"{prefix}{num}"
        if candidate in enabled_uarts:
            return candidate
    return f"USART{num}/UART{num}"


def _extract_freertos_tasks(props: dict[str, str]) -> list[str]:
    tasks: list[str] = []
    for key in sorted(props, key=_natural_key):
        if re.fullmatch(r"FREERTOS\.Tasks\d+", key) and props[key]:
            tasks.append(f"{key}={props[key]}")
    return tasks


def build_board_manifest(root: Path) -> dict[str, object]:
    ioc_path = root / IOC_NAME
    if not ioc_path.is_file():
        raise FileNotFoundError(f"未找到 {IOC_NAME}")
    props = parse_ioc(ioc_path)
    ips = _extract_ips(props)
    dma_requests = _extract_dma_requests(props)
    mdma_requests = _extract_mdma_requests(props)
    fdcan_ioc = parse_fdcan_ioc(props)

    dma_by_req = {item["request"]: item for item in dma_requests}

    uarts = []
    for ip in ips:
        if re.fullmatch(r"U(?:S)?ART\d+", ip):
            rx = dma_by_req.get(f"{ip}_RX")
            tx = dma_by_req.get(f"{ip}_TX")
            baud = props.get(f"{ip}.BaudRate")
            entry: dict[str, object] = {"instance": ip}
            if baud and baud.isdigit():
                entry["baud_rate"] = int(baud)
            entry["rx_dma"] = (
                {"stream": rx["instance"], "mode": rx["mode"], "priority": rx["priority"]}
                if rx
                else None
            )
            entry["tx_dma"] = (
                {"stream": tx["instance"], "mode": tx["mode"], "priority": tx["priority"]}
                if tx
                else None
            )
            uarts.append(entry)

    fdcans = []
    for ip in sorted(fdcan_ioc, key=_natural_key):
        params = fdcan_ioc[ip]
        fdcans.append(
            {
                "instance": ip,
                "frame_format": str(params.get("FrameFormat", "FDCAN_FRAME_CLASSIC")),
                "message_ram_offset": int(params.get("MessageRAMOffset", 0)),
                "estimated_ram_words": _fdcan_ram_words_from_params(params),
            }
        )

    spis = []
    for ip in ips:
        if re.fullmatch(r"SPI\d+", ip):
            rx = dma_by_req.get(f"{ip}_RX")
            tx = dma_by_req.get(f"{ip}_TX")
            spis.append(
                {
                    "instance": ip,
                    "rx_dma": rx["instance"] if rx else None,
                    "tx_dma": tx["instance"] if tx else None,
                }
            )

    adcs = [
        {"instance": ip, "dma": dma_by_req[ip]["instance"] if ip in dma_by_req else None}
        for ip in ips
        if re.fullmatch(r"ADC\d+", ip)
    ]
    octospis = [ip for ip in ips if re.fullmatch(r"OCTOSPI\d+", ip)]
    timers = [ip for ip in ips if re.fullmatch(r"TIM\d+", ip)]
    usb_otg = [ip for ip in ips if ip.startswith("USB_OTG_")]

    enabled_uart_set = {item["instance"] for item in uarts}
    boards, board_errors = parse_board_configs(root)
    if board_errors:
        joined = "; ".join(f"{d.location}: {d.message}" for d in board_errors)
        raise ValueError(f"解析板级配置失败: {joined}")

    for board_data in boards.values():
        for key in ("referee_uart", "vtm_uart"):
            val = board_data.get(key)
            if isinstance(val, str) and val.startswith("huart"):
                resolved = _huart_to_ip_name(val, enabled_uart_set)
                if resolved:
                    board_data[key] = resolved

    manifest: dict[str, object] = {
        "mcu": {
            "name": props.get("Mcu.Name", ""),
            "package": props.get("Mcu.Package", ""),
            "cubemx_version": props.get("MxCube.Version", ""),
            "firmware_package": props.get("ProjectManager.FirmwarePackage", ""),
            "icache": props.get("CORTEX_M7.CPU_ICache", ""),
            "dcache": props.get("CORTEX_M7.CPU_DCache", ""),
            "mpu_dma_region": {
                "base_address": props.get("CORTEX_M7.BaseAddress_Spec", ""),
                "size": props.get("CORTEX_M7.Size_Spec", ""),
                "shareable": props.get("CORTEX_M7.IsShareable_Spec", ""),
            },
        },
        "peripherals": {
            "uart": uarts,
            "fdcan": fdcans,
            "spi": spis,
            "octospi": octospis,
            "adc": adcs,
            "tim": timers,
            "usb": {
                "device": "USB_DEVICE" in ips,
                "otg": usb_otg,
            },
        },
        "dma": {
            "requests": dma_requests,
            "mdma": mdma_requests,
        },
        "freertos": {
            "enabled": "FREERTOS" in ips,
            "ioc_tasks": _extract_freertos_tasks(props),
        },
        "boards": boards,
    }
    return manifest


def render_board_manifest(manifest: dict[str, object]) -> str:
    header = (
        "# Generated by 'qyg board sync' from H7_BSP.ioc and User_Config/Board/*_board_config.cpp.\n"
        "# Do not edit manually; re-run 'qyg board sync' after CubeMX or BoardConfig changes.\n\n"
    )
    body = yaml.safe_dump(manifest, allow_unicode=True, sort_keys=False, default_flow_style=False)
    return header + body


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


def run_board_sync(root: Path) -> int:
    if not Path.cwd().resolve().is_relative_to(root):
        raise ValueError(f"请在项目目录内运行 board sync: {root}")
    manifest = build_board_manifest(root)
    rendered = render_board_manifest(manifest)
    target = root / BOARD_MANIFEST_REL
    changed = _write_changed(target, rendered)
    periph = manifest["peripherals"]
    assert isinstance(periph, dict)
    dma = manifest["dma"]
    assert isinstance(dma, dict)
    state = "已更新" if changed else "已是最新"
    print(
        f"{_rel_posix(target, root)} {state} "
        f"(UART={len(periph['uart'])}, FDCAN={len(periph['fdcan'])}, "
        f"SPI={len(periph['spi'])}, DMA={len(dma['requests'])}, MDMA={len(dma['mdma'])})。"
    )
    return 0


def _find_call_lines(path: Path, symbol: str) -> list[int]:
    if not path.is_file():
        return []
    stripped = _strip_c_comments(path.read_text(encoding="utf-8", errors="replace"))
    lines: list[int] = []
    call_pat = re.compile(rf"(?<!\w){re.escape(symbol)}\s*\(")
    decl_pat = re.compile(rf"^\s*(?:static\s+|extern\s+(?:\"C\"\s+)?|__weak\s+)?void\s+{re.escape(symbol)}\s*\(")
    for lineno, line in enumerate(stripped.splitlines(), 1):
        if decl_pat.search(line):
            continue
        if call_pat.search(line):
            lines.append(lineno)
    return lines


def _check_board_manifest_freshness(root: Path, diags: list[BoardDiagnostic]) -> None:
    target = root / BOARD_MANIFEST_REL
    if not target.is_file():
        diags.append(
            BoardDiagnostic(
                "warning",
                _rel_posix(target, root),
                "尚未生成板级资源清单，可运行 `qyg board sync` 生成。",
            )
        )
        return
    try:
        expected = render_board_manifest(build_board_manifest(root))
    except ValueError:
        return
    actual = target.read_text(encoding="utf-8")
    if actual != expected:
        diags.append(
            BoardDiagnostic(
                "warning",
                _rel_posix(target, root),
                "板级资源清单已过期，请运行 `qyg board sync` 同步。",
            )
        )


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
            calls = _find_call_lines(path, "MX_USB_DEVICE_Init")
            for lineno in calls:
                diags.append(
                    BoardDiagnostic(
                        "error",
                        f"{_rel_posix(path, root)}:{lineno}",
                        "Core/Src 中不应直接调用 MX_USB_DEVICE_Init()，框架 USB 初始化应仅由 Transport_Task 执行。",
                    )
                )

    task_dir = root / "User_File/Task"
    task_calls: list[tuple[str, int]] = []
    if task_dir.is_dir():
        for path in sorted(task_dir.glob("*.c*")):
            for lineno in _find_call_lines(path, "MX_USB_DEVICE_Init"):
                task_calls.append((_rel_posix(path, root), lineno))
    if len(task_calls) != 1 or not task_calls[0][0].endswith("TransportTask.cpp"):
        detail = ", ".join(f"{p}:{ln}" for p, ln in task_calls) or "0 次"
        diags.append(
            BoardDiagnostic(
                "error",
                "User_File/Task/TransportTask.cpp",
                f"期望仅在 TransportTask.cpp 中调用 MX_USB_DEVICE_Init() 1 次，实际检测到: {detail}。",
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
                    f"{name} Message RAM 区间 [{offset}, {end}) 超出 STM32H7 上限 {FDCAN_RAM_LIMIT_WORDS} words。",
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
        for field in (*FDCAN_RAM_INT_FIELDS, *FDCAN_RAM_SIZE_FIELDS):
            if ioc_p.get(field) != c_p.get(field):
                diags.append(
                    BoardDiagnostic(
                        "error",
                        "Core/Src/fdcan.c",
                        f"{name}.{field} 在 {IOC_NAME} ({ioc_p.get(field)}) 与 Core/Src/fdcan.c ({c_p.get(field)}) 中不一致，请重新生成代码。",
                    )
                )


def _check_dma_and_board_bindings(root: Path, props: dict[str, str], diags: list[BoardDiagnostic]) -> None:
    ips = set(_extract_ips(props))
    enabled_uarts = {ip for ip in ips if re.fullmatch(r"U(?:S)?ART\d+", ip)}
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

    dma_req_names = {item["request"] for item in dma_requests}
    boards, board_parse_diags = parse_board_configs(root)
    diags.extend(board_parse_diags)

    for board_name, cfg in boards.items():
        rel = _rel_posix(root / BOARD_CONFIG_FILES[board_name], root)
        for bus_field in (
            "gimbal_yaw_bus",
            "gimbal_pitch_bus",
            "chassis_wheel_bus",
            "chassis_steer_bus",
            "shoot_bus",
        ):
            bus = cfg.get(bus_field)
            if isinstance(bus, str) and bus not in ips:
                diags.append(
                    BoardDiagnostic(
                        "error",
                        rel,
                        f"{board_name}.{bus_field} 引用了 {bus}，但 {IOC_NAME} 未启用该外设。",
                    )
                )

        referee = cfg.get("referee_uart")
        vtm = cfg.get("vtm_uart")
        if referee is not None and referee == vtm:
            diags.append(
                BoardDiagnostic(
                    "error",
                    rel,
                    f"{board_name} 的 referee_uart 与 vtm_uart 冲突，均绑定到 {referee}。",
                )
            )

        for uart_field, handle in (("referee_uart", referee), ("vtm_uart", vtm)):
            if not isinstance(handle, str):
                continue
            resolved = _huart_to_ip_name(handle, enabled_uarts)
            if not resolved or resolved not in enabled_uarts:
                diags.append(
                    BoardDiagnostic(
                        "error",
                        rel,
                        f"{board_name}.{uart_field} 引用了 {handle}，但 {IOC_NAME} 未启用对应串口。",
                    )
                )
            elif f"{resolved}_RX" not in dma_req_names:
                diags.append(
                    BoardDiagnostic(
                        "warning",
                        rel,
                        f"{board_name}.{uart_field} 绑定的 {resolved} 在 {IOC_NAME} 中未配置 RX DMA。",
                    )
                )


def _extract_cmake_set_block(text: str, var_name: str) -> str | None:
    match = re.search(rf"\bset\s*\(\s*{re.escape(var_name)}\b(.*?)\)", text, flags=re.S)
    return match.group(1) if match else None


def _check_cmake_and_linker(root: Path, diags: list[BoardDiagnostic]) -> None:
    cube_cmake = root / "cmake/stm32cubemx/CMakeLists.txt"
    if cube_cmake.is_file():
        cleaned = _strip_cmake_comments(cube_cmake.read_text(encoding="utf-8", errors="replace"))
        inc_block = _extract_cmake_set_block(cleaned, "MX_Include_Dirs")
        if inc_block is None:
            diags.append(
                BoardDiagnostic("error", "cmake/stm32cubemx/CMakeLists.txt", "未找到 MX_Include_Dirs 定义。")
            )
        else:
            for token, desc in (
                ("Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2", "FreeRTOS CMSIS_RTOS_V2 头文件路径"),
                ("Drivers/CMSIS/RTOS2/Include", "CMSIS RTOS2 头文件路径"),
            ):
                if token not in inc_block:
                    diags.append(
                        BoardDiagnostic(
                            "error",
                            "cmake/stm32cubemx/CMakeLists.txt",
                            f"MX_Include_Dirs 缺少 {desc} ({token})。",
                        )
                    )

        rtos_block = _extract_cmake_set_block(cleaned, "FreeRTOS_Src")
        if rtos_block is None:
            diags.append(
                BoardDiagnostic("error", "cmake/stm32cubemx/CMakeLists.txt", "未找到 FreeRTOS_Src 定义。")
            )
        else:
            for token, desc in (
                ("CMSIS_RTOS_V2/cmsis_os2.c", "CMSIS-RTOS V2 适配源码"),
                ("port.c", "FreeRTOS 官方 port.c"),
                ("heap_5.c", "FreeRTOS heap_5.c"),
            ):
                if token not in rtos_block:
                    diags.append(
                        BoardDiagnostic(
                            "error",
                            "cmake/stm32cubemx/CMakeLists.txt",
                            f"FreeRTOS_Src 缺少 {desc} ({token})。",
                        )
                    )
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


def run_board_check(root: Path) -> int:
    ioc_path = root / IOC_NAME
    if not ioc_path.is_file():
        print(f"{IOC_NAME}: error: 缺少 CubeMX 工程文件。", file=sys.stderr)
        return 1

    props = parse_ioc(ioc_path)
    diags: list[BoardDiagnostic] = []

    _check_default_task_and_startup(root, props, diags)
    _check_usb_init(root, diags)
    _check_fdcan_message_ram(root, props, diags)
    _check_dma_and_board_bindings(root, props, diags)
    _check_cmake_and_linker(root, diags)
    _check_board_manifest_freshness(root, diags)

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
        print("board check: CubeMX 生成集成、FDCAN Message RAM、DMA、板级绑定与资源清单全部通过。")
    return 0
