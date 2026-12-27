#!/usr/bin/env python3
"""Module manifest loading, dependency resolution, validation, and code generation for qyg."""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import re
from tempfile import NamedTemporaryFile

import yaml

MODULES_DIR_REL = Path("Config/modules")
DEFAULT_PARAMS_REL = "Config/robot_params.yaml"
MANIFEST_SCHEMA_REL = Path("Config/modules/module_manifest.schema.json")
MANIFEST_SCHEMA_HEADER = "# yaml-language-server: $schema=./module_manifest.schema.json"
ACTIVE_FILE_REL = Path("Config/.qyg_active")
DEFAULT_MANIFEST = "default"
IOC_NAME = "H7_BSP.ioc"

VALID_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]*$")
VALID_CAN_BUSES = ("FDCAN1", "FDCAN2", "FDCAN3")
VALID_REFEREE_PROTOCOLS = (2026, 2027)
VALID_REMOTE_PROTOCOLS = ("sbus", "wfly")

HARDWARE_CAN_FIELDS = (
    "gimbal_yaw_bus",
    "gimbal_pitch_bus",
    "chassis_wheel_bus",
    "chassis_steer_bus",
    "shoot_bus",
)
HARDWARE_UART_FIELDS = (
    "referee_uart",
    "vtm_uart",
    "remote_uart",
)
HARDWARE_BOOL_FIELDS = (
    "imu",
    "flash",
    "adc",
    "power",
    "indicators",
    "usb_debug",
)
REQUIRED_HARDWARE_FIELDS = (
    *HARDWARE_CAN_FIELDS,
    *HARDWARE_UART_FIELDS,
    "remote_protocol",
    "can_extended",
    *HARDWARE_BOOL_FIELDS,
)
ALL_HARDWARE_FIELDS = (*REQUIRED_HARDWARE_FIELDS, "referee_protocol")
REQUIRED_TOP_LEVEL_KEYS = ("modules", "motor_drivers", "transport", "hardware")
TOP_LEVEL_KEYS = ("params", *REQUIRED_TOP_LEVEL_KEYS)
TRANSPORT_KEYS = ("bus", "send", "receive")


@dataclass(frozen=True)
class ModuleDiagnostic:
    severity: str  # "error" | "warning" | "note"
    location: str
    message: str


@dataclass(frozen=True)
class FeatureSpec:
    name: str
    description: str
    required_drivers: tuple[str, ...] = ()
    required_features: tuple[str, ...] = ()
    auto_deps: tuple[str, ...] = ()
    required_can_fields: tuple[str, ...] = ()
    required_uart_fields: tuple[str, ...] = ()
    requires_imu: bool = False
    sources: tuple[str, ...] = ()
    local_publishes: tuple[str, ...] = ()


@dataclass(frozen=True)
class DriverSpec:
    name: str
    macro: str
    source: str
    header: str
    service_class: str
    description: str


@dataclass(frozen=True)
class TransportMessageSpec:
    name: str
    cpp_type: str
    can_id: int
    topic: str
    tx_mode: str  # "direct" | "topic"
    local_topic_key: str
    send_requires_module: str | None = None
    send_auto_dep: str | None = None


FEATURE_MODULES: dict[str, FeatureSpec] = {
    "Gimbal": FeatureSpec(
        name="Gimbal",
        description="双轴云台控制应用（当前需要手动引入 DMMotor）",
        required_drivers=("DMMotor",),
        auto_deps=("RobotCmd", "IMU"),
        required_can_fields=("gimbal_yaw_bus", "gimbal_pitch_bus"),
        requires_imu=True,
        sources=("User_File/Application/Gimbal/Gimbal.cpp",),
        local_publishes=("GimbalFeedback",),
    ),
    "Chassis": FeatureSpec(
        name="Chassis",
        description="四舵轮底盘控制应用（当前需要手动引入 DJIMotor）",
        required_drivers=("DJIMotor",),
        auto_deps=("PowerControl",),
        required_can_fields=("chassis_wheel_bus", "chassis_steer_bus"),
        sources=("User_File/Application/Chassis/Chassis.cpp",),
        local_publishes=("ChassisFeedback",),
    ),
    "Shoot": FeatureSpec(
        name="Shoot",
        description="摩擦轮与拨弹盘发射应用（当前需要手动引入 DJIMotor）",
        required_drivers=("DJIMotor",),
        auto_deps=("RobotCmd",),
        required_can_fields=("shoot_bus",),
        sources=("User_File/Application/Shoot/Shoot.cpp",),
        local_publishes=("ShootFeedback",),
    ),
    "ClientUI": FeatureSpec(
        name="ClientUI",
        description="裁判系统客户端 HUD 绘制示例",
        auto_deps=("Referee",),
        required_uart_fields=("referee_uart",),
        sources=(
            "User_File/Application/ClientUI/ClientUI.cpp",
            "User_File/Application/ClientUI/ClientUI_Capture.cpp",
        ),
    ),
    "KeyboardInput": FeatureSpec(
        name="KeyboardInput",
        description="图传链路键鼠输入适配（依赖云台与 VTM）",
        required_features=("Gimbal",),
        auto_deps=("RobotCmd", "VTM"),
        required_uart_fields=("vtm_uart",),
        sources=("User_File/Application/Input/Keyboard/keyboard_input.cpp",),
    ),
    "BoardTransport": FeatureSpec(
        name="BoardTransport",
        description="可选板间 Classic CAN 通信模块",
        auto_deps=("TransportProtocol",),
    ),
    "RobotCmd": FeatureSpec(
        name="RobotCmd",
        description="本地命令仲裁与唯一发布中心",
        auto_deps=("InputCore", "RemoteInput", "VisionInput"),
        required_uart_fields=("remote_uart",),
        sources=("User_File/Application/RobotCmd/RobotCmd.cpp",),
    ),
}

MOTOR_DRIVERS: dict[str, DriverSpec] = {
    "DMMotor": DriverSpec(
        name="DMMotor",
        macro="H7_HAS_DM_MOTOR",
        source="User_File/Device/Peripheral/Motor/DMmotor/dmmotor.cpp",
        header="dmmotor.h",
        service_class="Class_DMMotor",
        description="达妙电机驱动",
    ),
    "DJIMotor": DriverSpec(
        name="DJIMotor",
        macro="H7_HAS_DJI_MOTOR",
        source="User_File/Device/Peripheral/Motor/DJImotor/dji_motor.cpp",
        header="dji_motor.h",
        service_class="Class_DJIMotor",
        description="大疆电机驱动",
    ),
    "LKMotor": DriverSpec(
        name="LKMotor",
        macro="H7_HAS_LK_MOTOR",
        source="User_File/Device/Peripheral/Motor/LKmotor/lk_motor.cpp",
        header="lk_motor.h",
        service_class="Class_LKMotor",
        description="瓴控电机驱动",
    ),
    "VESCMotor": DriverSpec(
        name="VESCMotor",
        macro="H7_HAS_VESC_MOTOR",
        source="User_File/Device/Peripheral/Motor/VESCmotor/vesc_motor.cpp",
        header="vesc_motor.h",
        service_class="Class_VESCMotor",
        description="VESC 电调驱动",
    ),
    "RobStrideMotor": DriverSpec(
        name="RobStrideMotor",
        macro="H7_HAS_ROBSTRIDE_MOTOR",
        source="User_File/Device/Peripheral/Motor/RobStride/robstride_motor.cpp",
        header="robstride_motor.h",
        service_class="Class_RobStride_Motor",
        description="RobStride 电机驱动",
    ),
}

# Centralized registry of cross-board CAN messages (keep in sync with transport_registry.h).
TRANSPORT_MESSAGES: dict[str, TransportMessageSpec] = {
    "ChassisCmd": TransportMessageSpec(
        name="ChassisCmd",
        cpp_type="ChassisCmd",
        can_id=0x141,
        topic="Chassis_Command_Topic",
        tx_mode="direct",
        local_topic_key="ChassisCmd",
        send_requires_module=None,
        send_auto_dep="RobotCmd",
    ),
    "ChassisFeedback": TransportMessageSpec(
        name="ChassisFeedback",
        cpp_type="ChassisFeedback",
        can_id=0x222,
        topic="Chassis_Feedback_Topic",
        tx_mode="topic",
        local_topic_key="ChassisFeedback",
        send_requires_module="Chassis",
        send_auto_dep=None,
    ),
}

AUTO_DEPENDENCIES: dict[str, tuple[str, ...]] = {
    "CoreBase": (),
    "IMU": ("User_File/Task/BMI088_Task.cpp",),
    "InputCore": (
        "User_File/Application/Input/Core/input_state.cpp",
        "User_File/Application/Input/Core/source_arbitration.cpp",
    ),
    "RemoteInput": (
        "User_File/Application/Input/Remote/remote_input.cpp",
        "User_File/Device/Peripheral/Remote/remote_control.c",
        "User_File/Device/Peripheral/Remote/sbus.cpp",
        "User_File/Device/Peripheral/Remote/wfly.cpp",
    ),
    "VisionInput": ("User_File/Application/Input/Vision/vision_input.cpp",),
    "PowerControl": ("User_File/Application/PowerControl/power_control.cpp",),
    "Referee": (
        "User_File/Device/Peripheral/Referee/referee_daemon.cpp",
        "User_File/Device/Peripheral/Referee/crc_ref.c",
        "User_File/Device/Peripheral/Referee/referee_26.c",
        "User_File/Device/Peripheral/Referee/referee_UI_26.c",
        "User_File/Device/Peripheral/Referee/referee_ui_sender.c",
    ),
    "VTM": (
        "User_File/Device/Peripheral/Referee/referee_daemon.cpp",
        "User_File/Device/Peripheral/Referee/crc_ref.c",
        "User_File/Device/Peripheral/Referee/vtm_26.c",
    ),
    "TransportProtocol": ("User_File/System/Transport/transport_protocol.cpp",),
    "UsbTelemetry": ("User_File/Task/TransportTask.cpp",),
    "Tim1msTask": ("User_File/Task/TIM_1ms_Task.cpp",),
}

# Mapping from config-param YAML section name (qyg.py) to manifest feature name.
PARAM_SECTION_TO_FEATURE: dict[str, str] = {
    "keyboard": "KeyboardInput",
    "gimbal": "Gimbal",
    "shoot": "Shoot",
    "chassis": "Chassis",
    "client_ui": "ClientUI",
}

PARAM_SECTION_TO_MACRO: dict[str, str] = {
    "keyboard": "H7_INPUT_KEYBOARD",
    "gimbal": "GIMBAL",
    "shoot": "SHOOT",
    "chassis": "CHASSIS",
    "client_ui": "H7_CLIENT_UI",
}


@dataclass
class ResolvedManifest:
    name: str
    path: Path
    params_rel: str = DEFAULT_PARAMS_REL
    params_path: Path = field(default_factory=lambda: Path(DEFAULT_PARAMS_REL))
    manual_features: list[str] = field(default_factory=list)
    manual_drivers: list[str] = field(default_factory=list)
    auto_features: list[str] = field(default_factory=list)
    auto_deps: list[str] = field(default_factory=list)
    transport_bus: str | None = None
    transport_send: list[str] = field(default_factory=list)
    transport_receive: list[str] = field(default_factory=list)
    hardware: dict[str, object] = field(default_factory=dict)
    sources: list[str] = field(default_factory=list)
    defines: dict[str, int] = field(default_factory=dict)
    diagnostics: list[ModuleDiagnostic] = field(default_factory=list)

    @property
    def active_features(self) -> set[str]:
        return set(self.manual_features) | set(self.auto_features)

    @property
    def active_drivers(self) -> set[str]:
        return set(self.manual_drivers)

    @property
    def has_errors(self) -> bool:
        return any(d.severity == "error" for d in self.diagnostics)

    def raise_for_errors(self) -> None:
        if self.has_errors:
            raise ValueError("\n".join(
                f"{d.location}: error: {d.message}" for d in self.diagnostics if d.severity == "error"
            ))

    @property
    def transport_enabled(self) -> bool:
        return "BoardTransport" in self.active_features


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


def validate_manifest_name(name: str) -> None:
    if not VALID_NAME_RE.fullmatch(name):
        raise ValueError(f"无效的清单名称 {name!r}（仅允许字母、数字、下划线和连字符，且不能以符号开头）")


def manifest_path(root: Path, name: str) -> Path:
    validate_manifest_name(name)
    return root / MODULES_DIR_REL / f"{name}.yaml"


def list_manifest_names(root: Path) -> list[str]:
    modules_dir = root / MODULES_DIR_REL
    if not modules_dir.is_dir():
        return []
    return sorted(p.stem for p in modules_dir.glob("*.yaml") if p.is_file())


def get_active_manifest_name(root: Path) -> str:
    active_file = root / ACTIVE_FILE_REL
    if active_file.is_file():
        name = active_file.read_text(encoding="utf-8").strip()
        if name:
            return name
    return DEFAULT_MANIFEST


def set_active_manifest_name(root: Path, name: str) -> Path:
    target = manifest_path(root, name)
    if not target.is_file():
        available = ", ".join(list_manifest_names(root)) or "无"
        raise ValueError(f"模块清单不存在: {_rel_posix(target, root)}（可用清单: {available}）")
    active_file = root / ACTIVE_FILE_REL
    _write_changed(active_file, f"{name}\n")
    return target


def default_hardware() -> dict[str, object]:
    return {
        "gimbal_yaw_bus": None,
        "gimbal_pitch_bus": None,
        "chassis_wheel_bus": None,
        "chassis_steer_bus": None,
        "shoot_bus": None,
        "referee_protocol": 2026,
        "referee_uart": None,
        "vtm_uart": None,
        "remote_uart": None,
        "remote_protocol": "sbus",
        "can_extended": {"FDCAN1": False, "FDCAN2": False, "FDCAN3": False},
        "imu": False,
        "flash": False,
        "adc": True,
        "power": True,
        "indicators": False,
        "usb_debug": False,
    }


def _extract_ioc_enabled_ips(root: Path) -> tuple[set[str] | None, set[str] | None]:
    ioc_path = root / IOC_NAME
    if not ioc_path.is_file():
        return None, None
    fdcans: set[str] = set()
    uarts: set[str] = set()
    for raw_line in ioc_path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        if re.fullmatch(r"Mcu\.IP\d+", key.strip()):
            ip = value.strip()
            if re.fullmatch(r"FDCAN\d+", ip):
                fdcans.add(ip)
            elif re.fullmatch(r"U(?:S)?ART\d+", ip):
                uarts.add(ip)
    return fdcans, uarts


def _parse_yaml_strict(text: str, rel_path: str) -> tuple[dict | None, list[ModuleDiagnostic]]:
    diags: list[ModuleDiagnostic] = []
    try:
        for token in yaml.scan(text):
            if isinstance(token, (yaml.tokens.AliasToken, yaml.tokens.AnchorToken, yaml.tokens.TagToken)):
                loc = f"{rel_path}:{token.start_mark.line + 1}:{token.start_mark.column + 1}"
                diags.append(ModuleDiagnostic("error", loc, "不允许使用 YAML 锚点、别名或标签"))
    except yaml.YAMLError as err:
        mark = getattr(err, "problem_mark", None)
        loc = f"{rel_path}:{mark.line + 1}:{mark.column + 1}" if mark else rel_path
        diags.append(ModuleDiagnostic("error", loc, f"YAML 语法错误: {getattr(err, 'problem', None) or err}"))
        return None, diags

    if diags:
        return None, diags

    try:
        node = yaml.compose(text, Loader=yaml.SafeLoader)
    except yaml.YAMLError as err:
        mark = getattr(err, "problem_mark", None)
        loc = f"{rel_path}:{mark.line + 1}:{mark.column + 1}" if mark else rel_path
        diags.append(ModuleDiagnostic("error", loc, f"YAML 语法错误: {getattr(err, 'problem', None) or err}"))
        return None, diags

    if node is None:
        diags.append(ModuleDiagnostic("error", f"{rel_path}:1:1", "模块清单为空，期望映射对象"))
        return None, diags

    def _to_python(cur, path_hint: str):
        if isinstance(cur, yaml.MappingNode):
            result: dict = {}
            for key_node, val_node in cur.value:
                k_loc = f"{rel_path}:{key_node.start_mark.line + 1}:{key_node.start_mark.column + 1}"
                if not isinstance(key_node, yaml.ScalarNode) or key_node.tag != "tag:yaml.org,2002:str":
                    diags.append(ModuleDiagnostic("error", k_loc, f"{path_hint or '<root>'} 包含非字符串键"))
                    continue
                key = key_node.value
                if key in result:
                    full = f"{path_hint}.{key}" if path_hint else key
                    diags.append(ModuleDiagnostic("error", k_loc, f"{full} 为重复键"))
                    continue
                full = f"{path_hint}.{key}" if path_hint else key
                result[key] = _to_python(val_node, full)
            return result
        if isinstance(cur, yaml.SequenceNode):
            return [_to_python(item, f"{path_hint}[{i}]") for i, item in enumerate(cur.value)]
        if isinstance(cur, yaml.ScalarNode):
            if cur.tag == "tag:yaml.org,2002:null":
                return None
            if cur.tag == "tag:yaml.org,2002:bool":
                return cur.value.lower() == "true"
            if cur.tag == "tag:yaml.org,2002:int":
                try:
                    return int(cur.value, 0)
                except ValueError:
                    return cur.value
            if cur.tag == "tag:yaml.org,2002:float":
                try:
                    return float(cur.value)
                except ValueError:
                    return cur.value
            return cur.value
        return None

    parsed = _to_python(node, "")
    if not isinstance(parsed, dict):
        diags.append(ModuleDiagnostic("error", f"{rel_path}:1:1", "根节点类型错误，期望映射对象"))
        return None, diags
    return parsed, diags


def _validate_string_list(
    raw: object,
    field_name: str,
    rel_path: str,
    diags: list[ModuleDiagnostic],
    valid_names: set[str] | None = None,
    unknown_label: str = "未知项",
) -> list[str]:
    if not isinstance(raw, list):
        diags.append(ModuleDiagnostic("error", rel_path, f"{field_name} 类型错误，期望列表"))
        return []
    seen: set[str] = set()
    items: list[str] = []
    for entry in raw:
        if not isinstance(entry, str) or not entry:
            diags.append(ModuleDiagnostic("error", rel_path, f"{field_name} 包含无效条目: {entry!r}"))
            continue
        if entry in seen:
            diags.append(ModuleDiagnostic("error", rel_path, f"{field_name} 包含重复条目: {entry}"))
            continue
        if valid_names is not None and entry not in valid_names:
            known = ", ".join(sorted(valid_names))
            diags.append(
                ModuleDiagnostic("error", rel_path, f"{field_name} 包含{unknown_label}: {entry}（可选: {known}）")
            )
            continue
        seen.add(entry)
        items.append(entry)
    return items


def normalize_params_rel(raw: str, root: Path) -> str:
    """Validate and normalize a manifest's relative params YAML path inside root."""
    candidate = raw.strip().replace("\\", "/")
    if not candidate:
        raise ValueError("params 路径不能为空")
    if candidate.startswith("/") or re.match(r"^[A-Za-z]:/", candidate):
        raise ValueError(f"params 必须使用相对项目根目录的路径: {raw!r}")
    if not (candidate.endswith(".yaml") or candidate.endswith(".yml")):
        raise ValueError(f"params 必须指向 .yaml 或 .yml 文件: {raw!r}")
    resolved = (root / candidate).resolve()
    root_resolved = root.resolve()
    if not resolved.is_relative_to(root_resolved):
        raise ValueError(f"params 路径不能越出项目根目录: {raw!r}")
    return os.path.relpath(resolved, root_resolved).replace("\\", "/")


def resolve_manifest(
    root: Path, name: str | None = None, path_override: Path | None = None
) -> ResolvedManifest:
    if path_override is not None:
        path = path_override.resolve()
        if name is None:
            name = path.stem
    else:
        if name is None:
            name = get_active_manifest_name(root)
        if not VALID_NAME_RE.fullmatch(name):
            res = ResolvedManifest(
                name=name,
                path=root / MODULES_DIR_REL / f"{name}.yaml",
                params_rel=DEFAULT_PARAMS_REL,
                params_path=root / DEFAULT_PARAMS_REL,
            )
            res.diagnostics.append(
                ModuleDiagnostic("error", str(ACTIVE_FILE_REL.as_posix()), f"无效的清单名称: {name!r}")
            )
            return res
        path = root / MODULES_DIR_REL / f"{name}.yaml"

    rel_path = _rel_posix(path, root)
    result = ResolvedManifest(
        name=name,
        path=path,
        params_rel=DEFAULT_PARAMS_REL,
        params_path=root / DEFAULT_PARAMS_REL,
    )
    if not path.is_file():
        available = ", ".join(list_manifest_names(root)) or "无"
        result.diagnostics.append(
            ModuleDiagnostic(
                "error",
                rel_path,
                f"模块清单不存在: {rel_path}（可用清单: {available}）",
            )
        )
        return result

    raw_data, parse_diags = _parse_yaml_strict(path.read_text(encoding="utf-8"), rel_path)
    result.diagnostics.extend(parse_diags)
    if raw_data is None:
        return result

    for key in raw_data:
        if key not in TOP_LEVEL_KEYS:
            result.diagnostics.append(ModuleDiagnostic("error", rel_path, f"未知顶层键: {key}"))

    # 0. Optional per-manifest params YAML path
    if "params" in raw_data and raw_data["params"] is not None:
        raw_params = raw_data["params"]
        if not isinstance(raw_params, str):
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "params 类型错误，期望相对 YAML 路径字符串或 null")
            )
        else:
            try:
                norm_params = normalize_params_rel(raw_params, root)
            except ValueError as err:
                result.diagnostics.append(ModuleDiagnostic("error", rel_path, str(err)))
            else:
                result.params_rel = norm_params
                result.params_path = root / norm_params

    # 1. Manual modules and motor drivers
    raw_modules = raw_data.get("modules", [])
    manual_features = _validate_string_list(
        raw_modules,
        "modules",
        rel_path,
        result.diagnostics,
        set(FEATURE_MODULES),
        unknown_label="未知功能模块",
    )
    raw_drivers = raw_data.get("motor_drivers", [])
    manual_drivers = _validate_string_list(
        raw_drivers,
        "motor_drivers",
        rel_path,
        result.diagnostics,
        set(MOTOR_DRIVERS),
        unknown_label="未知电机驱动",
    )
    result.manual_features = manual_features
    result.manual_drivers = manual_drivers

    # 2. Transport config
    raw_transport = raw_data.get("transport", {})
    if raw_transport is None:
        raw_transport = {}
    if not isinstance(raw_transport, dict):
        result.diagnostics.append(ModuleDiagnostic("error", rel_path, "transport 类型错误，期望映射对象"))
        raw_transport = {}
    for key in raw_transport:
        if key not in TRANSPORT_KEYS:
            result.diagnostics.append(ModuleDiagnostic("error", rel_path, f"transport 包含未知键: {key}"))

    transport_bus = raw_transport.get("bus")
    if transport_bus is not None and not isinstance(transport_bus, str):
        result.diagnostics.append(ModuleDiagnostic("error", rel_path, f"transport.bus 类型错误，期望 FDCAN 名称或 null"))
        transport_bus = None
    transport_send = _validate_string_list(
        raw_transport.get("send", []),
        "transport.send",
        rel_path,
        result.diagnostics,
        set(TRANSPORT_MESSAGES),
        unknown_label="未知传输消息",
    )
    transport_receive = _validate_string_list(
        raw_transport.get("receive", []),
        "transport.receive",
        rel_path,
        result.diagnostics,
        set(TRANSPORT_MESSAGES),
        unknown_label="未知传输消息",
    )
    result.transport_bus = transport_bus
    result.transport_send = transport_send
    result.transport_receive = transport_receive

    # 3. Hardware bindings
    raw_hw = raw_data.get("hardware", {})
    if raw_hw is None:
        raw_hw = {}
    if not isinstance(raw_hw, dict):
        result.diagnostics.append(ModuleDiagnostic("error", rel_path, "hardware 类型错误，期望映射对象"))
        raw_hw = {}
    for key in raw_hw:
        if key not in ALL_HARDWARE_FIELDS:
            result.diagnostics.append(ModuleDiagnostic("error", rel_path, f"hardware 包含未知键: {key}"))

    hw = default_hardware()
    for field_name in (*HARDWARE_CAN_FIELDS, *HARDWARE_UART_FIELDS):
        if field_name in raw_hw:
            val = raw_hw[field_name]
            if val is not None and not isinstance(val, str):
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, f"hardware.{field_name} 类型错误，期望字符串或 null")
                )
            else:
                hw[field_name] = val

    if "referee_protocol" in raw_hw:
        year = raw_hw["referee_protocol"]
        if not isinstance(year, int) or year not in VALID_REFEREE_PROTOCOLS:
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, f"hardware.referee_protocol 无效: {year!r}（可选整数 2026、2027）")
            )
        else:
            hw["referee_protocol"] = year

    if "remote_protocol" in raw_hw:
        proto = raw_hw["remote_protocol"]
        if proto not in VALID_REMOTE_PROTOCOLS:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"hardware.remote_protocol 无效: {proto!r}（可选: {', '.join(VALID_REMOTE_PROTOCOLS)}）",
                )
            )
        else:
            hw["remote_protocol"] = proto

    can_ext = dict(hw["can_extended"])  # type: ignore[arg-type]
    if "can_extended" in raw_hw:
        raw_ext = raw_hw["can_extended"]
        if not isinstance(raw_ext, dict):
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "hardware.can_extended 类型错误，期望映射对象")
            )
        else:
            for bus_name, flag in raw_ext.items():
                if bus_name not in VALID_CAN_BUSES:
                    result.diagnostics.append(
                        ModuleDiagnostic(
                            "error",
                            rel_path,
                            f"hardware.can_extended 包含未知总线: {bus_name}（可选: {', '.join(VALID_CAN_BUSES)}）",
                        )
                    )
                elif not isinstance(flag, bool):
                    result.diagnostics.append(
                        ModuleDiagnostic(
                            "error",
                            rel_path,
                            f"hardware.can_extended.{bus_name} 类型错误，期望 bool",
                        )
                    )
                else:
                    can_ext[bus_name] = flag
    hw["can_extended"] = can_ext

    for field_name in HARDWARE_BOOL_FIELDS:
        if field_name in raw_hw:
            val = raw_hw[field_name]
            if not isinstance(val, bool):
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, f"hardware.{field_name} 类型错误，期望 bool")
                )
            else:
                hw[field_name] = val

    result.hardware = hw

    # 4. Auto-dependency resolution (NEVER auto-add motor drivers or manual feature requirements!)
    manual_feature_set = set(manual_features)
    auto_features_set: set[str] = set()
    auto_deps_set: set[str] = {"CoreBase"}

    queue = list(manual_features)
    # If BoardTransport sends ChassisCmd, auto-add RobotCmd.
    if "BoardTransport" in manual_feature_set:
        for msg_name in transport_send:
            msg_spec = TRANSPORT_MESSAGES[msg_name]
            if msg_spec.send_auto_dep and msg_spec.send_auto_dep not in manual_feature_set:
                auto_features_set.add(msg_spec.send_auto_dep)
                queue.append(msg_spec.send_auto_dep)

    visited: set[str] = set()
    while queue:
        feat_name = queue.pop(0)
        if feat_name in visited:
            continue
        visited.add(feat_name)
        spec = FEATURE_MODULES[feat_name]
        for dep in spec.auto_deps:
            if dep in FEATURE_MODULES:
                if dep not in manual_feature_set and dep not in auto_features_set:
                    auto_features_set.add(dep)
                    queue.append(dep)
            elif dep in AUTO_DEPENDENCIES:
                auto_deps_set.add(dep)

    # Hardware-driven base deps
    if hw["imu"]:
        auto_deps_set.add("IMU")
    if hw["referee_uart"] is not None:
        auto_deps_set.add("Referee")
    if hw["vtm_uart"] is not None:
        auto_deps_set.add("VTM")
    if hw["usb_debug"]:
        auto_deps_set.add("UsbTelemetry")
    if hw["imu"] or hw["flash"] or hw["indicators"]:
        auto_deps_set.add("Tim1msTask")

    result.auto_features = sorted(auto_features_set)
    result.auto_deps = sorted(auto_deps_set)

    active_features = result.active_features
    active_drivers = result.active_drivers

    # 5. Validate manual motor drivers & manual feature dependencies
    for feat_name in sorted(active_features):
        spec = FEATURE_MODULES[feat_name]
        for drv in spec.required_drivers:
            if drv not in active_drivers:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"模块 {feat_name} 需要电机驱动 {drv}，请手动引入（运行 `qyg add {drv}`）；QYG 不会自动添加电机驱动",
                    )
                )
        for req_feat in spec.required_features:
            if req_feat not in manual_feature_set:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"模块 {feat_name} 依赖功能模块 {req_feat}，请手动引入（运行 `qyg add {req_feat}`）",
                    )
                )

    # 6. Validate BoardTransport config
    if "BoardTransport" in active_features:
        if not transport_send and not transport_receive:
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "已启用 BoardTransport，但 transport.send 和 transport.receive 均为空")
            )
        overlap = sorted(set(transport_send) & set(transport_receive))
        for msg_name in overlap:
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, f"transport 消息 {msg_name} 不能同时出现在 send 和 receive 中（禁止自环）")
            )
        if transport_bus is None:
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "已启用 BoardTransport，但 transport.bus 未配置")
            )
        for msg_name in transport_send:
            msg_spec = TRANSPORT_MESSAGES[msg_name]
            if msg_spec.send_requires_module and msg_spec.send_requires_module not in manual_feature_set:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"BoardTransport 发送 {msg_name} 需要功能模块 {msg_spec.send_requires_module}，请手动引入（运行 `qyg add {msg_spec.send_requires_module}`）",
                    )
                )

    # 7. Validate local topic publisher uniqueness & required local command sources
    cmd_publishers: list[str] = []
    remote_send_chassis_cmd = "BoardTransport" in active_features and "ChassisCmd" in transport_send
    if "RobotCmd" in active_features and not remote_send_chassis_cmd:
        cmd_publishers.append("RobotCmd")
    if "BoardTransport" in active_features and "ChassisCmd" in transport_receive:
        cmd_publishers.append("BoardTransport.receive[ChassisCmd]")
    if len(cmd_publishers) > 1:
        result.diagnostics.append(
            ModuleDiagnostic(
                "error",
                rel_path,
                f"Chassis_Command_Topic 存在重复发布者: {', '.join(cmd_publishers)}",
            )
        )
    if "Chassis" in active_features:
        if remote_send_chassis_cmd:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    "本板启用了 Chassis，不能同时在 BoardTransport.send 中将 RobotCmd 的 ChassisCmd 转发到远端",
                )
            )
        elif not cmd_publishers:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    "模块 Chassis 缺少本地 ChassisCmd 发布者，请启用 RobotCmd 或在 BoardTransport.receive 中加入 ChassisCmd",
                )
            )

    fb_publishers: list[str] = []
    if "Chassis" in active_features:
        fb_publishers.append("Chassis")
    if "BoardTransport" in active_features and "ChassisFeedback" in transport_receive:
        fb_publishers.append("BoardTransport.receive[ChassisFeedback]")
    if len(fb_publishers) > 1:
        result.diagnostics.append(
            ModuleDiagnostic(
                "error",
                rel_path,
                f"Chassis_Feedback_Topic 存在重复发布者: {', '.join(fb_publishers)}",
            )
        )

    # 8. Validate hardware bindings against H7_BSP.ioc (when present) and UART conflicts
    enabled_fdcans, enabled_uarts = _extract_ioc_enabled_ips(root)

    def _check_can(label: str, bus: str | None) -> None:
        if bus is None:
            return
        if bus not in VALID_CAN_BUSES:
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, f"{label} 引用了无效 CAN 总线 {bus!r}（可选: {', '.join(VALID_CAN_BUSES)}）")
            )
        elif enabled_fdcans is not None and bus not in enabled_fdcans:
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, f"{label} 引用了 {bus}，但 {IOC_NAME} 未启用该外设")
            )

    def _check_uart(label: str, uart: str | None) -> None:
        if uart is None:
            return
        if not re.fullmatch(r"U(?:S)?ART\d+", uart):
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, f"{label} 引用了无效串口名称 {uart!r}")
            )
        elif enabled_uarts is not None and uart not in enabled_uarts:
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, f"{label} 引用了 {uart}，但 {IOC_NAME} 未启用该串口")
            )

    for can_field in HARDWARE_CAN_FIELDS:
        val = hw[can_field]
        _check_can(f"hardware.{can_field}", val if isinstance(val, str) else None)
    if "BoardTransport" in active_features:
        _check_can("transport.bus", transport_bus)
    elif transport_bus is not None:
        _check_can("transport.bus", transport_bus)

    uart_owners: dict[str, list[str]] = {}
    for uart_field in HARDWARE_UART_FIELDS:
        val = hw[uart_field]
        if isinstance(val, str):
            _check_uart(f"hardware.{uart_field}", val)
            uart_owners.setdefault(val, []).append(uart_field)
    for uart_name, owners in sorted(uart_owners.items()):
        if len(owners) > 1:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"串口冲突: {', '.join(f'hardware.{o}' for o in owners)} 均绑定到 {uart_name}",
                )
            )

    for feat_name in sorted(active_features):
        spec = FEATURE_MODULES[feat_name]
        for can_field in spec.required_can_fields:
            if hw[can_field] is None:
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, f"模块 {feat_name} 需要配置 hardware.{can_field}")
                )
        for uart_field in spec.required_uart_fields:
            if hw[uart_field] is None:
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, f"模块 {feat_name} 需要配置 hardware.{uart_field}")
                )
        if spec.requires_imu and not hw["imu"]:
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, f"模块 {feat_name} 需要将 hardware.imu 设为 true")
            )

    # 9. Build deterministic deduplicated source list and compile definitions
    sources: list[str] = []
    seen_sources: set[str] = set()

    def _add_source(src: str) -> None:
        if src not in seen_sources:
            seen_sources.add(src)
            sources.append(src)

    for dep in result.auto_deps:
        for src in AUTO_DEPENDENCIES.get(dep, ()):
            _add_source(src)
    for drv_name in sorted(active_drivers):
        _add_source(MOTOR_DRIVERS[drv_name].source)
    for feat_name in sorted(active_features):
        for src in FEATURE_MODULES[feat_name].sources:
            _add_source(src)

    result.sources = sources

    can_ext_map = hw["can_extended"]
    assert isinstance(can_ext_map, dict)
    result.defines = {
        "GIMBAL": int("Gimbal" in active_features),
        "CHASSIS": int("Chassis" in active_features),
        "SHOOT": int("Shoot" in active_features),
        "H7_CLIENT_UI": int("ClientUI" in active_features),
        "H7_CLIENT_UI_LOCAL_INPUT": int("ClientUI" in active_features and "RobotCmd" in active_features),
        "H7_INPUT_KEYBOARD": int("KeyboardInput" in active_features),
        "H7_REMOTE_WFLY": int(hw["remote_protocol"] == "wfly"),
        "H7_BOARD_TRANSPORT": int("BoardTransport" in active_features),
        "H7_ROBOT_CMD": int("RobotCmd" in active_features),
        "H7_REFEREE_PROTOCOL": int(hw["referee_protocol"]),
        "H7_MOD_REFEREE": int("Referee" in auto_deps_set),
        "H7_MOD_VTM": int("VTM" in auto_deps_set),
        "H7_CAN1_EXTENDED": int(bool(can_ext_map.get("FDCAN1", False))),
        "H7_CAN2_EXTENDED": int(bool(can_ext_map.get("FDCAN2", False))),
        "H7_CAN3_EXTENDED": int(bool(can_ext_map.get("FDCAN3", False))),
    }
    for drv_name, drv_spec in MOTOR_DRIVERS.items():
        result.defines[drv_spec.macro] = int(drv_name in active_drivers)

    return result


def _natural_key(text: str) -> tuple[tuple[int, int | str], ...]:
    parts = re.split(r"(\d+)", text)
    return tuple((0, int(p)) if p.isdigit() else (1, p) for p in parts if p)


def _extract_leading_comments(text: str) -> str:
    header_lines: list[str] = []
    for line in text.splitlines():
        stripped = line.lstrip()
        if not stripped or stripped.startswith("#"):
            header_lines.append(line)
        else:
            break
    if not any("yaml-language-server:" in line and "$schema=" in line for line in header_lines):
        header_lines.insert(0, MANIFEST_SCHEMA_HEADER)
    return "\n".join(header_lines).rstrip() + "\n"


def _nullable_schema(inner: dict[str, object], description: str) -> dict[str, object]:
    return {
        "description": description,
        "oneOf": [
            {"type": "null"},
            inner,
        ],
    }


def build_manifest_schema(root: Path) -> dict[str, object]:
    enabled_fdcans, enabled_uarts = _extract_ioc_enabled_ips(root)
    can_choices = (
        sorted(enabled_fdcans, key=_natural_key)
        if enabled_fdcans
        else list(VALID_CAN_BUSES)
    )
    can_inner: dict[str, object] = {"type": "string", "enum": can_choices}
    if enabled_uarts:
        uart_inner: dict[str, object] = {
            "type": "string",
            "enum": sorted(enabled_uarts, key=_natural_key),
        }
    else:
        uart_inner = {"type": "string", "pattern": r"^U(S)?ART\d+$"}

    can_descriptions = {
        "gimbal_yaw_bus": "云台 Yaw 电机 CAN 总线（Gimbal 启用时必填）",
        "gimbal_pitch_bus": "云台 Pitch 电机 CAN 总线（Gimbal 启用时必填）",
        "chassis_wheel_bus": "底盘行走轮电机 CAN 总线（Chassis 启用时必填）",
        "chassis_steer_bus": "底盘舵向电机 CAN 总线（Chassis 启用时必填）",
        "shoot_bus": "发射机构电机 CAN 总线（Shoot 启用时必填）",
    }
    uart_descriptions = {
        "referee_uart": "裁判系统串口（ClientUI 启用时必填，不可与其他串口冲突）",
        "vtm_uart": "图传链路串口（KeyboardInput 启用时必填，不可与其他串口冲突）",
        "remote_uart": "遥控器 S.BUS 串口（RobotCmd 启用时必填，不可与其他串口冲突）",
    }
    bool_descriptions = {
        "imu": "启用板载 BMI088 IMU 与姿态解算任务（Gimbal 启用时必须为 true）",
        "flash": "启用板载 W25Q64JV OSPI Flash",
        "adc": "启用板载 ADC1 采样",
        "power": "启用板载可控电源输出",
        "indicators": "启用 WS2812、蜂鸣器与按键",
        "usb_debug": "启用 USB CDC 调试遥测任务（TransportTask）",
    }

    hw_props: dict[str, object] = {}
    for field_name in HARDWARE_CAN_FIELDS:
        hw_props[field_name] = _nullable_schema(dict(can_inner), can_descriptions[field_name])
    for field_name in HARDWARE_UART_FIELDS:
        hw_props[field_name] = _nullable_schema(dict(uart_inner), uart_descriptions[field_name])
    hw_props["referee_protocol"] = {
        "type": "integer",
        "enum": list(VALID_REFEREE_PROTOCOLS),
        "default": 2026,
        "description": "裁判系统和图传串口协议赛季，选 2027 时图传使用 921600 波特率",
    }
    hw_props["remote_protocol"] = {
        "type": "string",
        "enum": list(VALID_REMOTE_PROTOCOLS),
        "default": "sbus",
        "description": "遥控器通道映射协议（sbus 或 wfly）",
    }
    hw_props["can_extended"] = {
        "type": "object",
        "description": "各路 Classic CAN 是否允许扩展帧接收",
        "additionalProperties": False,
        "required": list(VALID_CAN_BUSES),
        "properties": {
            bus: {
                "type": "boolean",
                "default": False,
                "description": f"{bus} 扩展帧开关",
            }
            for bus in VALID_CAN_BUSES
        },
    }
    for field_name in HARDWARE_BOOL_FIELDS:
        hw_props[field_name] = {
            "type": "boolean",
            "description": bool_descriptions[field_name],
        }

    msg_item_schema = {
        "type": "string",
        "oneOf": [
            {
                "const": spec.name,
                "description": f"{spec.name}（CAN ID 0x{spec.can_id:03X}，本地 Topic: {spec.topic}）",
            }
            for spec in TRANSPORT_MESSAGES.values()
        ],
    }

    return {
        "$schema": "http://json-schema.org/draft-07/schema#",
        "title": "H7_Framework QYG Module Manifest",
        "description": "由 `qyg sync` 自动生成，供编辑器补全与校验 Config/modules/*.yaml。",
        "type": "object",
        "additionalProperties": False,
        "required": list(REQUIRED_TOP_LEVEL_KEYS),
        "properties": {
            "params": {
                "description": f"可选参数 YAML 相对路径（省略或 null 时默认使用 {DEFAULT_PARAMS_REL}）",
                "oneOf": [
                    {"type": "null"},
                    {"type": "string", "pattern": r"^[^/\\].*\.ya?ml$"},
                ],
            },
            "modules": {
                "type": "array",
                "description": "手动引入的功能模块列表（不会自动补加电机驱动）",
                "uniqueItems": True,
                "items": {
                    "type": "string",
                    "oneOf": [
                        {"const": name, "description": spec.description}
                        for name, spec in FEATURE_MODULES.items()
                    ],
                },
            },
            "motor_drivers": {
                "type": "array",
                "description": "手动引入的电机驱动列表（QYG 不会自动添加电机驱动）",
                "uniqueItems": True,
                "items": {
                    "type": "string",
                    "oneOf": [
                        {"const": name, "description": spec.description}
                        for name, spec in MOTOR_DRIVERS.items()
                    ],
                },
            },
            "transport": {
                "type": "object",
                "description": "可选 BoardTransport 板间 Classic CAN 通信配置",
                "additionalProperties": False,
                "required": list(TRANSPORT_KEYS),
                "properties": {
                    "bus": _nullable_schema(
                        dict(can_inner),
                        "板间通信 CAN 总线（启用 BoardTransport 时必填）",
                    ),
                    "send": {
                        "type": "array",
                        "description": "本板发送的板间消息列表",
                        "uniqueItems": True,
                        "items": msg_item_schema,
                    },
                    "receive": {
                        "type": "array",
                        "description": "本板接收的板间消息列表",
                        "uniqueItems": True,
                        "items": msg_item_schema,
                    },
                },
            },
            "hardware": {
                "type": "object",
                "description": "本清单绑定的板级硬件资源",
                "additionalProperties": False,
                "required": list(REQUIRED_HARDWARE_FIELDS),
                "properties": hw_props,
            },
        },
    }


def render_manifest_schema(root: Path) -> str:
    return json.dumps(build_manifest_schema(root), indent=2, ensure_ascii=False) + "\n"


def sync_manifest_schema(root: Path) -> bool:
    target = root / MANIFEST_SCHEMA_REL
    changed = _write_changed(target, render_manifest_schema(root))
    if changed:
        print(f"Updated {target}")
    return changed


def check_manifest_schema(root: Path) -> tuple[str, list[ModuleDiagnostic]]:
    target = root / MANIFEST_SCHEMA_REL
    rel = MANIFEST_SCHEMA_REL.as_posix()
    if not target.is_file():
        return (
            "missing",
            [ModuleDiagnostic("error", rel, "模块清单 Schema 文件缺失，请运行 qyg sync 生成")],
        )
    expected = render_manifest_schema(root)
    actual = target.read_text(encoding="utf-8")
    if actual != expected:
        return (
            "stale",
            [ModuleDiagnostic("error", rel, "模块清单 Schema 与当前注册表或 IOC 不一致，请运行 qyg sync 更新")],
        )
    return "synced", []


def edit_manifest_items(root: Path, action: str, items: list[str], name: str | None = None) -> int:
    if name is None:
        name = get_active_manifest_name(root)
    target = manifest_path(root, name)
    if not target.is_file():
        raise ValueError(f"模块清单不存在: {_rel_posix(target, root)}")

    valid_all = set(FEATURE_MODULES) | set(MOTOR_DRIVERS)
    for item in items:
        if item not in valid_all:
            feats = ", ".join(sorted(FEATURE_MODULES))
            drvs = ", ".join(sorted(MOTOR_DRIVERS))
            raise ValueError(f"未知模块或电机驱动: {item}（功能模块: {feats}；电机驱动: {drvs}）")

    original_text = target.read_text(encoding="utf-8")
    raw_data, parse_diags = _parse_yaml_strict(original_text, _rel_posix(target, root))
    if raw_data is None or any(d.severity == "error" for d in parse_diags):
        for d in parse_diags:
            print(f"{d.location}: {d.severity}: {d.message}")
        return 1

    modules = list(raw_data.get("modules") or []) if isinstance(raw_data.get("modules"), list) else []
    drivers = list(raw_data.get("motor_drivers") or []) if isinstance(raw_data.get("motor_drivers"), list) else []
    changed = False

    for item in items:
        if item in FEATURE_MODULES:
            if action == "add":
                if item not in modules:
                    modules.append(item)
                    changed = True
                    print(f"已添加功能模块 {item} 到 {_rel_posix(target, root)}")
                else:
                    print(f"功能模块 {item} 已在清单中")
            else:
                if item in modules:
                    modules.remove(item)
                    changed = True
                    print(f"已从 {_rel_posix(target, root)} 移除功能模块 {item}")
                else:
                    print(f"功能模块 {item} 未在清单中")
        else:
            if action == "add":
                if item not in drivers:
                    drivers.append(item)
                    changed = True
                    print(f"已添加电机驱动 {item} 到 {_rel_posix(target, root)}")
                else:
                    print(f"电机驱动 {item} 已在清单中")
            else:
                if item in drivers:
                    drivers.remove(item)
                    changed = True
                    print(f"已从 {_rel_posix(target, root)} 移除电机驱动 {item}")
                else:
                    print(f"电机驱动 {item} 未在清单中")

    if changed:
        raw_data["modules"] = modules
        raw_data["motor_drivers"] = drivers
        ordered = {k: raw_data[k] for k in TOP_LEVEL_KEYS if k in raw_data}
        for k, v in raw_data.items():
            if k not in ordered:
                ordered[k] = v
        rendered = yaml.safe_dump(ordered, allow_unicode=True, sort_keys=False, default_flow_style=False)
        header = _extract_leading_comments(original_text)
        _write_changed(target, header + rendered)

    # Show current diagnostics as helpful feedback (without reverting user edit).
    resolved = resolve_manifest(root, name)
    for d in resolved.diagnostics:
        print(f"{d.location}: {d.severity}: {d.message}")
    return 0


def _can_ptr(bus: object) -> str:
    if isinstance(bus, str) and bus.startswith("FDCAN"):
        return f"&hfdcan{bus.removeprefix('FDCAN')}"
    return "nullptr"


def _uart_ptr(uart: object) -> str:
    if isinstance(uart, str):
        m = re.fullmatch(r"U(?:S)?ART(\d+)", uart)
        if m:
            return f"&huart{m.group(1)}"
    return "nullptr"


def _c_bool(val: object) -> str:
    return "true" if bool(val) else "false"


def _render_board_config_cpp(resolved: ResolvedManifest) -> str:
    hw = resolved.hardware
    lines = [
        f"// Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        '#include "board_config.h"',
        "",
        "const BoardHardware &BoardConfig_Get(void)",
        "{",
        "    static const BoardHardware hardware{",
        f"        .gimbal_yaw_bus = {_can_ptr(hw['gimbal_yaw_bus'])},",
        f"        .gimbal_pitch_bus = {_can_ptr(hw['gimbal_pitch_bus'])},",
        f"        .chassis_wheel_bus = {_can_ptr(hw['chassis_wheel_bus'])},",
        f"        .chassis_steer_bus = {_can_ptr(hw['chassis_steer_bus'])},",
        f"        .shoot_bus = {_can_ptr(hw['shoot_bus'])},",
        f"        .imu = {_c_bool(hw['imu'])},",
        f"        .flash = {_c_bool(hw['flash'])},",
        f"        .adc = {_c_bool(hw['adc'])},",
        f"        .power = {_c_bool(hw['power'])},",
        f"        .indicators = {_c_bool(hw['indicators'])},",
        f"        .usb_debug = {_c_bool(hw['usb_debug'])},",
        f"        .referee_uart = {_uart_ptr(hw['referee_uart'])},",
        f"        .vtm_uart = {_uart_ptr(hw['vtm_uart'])},",
        f"        .remote_uart = {_uart_ptr(hw['remote_uart'])},",
        "    };",
        "    return hardware;",
        "}",
        "",
    ]
    return "\n".join(lines)


def _render_board_tasks_c(resolved: ResolvedManifest) -> str:
    hw = resolved.hardware
    tasks: list[tuple[str, str, str]] = []
    if hw["usb_debug"]:
        tasks.append(("TransportTaskHandle", "Transport_Task", "TransportTask_attributes"))
    tasks.append(("CanTxTaskHandle", "Can_Tx_Task", "CanTxTask_attributes"))
    tasks.append(("StatusTaskHandle", "Status_Task", "StatusTask_attributes"))
    if hw["imu"] or hw["flash"] or hw["indicators"]:
        tasks.append(("TIM_1ms_TaskHandle", "TIM1msTask", "TIM_1ms_Task_attributes"))
    if hw["imu"]:
        tasks.append(("BMI088TaskHandle", "BMI088_Task", "BMI088Task_attributes"))
    tasks.append(("ControlTaskHandle", "Control_Task", "ControlTask_attributes"))

    lines = [
        f"// Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        '#include "board_tasks.h"',
        '#include "main.h"',
        "",
        "void Board_CreateTasks(void)",
        "{",
    ]
    for handle, entry, attr in tasks:
        lines.append(f"    {handle} = osThreadNew({entry}, NULL, &{attr});")
    checks = " ||\n        ".join(f"{handle} == NULL" for handle, _, _ in tasks)
    lines.extend(
        [
            f"    if ({checks})",
            "    {",
            "        Error_Handler();",
            "    }",
            "}",
            "",
        ]
    )
    return "\n".join(lines)


def _render_control_task_cpp(resolved: ResolvedManifest) -> str:
    feats = resolved.active_features
    has_transport = "BoardTransport" in feats
    has_robot_cmd = "RobotCmd" in feats
    has_gimbal = "Gimbal" in feats
    has_chassis = "Chassis" in feats
    has_shoot = "Shoot" in feats
    has_keyboard = "KeyboardInput" in feats
    has_client_ui = "ClientUI" in feats
    remote_chassis_tx = has_transport and "ChassisCmd" in resolved.transport_send

    includes = ['"Init.h"', '"cmsis_os2.h"']
    if has_transport:
        includes.append('"board_transport.h"')
    if has_robot_cmd:
        includes.extend(
            [
                '"RobotCmd.hpp"',
                '"message_center.h"',
                '"output.h"',
                '"remote_input.hpp"',
                '"vision_input.hpp"',
            ]
        )
        if remote_chassis_tx:
            includes.append('"remote_publisher.h"')
    if has_keyboard:
        includes.append('"keyboard_input.hpp"')
    if has_gimbal:
        includes.append('"Gimbal.hpp"')
    if has_chassis:
        includes.append('"Chassis.hpp"')
    if has_shoot:
        includes.append('"Shoot.hpp"')
    if has_client_ui:
        includes.append('"ClientUI.hpp"')

    lines = [
        f"// Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        *(f"#include {inc}" for inc in includes),
        "",
        'extern "C" void Control_Task(void *argument)',
        "{",
        "    (void)argument;",
        "    osThreadSetPriority(osThreadGetId(), osPriorityHigh1);",
        "    if (System_Init_GetState() == SYSTEM_INIT_FATAL)",
        "    {",
        "        for (;;)",
        "        {",
        "            osDelay(1000U);",
        "        }",
        "    }",
        "",
    ]
    if has_transport:
        lines.append("    (void)BoardTransport_Init();")
    if has_robot_cmd:
        lines.append("    static LocalPublisher<GimbalCmd> gimbal_output(MessageCenter::Gimbal_Command_Topic);")
        if remote_chassis_tx:
            lines.append("    static RemotePublisher<ChassisCmd> chassis_output;")
        else:
            lines.append("    static LocalPublisher<ChassisCmd> chassis_output(MessageCenter::Chassis_Command_Topic);")
        lines.append("    static LocalPublisher<ShootCmd> shoot_output(MessageCenter::Shoot_Command_Topic);")
        shoot_flag = "true" if has_shoot else "false"
        lines.extend(
            [
                f"    if (!RobotCmd_Init(gimbal_output.Bind(), chassis_output.Bind(), shoot_output.Bind(), {shoot_flag}))",
                "    {",
                "        for (;;)",
                "        {",
                "            osDelay(1000U);",
                "        }",
                "    }",
                "    (void)RemoteInput_Init();",
                "    VisionInput_Init();",
            ]
        )
    if has_gimbal:
        lines.append("    Gimbal_Init();")
    if has_chassis:
        lines.append("    (void)Chassis_Init();")
    if has_shoot:
        lines.append("    (void)Shoot_Init();")

    lines.extend(
        [
            "",
            "    for (;;)",
            "    {",
            "        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);",
        ]
    )
    if has_transport:
        lines.append("        BoardTransport_Poll();")
    if has_robot_cmd:
        lines.append("        RemoteInput_Update();")
        if has_keyboard:
            lines.append("        KeyboardInput_Update();")
        lines.append("        VisionInput_Update();")
        lines.append("        RobotCmd_Update();")
    if has_gimbal:
        lines.append("        Gimbal_Update();")
    if has_chassis:
        lines.append("        Chassis_Update();")
    if has_shoot:
        lines.append("        Shoot_Update();")
    if has_client_ui:
        lines.append("        ClientUI_Capture();")
    lines.extend(["    }", "}", ""])
    return "\n".join(lines)


def _render_transport_cpp(resolved: ResolvedManifest) -> str:
    rx_msgs = [TRANSPORT_MESSAGES[m] for m in resolved.transport_receive]
    tx_direct_msgs = [TRANSPORT_MESSAGES[m] for m in resolved.transport_send if TRANSPORT_MESSAGES[m].tx_mode == "direct"]
    tx_topic_msgs = [TRANSPORT_MESSAGES[m] for m in resolved.transport_send if TRANSPORT_MESSAGES[m].tx_mode == "topic"]

    lines = [
        f"// Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        '#include "board_transport.h"',
        "",
        '#include "transport_channel.h"',
        '#include "transport_config.h"',
        "",
        "namespace",
        "{",
        "bool initialized;",
    ]
    for spec in rx_msgs:
        lines.append(f"TransportRxChannel<{spec.cpp_type}> rx_{spec.name.lower()};")
    for spec in tx_direct_msgs:
        lines.append(f"TransportDirectTxChannel<{spec.cpp_type}> tx_{spec.name.lower()};")
    for spec in tx_topic_msgs:
        lines.append(f"TransportTopicTxChannel<{spec.cpp_type}> tx_{spec.name.lower()};")
    lines.extend(
        [
            "}",
            "",
            "FDCAN_HandleTypeDef *TransportConfig_Bus(void)",
            "{",
            f"    return {_can_ptr(resolved.transport_bus)};",
            "}",
            "",
            "bool BoardTransport_Init(void)",
            "{",
            "    if (!initialized)",
            "    {",
        ]
    )
    if rx_msgs:
        checks = " &&\n            ".join(
            f"rx_{spec.name.lower()}.Init(TransportConfig_Bus())" for spec in rx_msgs
        )
        lines.append(f"        initialized = {checks};")
    else:
        lines.append("        initialized = TransportConfig_Bus() != nullptr;")
    lines.extend(
        [
            "    }",
            "    return initialized;",
            "}",
            "",
            "bool BoardTransport_IsOnline(void)",
            "{",
        ]
    )
    if rx_msgs:
        checks = " && ".join(f"rx_{spec.name.lower()}.IsOnline()" for spec in rx_msgs)
        lines.append(f"    return initialized && {checks};")
    else:
        # TX-only transport cannot infer peer liveness from CAN submit results.
        lines.append("    return false;")
    lines.extend(
        [
            "}",
            "",
            "uint32_t BoardTransport_OfflineDurationMs(void)",
            "{",
        ]
    )
    if rx_msgs:
        lines.append("    uint32_t max_duration = 0U;")
        for spec in rx_msgs:
            lines.extend(
                [
                    f"    const uint32_t dur_{spec.name.lower()} = rx_{spec.name.lower()}.OfflineDurationMs();",
                    f"    if (dur_{spec.name.lower()} > max_duration) {{ max_duration = dur_{spec.name.lower()}; }}",
                ]
            )
        lines.append("    return max_duration;")
    else:
        lines.append("    return 0U;")
    lines.extend(
        [
            "}",
            "",
            "void BoardTransport_Poll(void)",
            "{",
            "    if (!initialized) { return; }",
        ]
    )
    for spec in rx_msgs:
        lines.append(f"    rx_{spec.name.lower()}.Poll();")
    for spec in tx_topic_msgs:
        lines.append(f"    tx_{spec.name.lower()}.Poll(TransportConfig_Bus());")
    lines.extend(["}", ""])

    if any(spec.name == "ChassisCmd" for spec in tx_direct_msgs):
        lines.extend(
            [
                "void BoardTransport_SendChassis(const ChassisCmd &command)",
                "{",
                "    if (!initialized) { return; }",
                "    (void)tx_chassiscmd.Send(TransportConfig_Bus(), command);",
                "}",
                "",
            ]
        )
    return "\n".join(lines)


def create_manifest(
    root: Path,
    name: str,
    from_name: str = DEFAULT_MANIFEST,
    params_rel: str | None = None,
    select: bool = False,
) -> Path:
    validate_manifest_name(name)
    target = manifest_path(root, name)
    if target.exists():
        raise ValueError(f"模块清单已存在，拒绝覆盖: {_rel_posix(target, root)}")

    src = manifest_path(root, from_name)
    if not src.is_file():
        available = ", ".join(list_manifest_names(root)) or "无"
        raise ValueError(f"模板清单不存在: {_rel_posix(src, root)}（可用清单: {available}）")

    raw_data, parse_diags = _parse_yaml_strict(src.read_text(encoding="utf-8"), _rel_posix(src, root))
    if raw_data is None or any(d.severity == "error" for d in parse_diags):
        msgs = "; ".join(f"{d.location}: {d.message}" for d in parse_diags)
        raise ValueError(f"读取模板清单失败: {msgs}")

    if params_rel is not None:
        raw_data["params"] = normalize_params_rel(params_rel, root)

    ordered = {k: raw_data[k] for k in TOP_LEVEL_KEYS if k in raw_data}
    for k, v in raw_data.items():
        if k not in ordered:
            ordered[k] = v
    header = (
        f"{MANIFEST_SCHEMA_HEADER}\n"
        f"# 自定义模块清单：{name}（基于 {from_name} 创建）\n"
    )
    body = yaml.safe_dump(ordered, allow_unicode=True, sort_keys=False, default_flow_style=False)
    _write_changed(target, header + body)
    if select:
        set_active_manifest_name(root, name)
    return target


def _render_cmake_fragment(resolved: ResolvedManifest, output_dir: Path) -> str:
    gen_posix = output_dir.resolve().as_posix()
    all_sources = [f"${{CMAKE_SOURCE_DIR}}/{src}" for src in resolved.sources]
    all_sources.extend(
        [
            f"{gen_posix}/board_config_generated.cpp",
            f"{gen_posix}/board_tasks_generated.c",
            f"{gen_posix}/control_task_generated.cpp",
        ]
    )
    if resolved.transport_enabled:
        all_sources.append(f"{gen_posix}/transport_generated.cpp")

    lines = [
        f"# Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        f'set(H7_ACTIVE_MANIFEST "{resolved.name}")',
        f'set(H7_ROBOT_PARAMS "${{CMAKE_SOURCE_DIR}}/{resolved.params_rel}")',
        "set(H7_MODULE_SOURCES",
        *(f'    "{src}"' for src in all_sources),
        ")",
        "set(H7_MODULE_COMPILE_DEFINITIONS",
        *(f"    {key}={val}" for key, val in resolved.defines.items()),
        ")",
        "",
    ]
    return "\n".join(lines)


def generate_module_artifacts(root: Path, name: str | None, output_dir: Path) -> ResolvedManifest:
    resolved = resolve_manifest(root, name)
    if resolved.has_errors:
        return resolved

    output_dir.mkdir(parents=True, exist_ok=True)
    _write_changed(output_dir / "board_config_generated.cpp", _render_board_config_cpp(resolved))
    _write_changed(output_dir / "board_tasks_generated.c", _render_board_tasks_c(resolved))
    _write_changed(output_dir / "control_task_generated.cpp", _render_control_task_cpp(resolved))

    transport_out = output_dir / "transport_generated.cpp"
    if resolved.transport_enabled:
        _write_changed(transport_out, _render_transport_cpp(resolved))
    elif transport_out.exists():
        transport_out.unlink()

    _write_changed(output_dir / "h7_modules.cmake", _render_cmake_fragment(resolved, output_dir))
    return resolved


def parse_generated_cmake_fragment(gen_dir: Path) -> dict[str, object] | None:
    cmake_path = gen_dir / "h7_modules.cmake"
    if not cmake_path.is_file():
        return None
    text = cmake_path.read_text(encoding="utf-8")
    manifest_match = re.search(r'set\(H7_ACTIVE_MANIFEST\s+"([^"]*)"\)', text)
    params_match = re.search(r'set\(H7_ROBOT_PARAMS\s+"([^"]*)"\)', text)
    defines: dict[str, int] = {}
    def_block = re.search(r"set\(H7_MODULE_COMPILE_DEFINITIONS\b(.*?)\)", text, flags=re.S)
    if def_block:
        for key, val in re.findall(r"\b([A-Za-z_]\w*)=([0-9]+)\b", def_block.group(1)):
            defines[key] = int(val)
    gen_files = [
        cmake_path,
        gen_dir / "board_config_generated.cpp",
        gen_dir / "board_tasks_generated.c",
        gen_dir / "control_task_generated.cpp",
        gen_dir / "transport_generated.cpp",
    ]
    mtime_ns = max(p.stat().st_mtime_ns for p in gen_files if p.is_file())
    return {
        "manifest": manifest_match.group(1) if manifest_match else None,
        "params": params_match.group(1) if params_match else None,
        "defines": defines,
        "mtime_ns": mtime_ns,
    }


def check_generated_module_artifacts(
    root: Path, resolved: ResolvedManifest, gen_dir: Path
) -> tuple[str, list[str]]:
    _ = root
    if resolved.has_errors:
        return "invalid", []
    cmake_path = gen_dir / "h7_modules.cmake"
    if not cmake_path.is_file():
        return "missing", ["h7_modules.cmake"]

    expected_files: dict[str, str] = {
        "board_config_generated.cpp": _render_board_config_cpp(resolved),
        "board_tasks_generated.c": _render_board_tasks_c(resolved),
        "control_task_generated.cpp": _render_control_task_cpp(resolved),
        "h7_modules.cmake": _render_cmake_fragment(resolved, gen_dir),
    }
    changed: list[str] = []
    for filename, expected_content in expected_files.items():
        path = gen_dir / filename
        if not path.is_file() or path.read_text(encoding="utf-8") != expected_content:
            changed.append(filename)

    transport_path = gen_dir / "transport_generated.cpp"
    if resolved.transport_enabled:
        expected_transport = _render_transport_cpp(resolved)
        if not transport_path.is_file() or transport_path.read_text(encoding="utf-8") != expected_transport:
            changed.append("transport_generated.cpp")
    elif transport_path.exists():
        changed.append("transport_generated.cpp")

    return ("synced", []) if not changed else ("stale", changed)


def print_manifest_list(root: Path, name: str | None = None) -> int:
    resolved = resolve_manifest(root, name)
    available = list_manifest_names(root)
    print(f"Active manifest: {resolved.name} ({_rel_posix(resolved.path, root)})")
    print(f"Params file:     {resolved.params_rel}")
    if available:
        print(f"Available:       {', '.join(available)}")
    print("Manual modules:")
    if resolved.manual_features:
        for feat in resolved.manual_features:
            print(f"  - {feat:<16} {FEATURE_MODULES[feat].description}")
    else:
        print("  (无)")
    print("Manual motor drivers:")
    if resolved.manual_drivers:
        for drv in resolved.manual_drivers:
            print(f"  - {drv:<16} {MOTOR_DRIVERS[drv].description}")
    else:
        print("  (无)")
    print("Auto dependencies:")
    auto_all = [*resolved.auto_features, *resolved.auto_deps]
    if auto_all:
        for dep in auto_all:
            tag = "feature" if dep in resolved.auto_features else "base"
            print(f"  - {dep:<16} ({tag})")
    else:
        print("  (无)")
    if resolved.transport_enabled:
        print(
            f"Transport:       bus={resolved.transport_bus}, "
            f"send={resolved.transport_send}, receive={resolved.transport_receive}"
        )
    else:
        print("Transport:       未启用")
    if resolved.diagnostics:
        print("Diagnostics:")
        for d in resolved.diagnostics:
            print(f"  {d.location}: {d.severity}: {d.message}")
    return 1 if resolved.has_errors else 0
