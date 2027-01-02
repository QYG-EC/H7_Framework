#!/usr/bin/env python3
"""Three-layer QYG manifest loading, peripheral/motor validation, CAN ID conflict checking, and code generation."""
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
VALID_MOTOR_NAME_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")
CPP_RESERVED_NAMES = {
    "alignas", "alignof", "and", "and_eq", "asm", "auto", "bitand", "bitor", "bool", "break",
    "case", "catch", "char", "char8_t", "char16_t", "char32_t", "class", "compl", "concept",
    "const", "consteval", "constexpr", "constinit", "const_cast", "continue", "co_await",
    "co_return", "co_yield", "decltype", "default", "delete", "do", "double", "dynamic_cast",
    "else", "enum", "explicit", "export", "extern", "false", "float", "for", "friend", "goto",
    "if", "inline", "int", "long", "mutable", "namespace", "new", "noexcept", "not", "not_eq",
    "nullptr", "operator", "or", "or_eq", "private", "protected", "public", "register",
    "reinterpret_cast", "requires", "return", "short", "signed", "sizeof", "static",
    "static_assert", "static_cast", "struct", "switch", "template", "this", "thread_local",
    "throw", "true", "try", "typedef", "typeid", "typename", "union", "unsigned", "using",
    "virtual", "void", "volatile", "wchar_t", "while", "xor", "xor_eq", "kCount",
}

VALID_CAN_BUSES = ("FDCAN1", "FDCAN2", "FDCAN3")
VALID_VTM_TYPES = ("legacy", "new")
VTM_TYPES_BY_YEAR = {2026: VALID_VTM_TYPES, 2027: ("new",)}
VALID_REFEREE_PROTOCOLS = tuple(VTM_TYPES_BY_YEAR)
VALID_REMOTE_PROTOCOLS = ("sbus", "wfly")
VALID_DJI_MODELS = ("M3508", "M2006", "GM6020")
VALID_DJI_CONTROL_MODES = ("CURRENT", "VOLTAGE")
VALID_DM_MODES = ("MIT", "POSITION_SPEED", "SPEED", "FORCE_POSITION")
DM_MODE_ID_OFFSETS = {
    "MIT": 0x000,
    "POSITION_SPEED": 0x100,
    "SPEED": 0x200,
    "FORCE_POSITION": 0x300,
}
VALID_LK_MODES = ("SINGLE", "BROADCAST")
VALID_ROBSTRIDE_MODELS = ("EL05", "RS00", "RS01", "RS02", "RS03", "RS04", "RS05", "RS06")
EXTENDED_FRAME_DRIVERS = ("VESCMotor", "RobStrideMotor")

VALID_USB_STACKS = ("none", "st_usb", "cherryusb")
VALID_USB_PORT_ROLES = ("erictool", "raw_cdc", "uart_bridge")
USB_MAX_PORTS_BY_STACK: dict[str, int] = {"none": 0, "st_usb": 1, "cherryusb": 4}
USB_MAX_IN_EPS = 8
USB_MAX_OUT_EPS = 8
USB_DWC2_FIFO_WORDS_MAX = 1024
USB_DWC2_RX_FIFO_WORDS = 256
USB_DWC2_EP0_TX_FIFO_WORDS = 64
USB_DWC2_BULK_IN_FIFO_WORDS = 128
USB_DWC2_INT_IN_FIFO_WORDS = 32
USB_DEFAULT_VID = 0x0483
USB_DEFAULT_PID_BY_STACK: dict[str, int] = {"none": 0x5740, "st_usb": 0x5740, "cherryusb": 0x5741}
USB_DEFAULT_MANUFACTURER = "H7_Framework"
USB_DEFAULT_PRODUCT = "H7 USB CDC"
USB_PORT_ID_RE = re.compile(r"^[a-z][a-z0-9_]{0,23}$")
USB_ASCII_RE = re.compile(r"^[\x20-\x7e]+$")

SUPERCAP_TX_CAN_ID = 0x061
SUPERCAP_RX_CAN_ID = 0x051

ONBOARD_BOOL_FIELDS = (
    "imu",
    "flash",
    "adc",
    "power",
    "indicators",
    "usb_debug",
)
ONBOARD_GROUPS = {
    "power_outputs": ("dc24_0", "dc24_1", "dc5"),
    "indicator_devices": ("ws2812", "buzzer", "key"),
}
USB_CHANNELS = {
    "yaw": "Euler_Yaw_rad", "pitch": "Euler_Pitch_rad", "roll": "Euler_Roll_rad",
    "gyro_x": "Corrected_Gyro_X_rad_s", "gyro_y": "Corrected_Gyro_Y_rad_s", "gyro_z": "Corrected_Gyro_Z_rad_s",
    "accel_x": "Original_Accel_X_m_s2", "accel_y": "Original_Accel_Y_m_s2", "accel_z": "Original_Accel_Z_m_s2",
    "temperature": "Temperature_C",
    "quat_w": "Quaternion_W", "quat_x": "Quaternion_X", "quat_y": "Quaternion_Y", "quat_z": "Quaternion_Z",
    "bias_x": "VQF_Gyro_Bias_X_rad_s", "bias_y": "VQF_Gyro_Bias_Y_rad_s", "bias_z": "VQF_Gyro_Bias_Z_rad_s",
    "accel_norm": "Accel_Norm_m_s2", "dt": "D_T_s",
}
ONBOARD_SETTINGS = {
    "imu_config": {
        "tau_accel_s": {"title": "加速度滤波时间常数 (s)", "type": "number", "minimum": 0.1, "maximum": 30, "default": 3.0},
        "rest_min_s": {"title": "静止判定时间 (s)", "type": "number", "minimum": 0.1, "maximum": 30, "default": 1.5},
        "rest_filter_s": {"title": "静止检测滤波 (s)", "type": "number", "minimum": 0.01, "maximum": 10, "default": 0.5},
        "rest_gyro_deg_s": {"title": "静止角速度阈值 (°/s)", "type": "number", "minimum": 0.01, "maximum": 30, "default": 3.5},
        "rest_accel_m_s2": {"title": "静止加速度阈值 (m/s²)", "type": "number", "minimum": 0.01, "maximum": 10, "default": 0.5},
        "bias_clip_deg_s": {"title": "零偏限幅 (°/s)", "type": "number", "minimum": 0.01, "maximum": 30, "default": 2.0},
        "motion_bias": {"title": "运动零偏估计", "type": "boolean", "default": True},
        "rest_bias": {"title": "静止零偏估计", "type": "boolean", "default": True},
    },
    "indicators_config": {
        "led_period_ms": {"title": "灯刷新周期 (ms)", "type": "integer", "minimum": 1, "maximum": 1000, "default": 10},
        "buzzer_hz": {"title": "蜂鸣器频率 (Hz)", "type": "integer", "minimum": 20, "maximum": 20000, "default": 4000},
        "key_period_ms": {"title": "按键采样周期 (ms)", "type": "integer", "minimum": 1, "maximum": 100, "default": 50},
    },
    "usb_debug_config": {
        "frequency_hz": {"title": "发送频率 (Hz)", "type": "integer", "default": 1000,
                         "enum": [hz for hz in range(1, 1001) if 1000 % hz == 0]},
        "channels": {"title": "遥测通道", "type": "array", "items": {"type": "string", "enum": list(USB_CHANNELS)},
                     "minItems": 1, "uniqueItems": True, "default": ["yaw", "pitch", "roll"]},
    },
    "flash_config": {
        "mode": {"title": "访问模式", "type": "string", "enum": ["normal", "memory_mapped"], "default": "normal"},
        "timeout_ms": {"title": "普通读写轮询超时 (ms)", "type": "integer", "minimum": 1, "maximum": 60000, "default": 5000},
    },
    "adc_config": {
        "vref_v": {"title": "参考电压 (V)", "type": "number", "minimum": 0.1, "maximum": 3.6, "default": 3.3},
        "divider_ratio": {"title": "分压系数 (输入 / 采样)", "type": "number", "minimum": 1, "maximum": 100, "default": 11.0},
        "period_ms": {"title": "采样周期 (ms)", "type": "integer", "minimum": 1, "maximum": 50, "default": 10},
    },
}
REQUIRED_PERIPHERAL_FIELDS = (
    *ONBOARD_BOOL_FIELDS,
    "remote",
    "referee",
    "vtm",
    "supercap",
    "board_transport",
)
ALL_PERIPHERAL_FIELDS = (
    *ONBOARD_BOOL_FIELDS,
    *ONBOARD_GROUPS,
    *ONBOARD_SETTINGS,
    "ws2812_rgb",
    "usb",
    "referee_protocol",
    "remote",
    "referee",
    "vtm",
    "supercap",
    "board_transport",
    "can_extended",
)
REQUIRED_TOP_LEVEL_KEYS = ("apps", "peripherals", "motors")
TOP_LEVEL_KEYS = ("params", "control", "input_policy", "apps", "peripherals", "motors", "motor_bindings", "motor_drivers")
DEFAULT_INPUT_POLICY = "User_File/Application/Input/Core/default_input_policy.cpp"
INPUT_POLICY_DIR = Path("User_File/Application/Input/Policy")
INPUT_POLICY_PATTERN = rf"^{INPUT_POLICY_DIR.as_posix()}/[A-Za-z0-9][A-Za-z0-9_-]*\.cpp$"
CONTROL_DIR = Path("User_File/Task/Control")
CONTROL_SOURCE_PATTERN = rf"^{CONTROL_DIR.as_posix()}/[A-Za-z0-9][A-Za-z0-9_-]*\.cpp$"
TRANSPORT_KEYS = ("bus", "send", "receive", "fd")


@dataclass(frozen=True)
class ModuleDiagnostic:
    severity: str  # "error" | "warning" | "note"
    location: str
    message: str


@dataclass(frozen=True)
class UsbPortSpec:
    id: str
    role: str  # "erictool" | "raw_cdc" | "uart_bridge"
    label: str
    uart: str | None = None
    ctrl_intf: int = 0
    out_ep: int = 0x01
    in_ep: int = 0x81
    int_in_ep: int = 0x82


@dataclass(frozen=True)
class UsbResolvedConfig:
    stack: str = "none"
    vid: int = USB_DEFAULT_VID
    pid: int = 0x5740
    manufacturer: str = USB_DEFAULT_MANUFACTURER
    product: str = USB_DEFAULT_PRODUCT
    ports: tuple[UsbPortSpec, ...] = ()
    in_eps_used: int = 0
    out_eps_used: int = 0
    fifo_words_used: int = 0
    erictool_port: int | None = None
    explicit: bool = False


@dataclass(frozen=True)
class MotorSpec:
    name: str
    driver: str
    bus: str
    can_id: int
    feedback_id: int = 0
    dji_model: str = "M3508"
    dji_control_mode: str = "CURRENT"
    dm_mode: str = "MIT"
    lk_mode: str = "SINGLE"
    robstride_model: str = "EL05"


# Driver -> required manifest mode. RobStride prepares MOTION at runtime.
MOTOR_CAPABILITIES = {"mit": {"DMMotor": "MIT", "RobStrideMotor": None}}


@dataclass(frozen=True)
class MotorRequirement:
    motor_name: str
    driver: str | None = None
    models: tuple[str, ...] = ()
    control_mode: str | None = None
    capabilities: tuple[str, ...] = ()


@dataclass(frozen=True)
class AppControl:
    header: str
    init: str
    update: str
    period_ms: int
    phase: str = "application"


GIMBAL_CAPABILITY = "Gimbal.v1"
CHASSIS_CAPABILITY = "Chassis.v1"
SHOOT_CAPABILITY = "Shoot.v1"
# Insertion order is the fixed order of the three slots in Control_Task.
APP_ROLES = {"Gimbal": GIMBAL_CAPABILITY, "Chassis": CHASSIS_CAPABILITY, "Shoot": SHOOT_CAPABILITY}


@dataclass(frozen=True)
class AppSpec:
    name: str
    description: str
    required_apps: tuple[str, ...] = ()
    auto_deps: tuple[str, ...] = ()
    required_peripherals: tuple[str, ...] = ()
    required_motors: tuple[MotorRequirement, ...] = ()
    dji_tx_groups: tuple[tuple[str, tuple[str, ...]], ...] = ()
    sources: tuple[str, ...] = ()
    local_publishes: tuple[str, ...] = ()
    score_file: str | None = None
    control: AppControl | None = None
    provides: tuple[str, ...] = ()
    required_capabilities: tuple[str, ...] = ()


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
    tx_mode: str  # "direct" | "topic" | "a2"
    local_topic_key: str
    send_requires_app: str | None = None
    send_auto_dep: str | None = None
    command_for: str | None = None
    a2_sender: str | None = None
    receive_auto_dep: str | None = None
    receive_requires_app: str | None = None
    wire_bytes: int = 8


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
        description="VESC 电调驱动（自动开启对应总线扩展帧）",
    ),
    "RobStrideMotor": DriverSpec(
        name="RobStrideMotor",
        macro="H7_HAS_ROBSTRIDE_MOTOR",
        source="User_File/Device/Peripheral/Motor/RobStride/robstride_motor.cpp",
        header="robstride_motor.h",
        service_class="Class_RobStride_Motor",
        description="RobStride 电机驱动（自动开启对应总线扩展帧）",
    ),
}

# Centralized registry of cross-board CAN messages (keep in sync with transport_registry.h).
TRANSPORT_MESSAGES: dict[str, TransportMessageSpec] = {
    "A2Keyboard": TransportMessageSpec(
        "A2Keyboard", "Keyboard", 0x102, "键鼠许可与按键", "a2", "Keyboard",
        a2_sender="gimbal", wire_bytes=16, send_requires_app="KeyboardInput", receive_requires_app="Chassis",
        receive_auto_dep="RobotCmd",
    ),
    "A2GimbalUi": TransportMessageSpec(
        "A2GimbalUi", "GimbalUi", 0x104, "云台诊断", "a2", "Diagnostics",
        a2_sender="gimbal", wire_bytes=24, send_requires_app="Diagnostics", receive_requires_app="Diagnostics",
    ),
    "A2RemoteChannels": TransportMessageSpec(
        "A2RemoteChannels", "RemoteChannels", 0x140, "WFLY 遥控通道", "a2", "Remote",
        a2_sender="chassis", wire_bytes=48, send_auto_dep="RobotCmd", receive_auto_dep="RobotCmd",
    ),
    "A2ChassisFeedback": TransportMessageSpec(
        "A2ChassisFeedback", "Feedback", 0x141, "Chassis_Feedback_Topic", "a2", "ChassisFeedback",
        a2_sender="chassis", wire_bytes=24, send_requires_app="Chassis",
    ),
    "ChassisCmd": TransportMessageSpec(
        name="ChassisCmd",
        cpp_type="ChassisCmd",
        can_id=0x141,
        topic="Chassis_Command_Topic",
        tx_mode="direct",
        local_topic_key="ChassisCmd",
        send_requires_app=None,
        send_auto_dep="RobotCmd",
        command_for="Chassis",
    ),
    "ChassisFeedback": TransportMessageSpec(
        name="ChassisFeedback",
        cpp_type="ChassisFeedback",
        can_id=0x222,
        topic="Chassis_Feedback_Topic",
        tx_mode="topic",
        local_topic_key="ChassisFeedback",
        send_requires_app="Chassis",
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
    "SuperCap": ("User_File/Device/Peripheral/SuperCap/super_cap.cpp",),
    "TransportProtocol": ("User_File/System/Transport/transport_protocol.cpp",),
    "SentinelLink": ("User_File/System/Transport/sentinel_link.cpp",),
    "UsbDevice": ("User_File/Task/TransportTask.cpp",),
    "UsbTelemetry": (
        "User_File/Device/Peripheral/EricTool/dvc_erictool.cpp",
        "User_File/Task/TransportTask.cpp",
    ),
    "UsbBridge": ("User_File/Middleware/BSP/USB/bsp_usb_bridge.cpp",),
    "Buzzer": ("User_File/Device/Onboard/Buzzer/bsp_buzzer.cpp",),
    "StorageTask": ("User_File/Task/StorageTask.cpp",),
    "Tim1msTask": ("User_File/Task/TIM_1ms_Task.cpp",),
}

# Mapping from config-param YAML section name (qyg.py) to manifest app name.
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
    control_source: str | None = None
    input_policy: str | None = None
    manual_apps: list[str] = field(default_factory=list)
    custom_apps: dict[str, AppControl] = field(default_factory=dict)
    providers: dict[str, str] = field(default_factory=dict)
    auto_apps: list[str] = field(default_factory=list)
    manual_drivers: list[str] = field(default_factory=list)
    auto_drivers: list[str] = field(default_factory=list)
    auto_deps: list[str] = field(default_factory=list)
    peripherals: dict[str, object] = field(default_factory=dict)
    motors: dict[str, MotorSpec] = field(default_factory=dict)
    motor_bindings: dict[str, str] = field(default_factory=dict)
    app_motors: dict[str, str] = field(default_factory=dict)
    can_extended_effective: dict[str, bool] = field(default_factory=lambda: {b: False for b in VALID_CAN_BUSES})
    transport_enabled: bool = False
    transport_bus: str | None = None
    transport_fd: bool = False
    transport_send: list[str] = field(default_factory=list)
    transport_receive: list[str] = field(default_factory=list)
    supercap_bus: str | None = None
    usb: UsbResolvedConfig = field(default_factory=UsbResolvedConfig)
    sources: list[str] = field(default_factory=list)
    defines: dict[str, int] = field(default_factory=dict)
    diagnostics: list[ModuleDiagnostic] = field(default_factory=list)

    @property
    def active_apps(self) -> set[str]:
        return set(self.manual_apps) | set(self.auto_apps)

    # Back-compat properties for existing CLI / tests
    @property
    def manual_features(self) -> list[str]:
        return self.manual_apps

    @property
    def auto_features(self) -> list[str]:
        return self.auto_apps

    @property
    def active_features(self) -> set[str]:
        return self.active_apps

    @property
    def transport_sizes(self) -> dict[str, int]:
        return {field: max((TRANSPORT_MESSAGES[m].wire_bytes for m in names), default=8)
                for field, names in (("RxFifo0ElmtSize", self.transport_receive), ("TxElmtSize", self.transport_send))}

    @property
    def active_drivers(self) -> set[str]:
        return set(self.auto_drivers) | set(self.manual_drivers)

    @property
    def has_errors(self) -> bool:
        return any(d.severity == "error" for d in self.diagnostics)

    def raise_for_errors(self) -> None:
        if self.has_errors:
            raise ValueError(
                "\n".join(
                    f"{d.location}: error: {d.message}"
                    for d in self.diagnostics
                    if d.severity == "error"
                )
            )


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


def default_peripherals() -> dict[str, object]:
    return {
        "imu": False,
        "flash": False,
        "adc": True,
        "power": True,
        "indicators": False,
        "usb_debug": False,
        "referee_protocol": 2026,
        "remote": None,
        "referee": None,
        "vtm": None,
        "supercap": None,
        "board_transport": None,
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


def _is_strict_int(val: object) -> bool:
    return isinstance(val, int) and not isinstance(val, bool)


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


APP_DIR = Path("User_File/Application")
BUILTIN_APP_DIR = APP_DIR / "Builtin"
CUSTOM_APP_DIR = APP_DIR / "Custom"
# Existing task integrations keep their fixed lifecycle and original Schema order.
TASK_APPS = ("Gimbal", "Chassis", "Shoot", "ClientUI", "KeyboardInput", "Diagnostics", "BuzzerMusic", "RobotCmd", "BlackBox")
COPYABLE_APPS = tuple(APP_ROLES)
CUSTOM_APP_PERIPHERALS = (*ONBOARD_BOOL_FIELDS, "remote", "referee", "vtm", "supercap", "board_transport")


def _valid_identifier(name: object) -> bool:
    return (isinstance(name, str) and VALID_MOTOR_NAME_RE.fullmatch(name) is not None
            and name not in CPP_RESERVED_NAMES and "__" not in name)


def _check_app_name(name: str, existing) -> None:
    if not _valid_identifier(name) or name.endswith("_"):
        raise ValueError(f"无效的应用名称: {name!r}")
    if name.lower() in {key.lower() for key in ("Input", *MOTOR_DRIVERS, *AUTO_DEPENDENCIES, *existing)}:
        raise ValueError(f"应用名称与已有模块冲突: {name}")


def app_registry(root: Path) -> dict[str, AppSpec]:
    """Discover names for the CLI, Schema and IDE. Validate selected descriptors separately."""
    apps = APP_MODULES.copy()
    if (root / CUSTOM_APP_DIR).is_symlink():
        raise ValueError(f"{CUSTOM_APP_DIR} 不能使用符号链接")
    for path in sorted((root / CUSTOM_APP_DIR).glob("*/module.yaml")):
        if not path.is_file():
            continue
        name = path.parent.name
        _check_app_name(name, apps)
        apps[name] = AppSpec(name, f"自定义应用 {name}")
    return apps


def read_config_header(header: Path) -> str:
    return re.sub(r"//[^\n]*|/\*.*?\*/", " ", header.read_text(encoding="utf-8"), flags=re.S)


def module_dir(name: str) -> Path:
    return (BUILTIN_APP_DIR if name in APP_MODULES else CUSTOM_APP_DIR) / name


def custom_param_apps(root: Path) -> dict[str, str]:
    """Parameter sections are project-wide, including temporarily disabled apps."""
    result = {}
    for name in app_registry(root):
        if name in TASK_APPS:
            continue
        directory = root / module_dir(name)
        header = directory / f"{name}_Config.hpp"
        if (directory.is_symlink() or (directory / "module.yaml").is_symlink()
                or not header.is_file() or header.resolve() != root.resolve() / module_dir(name) / header.name):
            continue
        # The generated include opts in. A legacy app may already use the same struct name.
        section = f"custom_{name.lower()}"
        if re.search(rf'^\s*#\s*include\s*"{section}_config_values\.hpp"', read_config_header(header), re.M):
            result[section] = name
    return result


APP_TEMPLATES = {
    "input": "输入适配（RobotCmd 仲裁前）",
    GIMBAL_CAPABILITY: "云台实现（默认未就绪）",
    CHASSIS_CAPABILITY: "底盘实现（默认未就绪）",
    SHOOT_CAPABILITY: "发射实现（默认未就绪）",
}


def create_app(root: Path, name: str, template: str | None = None) -> Path:
    if template is not None and template not in APP_TEMPLATES:
        raise ValueError(f"未知应用模板 {template}，可选: {', '.join(APP_TEMPLATES)}")
    _check_app_name(name, app_registry(root))
    directory = root / CUSTOM_APP_DIR / name
    if directory.exists():
        raise ValueError(f"应用目录已存在: {directory}")
    directory.mkdir(parents=True)
    provides = f"provides: [{template}]\n" if template in APP_ROLES.values() else ""
    phase = "  phase: input\n" if template == "input" else ""
    (directory / "module.yaml").write_text(
        f'name: "{name}"\nsources: [{name}.cpp]\n{provides}requires:\n  peripherals: []\n  motors: []\n'
        f"control:\n{phase}  init: {name}_Init\n  update: {name}_Update\n  period_ms: 1\n", encoding="utf-8")
    (directory / f"{name}.hpp").write_text(
        f"#pragma once\n\nbool {name}_Init();\nvoid {name}_Update();\n", encoding="utf-8")
    (directory / f"{name}_Config.hpp").write_text(
        f"#pragma once\n#include <cstdint>\n\nstruct Struct_{name}_Config\n{{\n"
        "    // 添加带默认值的字段后运行 qyg sync，例如下面一行。\n"
        "    // float gain = 1.0f;\n};\n\n"
        f'#include "custom_{name.lower()}_config_values.hpp"\n'
        f"inline constexpr auto k{name}Config = Make_{name}_Config();\n", encoding="utf-8")
    source = f'#include "{name}.hpp"\n#include "{name}_Config.hpp"\n'
    if template == GIMBAL_CAPABILITY:
        source += (
            '#include "Interfaces/GimbalStatus.hpp"\n\n'
            '// 实现设备初始化和反馈发布前，保持初始化失败与未就绪状态。\n'
            'Enum_Gimbal_Status Gimbal_GetStatus()\n{\n    return Gimbal_Status_CONFIG_ERROR;\n}\n'
        )
    initial = "false" if provides else "true"
    source += f"\nbool {name}_Init()\n{{\n    return {initial};\n}}\n\nvoid {name}_Update()\n{{\n}}\n"
    (directory / f"{name}.cpp").write_text(source, encoding="utf-8")
    sync_manifest_schema(root)
    return directory


def load_custom_app(root: Path, name: str, diags: list[ModuleDiagnostic]) -> AppSpec | None:
    return _load_app(root, CUSTOM_APP_DIR / name, name, diags)


def _load_app(root: Path, relative: Path, name: str, diags: list[ModuleDiagnostic], *,
              task_app: bool = False) -> AppSpec | None:
    path = root / relative / "module.yaml"
    if task_app:
        relative = APP_DIR / ("Input/Keyboard" if name == "KeyboardInput" else name)
    directory = root / relative
    rel = _rel_posix(path, root)
    before = len(diags)

    def error(message: str) -> None:
        diags.append(ModuleDiagnostic("error", rel, message))

    if directory.resolve() != root.resolve() / relative or path.resolve() != root.resolve() / path.relative_to(root):
        error("应用目录与 module.yaml 不能使用符号链接")
        return None
    data, errors = _parse_yaml_strict(path.read_text(encoding="utf-8"), rel)
    diags.extend(errors)
    if data is None:
        return None

    def check_keys(obj, prefix, keys):
        if not isinstance(obj, dict):
            error(f"{prefix} 必须为映射")
            return {}
        for key in obj.keys() - keys:
            error(f"未知字段 {prefix}{key}")
        return obj

    keys = {"name", "description", "sources", "provides", "requires", "dji_tx_groups"}
    check_keys(data, "", keys | ({"auto_deps", "local_publishes", "score_file"}
                                 if task_app else {"header", "control"}))
    label = "内置应用" if relative.parent == BUILTIN_APP_DIR or task_app else "自定义应用"
    description = data.get("description", f"{label} {name}")
    if not isinstance(description, str) or not description.strip():
        error("description 必须为非空字符串")
    if data.get("name") != name:
        error(f"name 必须与应用目录名 {name} 一致")
    header = data.get("header", f"{name}.hpp")
    sources = _validate_string_list(data.get("sources"), "sources", rel, diags)
    if not sources:
        error("sources 至少需要一个源文件")

    def check_file(key, filename, suffixes):
        if (not isinstance(filename, str)
                or not re.fullmatch(r"(?:[A-Za-z0-9_-]+/)*[A-Za-z0-9_-]+\.[a-z]+", filename)
                or Path(filename).suffix not in suffixes
                or not (directory / filename).is_file()
                or not (directory / filename).resolve().is_relative_to(directory.resolve())):
            error(f"{key} 必须指向应用目录内的有效文件: {filename!r}")

    if not task_app:
        check_file("header", header, (".hpp", ".h"))
    for src in sources:
        check_file("sources", src, (".cpp", ".c"))
    req = check_keys(data.get("requires", {}), "requires.",
                     {"motors", "motor_constraints", "peripherals", "capabilities"})
    provides = _validate_string_list(data.get("provides", []), "provides", rel, diags, set(APP_ROLES.values()))
    needs = _validate_string_list(req.get("capabilities", []), "requires.capabilities", rel, diags,
                                  set(APP_ROLES.values()))
    if set(needs).intersection(provides):
        error("应用不能依赖自身提供的功能")
    peripherals = _validate_string_list(
        req.get("peripherals", []), "requires.peripherals", rel, diags,
        set(CUSTOM_APP_PERIPHERALS))
    motors = _validate_string_list(req.get("motors", []), "requires.motors", rel, diags)
    constraints = check_keys(req.get("motor_constraints", {}), "requires.motor_constraints.", set(motors))
    requirements = []
    for motor in motors:
        prefix = f"requires.motor_constraints.{motor}."
        if not _valid_identifier(motor):
            error(f"requires.motors 电机角色名称无效: {motor!r}")
        rule = check_keys(constraints.get(motor, {}), prefix, {"driver", "models", "control_mode", "capabilities"})
        capabilities = _validate_string_list(rule.get("capabilities", []), prefix + "capabilities",
                                             rel, diags, set(MOTOR_CAPABILITIES))
        driver = rule.get("driver")
        if "driver" in rule or (motor in constraints and not capabilities):
            if not isinstance(driver, str) or driver not in MOTOR_DRIVERS:
                error(f"{prefix}driver 无效: {driver!r}")
        models = _validate_string_list(rule.get("models", []), prefix + "models", rel, diags, set(VALID_DJI_MODELS))
        if models and driver != "DJIMotor":
            error(f"{prefix}models 仅适用于 DJIMotor")
        mode = rule.get("control_mode")
        modes = VALID_DM_MODES if driver == "DMMotor" else ()
        if driver == "DJIMotor":
            modes = VALID_DJI_CONTROL_MODES
        if "control_mode" in rule and mode not in modes:
            error(f"{prefix}control_mode 与 {driver} 不匹配: {mode!r}")
        requirements.append(MotorRequirement(motor, driver, tuple(models), mode, tuple(capabilities)))
    groups = data.get("dji_tx_groups", {})
    if not isinstance(groups, dict):
        error("dji_tx_groups 必须为映射")
        groups = {}
    tx_groups = []
    for label, members in groups.items():
        if not isinstance(label, str) or not label.strip():
            error("dji_tx_groups 的组名必须为非空字符串")
            continue
        names = _validate_string_list(members, f"dji_tx_groups.{label}", rel, diags, set(motors))
        if not names:
            error(f"dji_tx_groups.{label} 不能为空")
        tx_groups.append((label, tuple(names)))
    score = data.get("score_file")
    if score is not None:
        check_file("score_file", score, (".hpp", ".h"))
    auto_deps = _validate_string_list(data.get("auto_deps", []), "auto_deps", rel, diags,
                                      set(AUTO_DEPENDENCIES) | set(TASK_APPS))
    publishes = _validate_string_list(data.get("local_publishes", []), "local_publishes", rel, diags)
    control = check_keys(data.get("control", {}), "control.", {"init", "update", "period_ms", "phase"})
    phase = control.get("phase", "application")
    if phase not in ("application", "input"):
        error("control.phase 必须为 application 或 input")
    init = control.get("init", f"{name}_Init")
    update = control.get("update", f"{name}_Update")
    for key, value in (("init", init), ("update", update)):
        if not _valid_identifier(value):
            error(f"control.{key} 必须是合法函数名")
    period = control.get("period_ms", 1)
    if not _is_strict_int(period) or not 1 <= period <= 65535:
        error("control.period_ms 必须是 1～65535 的整数")
    if len(provides) > 1:
        error("一个应用只能提供一个机构实现")
    if provides and (period != 1 or phase != "application"):
        error(f"{provides[0]} 需要 application 阶段和 1 ms 周期")
    if provides and not task_app:
        auto_deps = [] if provides[0] == CHASSIS_CAPABILITY else ["RobotCmd"]
        publishes = [provides[0].partition(".")[0] + "Feedback"]
    if len(diags) != before:
        return None
    return AppSpec(
        name, description, required_peripherals=tuple(peripherals),
        dji_tx_groups=tuple(tx_groups),
        score_file=(relative / score).as_posix() if score else None,
        required_motors=tuple(requirements),
        provides=tuple(provides), required_capabilities=tuple(needs),
        auto_deps=tuple(auto_deps), local_publishes=tuple(publishes),
        sources=tuple((relative / src).as_posix() for src in sources),
        control=None if task_app else AppControl(
            (relative.relative_to(APP_DIR) / header).as_posix(), init, update, period, phase),
    )


def _builtin_apps(root: Path) -> dict[str, AppSpec]:
    paths = {name: BUILTIN_APP_DIR / name for name in TASK_APPS}
    if (root / BUILTIN_APP_DIR).is_symlink():
        raise ValueError(f"{BUILTIN_APP_DIR} 不能使用符号链接")
    for path in sorted((root / BUILTIN_APP_DIR).glob("*/module.yaml")):
        if path.parent.name not in paths:
            _check_app_name(path.parent.name, paths)
            paths[path.parent.name] = path.parent.relative_to(root)
    apps = {}
    for name, directory in paths.items():
        errors = []
        spec = _load_app(root, directory, name, errors, task_app=name in TASK_APPS)
        if not spec:
            raise ValueError("\n".join(f"{d.location}: {d.message}" for d in errors))
        apps[name] = spec
    return apps


APP_MODULES = _builtin_apps(Path(__file__).resolve().parents[2])
FEATURE_MODULES = APP_MODULES


def _onboard_settings(name: str, raw: object, path: str, diags: list[ModuleDiagnostic]) -> dict:
    fields = ONBOARD_SETTINGS[name]
    settings = {key: spec["default"] for key, spec in fields.items()}
    if not isinstance(raw, dict):
        diags.append(ModuleDiagnostic("error", path, f"peripherals.{name} 期望映射对象"))
        return settings
    for key, value in raw.items():
        label = f"peripherals.{name}.{key}"
        if key not in fields:
            diags.append(ModuleDiagnostic("error", path, f"{label} 未知参数"))
            continue
        spec = fields[key]
        kind = spec["type"]
        if kind == "array":
            channels = _validate_string_list(value, label, path, diags, set(spec["items"]["enum"]))
            if channels:
                settings[key] = channels
            elif value == []:
                diags.append(ModuleDiagnostic("error", path, f"{label} 至少需要一个通道"))
            continue
        if kind == "boolean":
            valid = isinstance(value, bool)
            expected = "true / false"
        elif "enum" in spec:
            valid = type(value) is type(spec["default"]) and value in spec["enum"]
            expected = str(spec["enum"])
        else:
            valid = _is_strict_int(value) or (kind == "number" and isinstance(value, float))
            valid = valid and spec["minimum"] <= value <= spec["maximum"]
            expected = f"{spec['minimum']}～{spec['maximum']} " + ("整数" if kind == "integer" else "数值")
        if valid:
            settings[key] = value
        else:
            diags.append(ModuleDiagnostic("error", path, f"{label} 期望 {expected}"))
    return settings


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


def _dji_protocol_ids(model: str, control_mode: str, can_id: int) -> tuple[int, int, int]:
    """Return (rx_id, tx_id, slot) matching dji_motor.cpp DJI_Motor_Resolve_Protocol."""
    slot = (can_id - 1) % 4
    if model == "GM6020":
        rx_id = 0x204 + can_id
        if control_mode == "VOLTAGE":
            tx_id = 0x1FF if can_id <= 4 else 0x2FF
        else:
            tx_id = 0x1FE if can_id <= 4 else 0x2FE
    else:
        rx_id = 0x200 + can_id
        tx_id = 0x200 if can_id <= 4 else 0x1FF
    return rx_id, tx_id, slot


def _c_string_literal(text: str) -> str:
    escaped = text.replace("\\", "\\\\").replace('"', '\\"')
    return f'"{escaped}"'


def _parse_usb_config(
    raw_usb: object,
    usb_debug: bool,
    rel_path: str,
    diags: list[ModuleDiagnostic],
) -> UsbResolvedConfig:
    def _build_ports(raw_list: list[dict[str, object]]) -> tuple[UsbPortSpec, ...]:
        specs: list[UsbPortSpec] = []
        for idx, item in enumerate(raw_list):
            port_id = str(item["id"])
            role = str(item["role"])
            label = str(item.get("label") or f"{port_id} CDC")
            uart = str(item["uart"]) if isinstance(item.get("uart"), str) and item.get("uart") else None
            specs.append(
                UsbPortSpec(
                    id=port_id,
                    role=role,
                    label=label,
                    uart=uart,
                    ctrl_intf=idx * 2,
                    out_ep=0x01 + idx * 2,
                    in_ep=0x81 + idx * 2,
                    int_in_ep=0x82 + idx * 2,
                )
            )
        return tuple(specs)

    def _finalize(
        stack: str,
        vid: int,
        pid: int,
        manufacturer: str,
        product: str,
        ports: tuple[UsbPortSpec, ...],
        explicit: bool,
    ) -> UsbResolvedConfig:
        n = len(ports)
        in_eps = n * 2 if stack != "none" else 0
        out_eps = n if stack != "none" else 0
        fifo_words = (
            USB_DWC2_RX_FIFO_WORDS
            + USB_DWC2_EP0_TX_FIFO_WORDS
            + n * (USB_DWC2_BULK_IN_FIFO_WORDS + USB_DWC2_INT_IN_FIFO_WORDS)
            if stack != "none" and n > 0
            else 0
        )
        erictool_port = next((i for i, p in enumerate(ports) if p.role == "erictool"), None)
        return UsbResolvedConfig(
            stack=stack,
            vid=vid,
            pid=pid,
            manufacturer=manufacturer,
            product=product,
            ports=ports,
            in_eps_used=in_eps,
            out_eps_used=out_eps,
            fifo_words_used=fifo_words,
            erictool_port=erictool_port,
            explicit=explicit,
        )

    if raw_usb is None:
        if usb_debug:
            ports = _build_ports([{"id": "erictool", "role": "erictool", "label": "EricTool CDC"}])
            return _finalize("st_usb", USB_DEFAULT_VID, 0x5740, USB_DEFAULT_MANUFACTURER, USB_DEFAULT_PRODUCT, ports, False)
        return _finalize("none", USB_DEFAULT_VID, 0x5740, USB_DEFAULT_MANUFACTURER, USB_DEFAULT_PRODUCT, (), False)

    if not isinstance(raw_usb, dict):
        diags.append(ModuleDiagnostic("error", rel_path, "peripherals.usb 类型错误，期望映射对象或 null"))
        return _finalize("none", USB_DEFAULT_VID, 0x5740, USB_DEFAULT_MANUFACTURER, USB_DEFAULT_PRODUCT, (), True)

    allowed_keys = {"stack", "vid", "pid", "manufacturer", "product", "ports"}
    for key in raw_usb:
        if key not in allowed_keys:
            diags.append(ModuleDiagnostic("error", rel_path, f"peripherals.usb 包含未知键: {key}"))

    raw_stack = raw_usb.get("stack")
    if not isinstance(raw_stack, str) or raw_stack not in VALID_USB_STACKS:
        diags.append(
            ModuleDiagnostic(
                "error",
                rel_path,
                f"peripherals.usb.stack 必填且须为 {', '.join(VALID_USB_STACKS)}，当前为 {raw_stack!r}",
            )
        )
        stack = "none"
    else:
        stack = raw_stack

    vid = raw_usb.get("vid", USB_DEFAULT_VID)
    if not _is_strict_int(vid) or not (1 <= vid <= 0xFFFF):
        diags.append(ModuleDiagnostic("error", rel_path, "peripherals.usb.vid 期望 0x0001～0xFFFF 整数"))
        vid = USB_DEFAULT_VID
    pid = raw_usb.get("pid", USB_DEFAULT_PID_BY_STACK[stack])
    if not _is_strict_int(pid) or not (1 <= pid <= 0xFFFF):
        diags.append(ModuleDiagnostic("error", rel_path, "peripherals.usb.pid 期望 0x0001～0xFFFF 整数"))
        pid = USB_DEFAULT_PID_BY_STACK[stack]

    manufacturer = raw_usb.get("manufacturer", USB_DEFAULT_MANUFACTURER)
    if not isinstance(manufacturer, str) or not (1 <= len(manufacturer) <= 32) or not USB_ASCII_RE.fullmatch(manufacturer):
        diags.append(ModuleDiagnostic("error", rel_path, "peripherals.usb.manufacturer 期望 1～32 字节可见 ASCII 字符串"))
        manufacturer = USB_DEFAULT_MANUFACTURER

    product = raw_usb.get("product", USB_DEFAULT_PRODUCT)
    if not isinstance(product, str) or not (1 <= len(product) <= 32) or not USB_ASCII_RE.fullmatch(product):
        diags.append(ModuleDiagnostic("error", rel_path, "peripherals.usb.product 期望 1～32 字节可见 ASCII 字符串"))
        product = USB_DEFAULT_PRODUCT

    ports_provided = "ports" in raw_usb and raw_usb["ports"] is not None
    raw_ports = raw_usb.get("ports")
    parsed_port_dicts: list[dict[str, object]] = []
    seen_ids: set[str] = set()
    if raw_ports is None:
        if stack != "none" and usb_debug:
            parsed_port_dicts = [{"id": "erictool", "role": "erictool", "label": "EricTool CDC"}]
    elif not isinstance(raw_ports, list):
        diags.append(ModuleDiagnostic("error", rel_path, "peripherals.usb.ports 类型错误，期望端口列表"))
    else:
        for idx, item in enumerate(raw_ports):
            prefix = f"peripherals.usb.ports[{idx}]"
            if not isinstance(item, dict):
                diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} 类型错误，期望映射对象"))
                continue
            for k in item:
                if k not in ("id", "role", "label", "uart"):
                    diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} 包含未知键: {k}"))
            port_id = item.get("id")
            if not isinstance(port_id, str) or not USB_PORT_ID_RE.fullmatch(port_id):
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.id 必填且须匹配 ^[a-z][a-z0-9_]{{0,23}}$: {port_id!r}",
                    )
                )
                continue
            if port_id in seen_ids:
                diags.append(ModuleDiagnostic("error", rel_path, f"peripherals.usb.ports 端口 id 重复: {port_id}"))
                continue
            seen_ids.add(port_id)

            role = item.get("role")
            if not isinstance(role, str) or role not in VALID_USB_PORT_ROLES:
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.role 必填且须为 {', '.join(VALID_USB_PORT_ROLES)}，当前为 {role!r}",
                    )
                )
                continue

            label = item.get("label")
            if label is not None:
                if not isinstance(label, str) or not (1 <= len(label) <= 40) or not USB_ASCII_RE.fullmatch(label):
                    diags.append(ModuleDiagnostic("error", rel_path, f"{prefix}.label 期望 1～40 字节可见 ASCII 字符串"))
                    label = None

            uart = item.get("uart")
            if role == "uart_bridge":
                if not isinstance(uart, str) or not uart:
                    diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} (role=uart_bridge) 必须指定 uart"))
                    uart = None
            elif uart is not None:
                diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} (role={role}) 不应配置 uart"))
                uart = None

            parsed_port_dicts.append(
                {
                    "id": port_id,
                    "role": role,
                    "label": label or f"{port_id} CDC",
                    "uart": uart,
                }
            )

    ports = _build_ports(parsed_port_dicts)
    max_ports = USB_MAX_PORTS_BY_STACK[stack]
    if stack == "none":
        if ports:
            diags.append(ModuleDiagnostic("error", rel_path, "peripherals.usb.stack 为 none 时不能配置 USB 端口"))
        if usb_debug:
            diags.append(ModuleDiagnostic("error", rel_path, "peripherals.usb.stack 为 none 时不能启用 peripherals.usb_debug"))
    else:
        if len(ports) == 0:
            diags.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"peripherals.usb.stack={stack} 至少需要配置 1 个端口（或将 stack 设为 none）",
                )
            )
        elif len(ports) > max_ports:
            hint = "多路端口请切换至 cherryusb" if stack == "st_usb" else f"受 STM32H723 8 个 IN 端点上限约束，最多 {max_ports} 路"
            diags.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"peripherals.usb.stack={stack} 最多支持 {max_ports} 个 CDC 端口，当前为 {len(ports)}（{hint}）",
                )
            )

        erictool_ports = [p for p in ports if p.role == "erictool"]
        if len(erictool_ports) > 1:
            diags.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"peripherals.usb.ports 最多允许 1 个 erictool 端口，当前有 {len(erictool_ports)} 个",
                )
            )
        if usb_debug and not erictool_ports:
            diags.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    "peripherals.usb_debug 已启用，请在 peripherals.usb.ports 中包含 role: erictool 端口",
                )
            )
        if erictool_ports and not usb_debug and ports_provided:
            diags.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    "peripherals.usb.ports 包含 erictool 端口时，请将 peripherals.usb_debug 设为 true",
                )
            )

    cfg = _finalize(stack, int(vid), int(pid), manufacturer, product, ports, True)
    if cfg.in_eps_used > USB_MAX_IN_EPS or cfg.out_eps_used > USB_MAX_OUT_EPS:
        diags.append(
            ModuleDiagnostic(
                "error",
                rel_path,
                f"USB 端点超出 STM32H723 上限（IN {cfg.in_eps_used}/{USB_MAX_IN_EPS}，OUT {cfg.out_eps_used}/{USB_MAX_OUT_EPS}）",
            )
        )
    if cfg.fifo_words_used > USB_DWC2_FIFO_WORDS_MAX:
        diags.append(
            ModuleDiagnostic(
                "error",
                rel_path,
                f"USB DWC2 FIFO 占用超出上限（{cfg.fifo_words_used}/{USB_DWC2_FIFO_WORDS_MAX} words）",
            )
        )
    return cfg


def _parse_motors(
    raw_motors: object,
    rel_path: str,
    diags: list[ModuleDiagnostic],
) -> dict[str, MotorSpec]:
    if raw_motors is None:
        return {}
    if not isinstance(raw_motors, dict):
        diags.append(ModuleDiagnostic("error", rel_path, "motors 类型错误，期望映射对象"))
        return {}

    motors: dict[str, MotorSpec] = {}
    for motor_name, cfg in raw_motors.items():
        prefix = f"motors.{motor_name}"
        if not VALID_MOTOR_NAME_RE.fullmatch(motor_name) or motor_name in CPP_RESERVED_NAMES:
            diags.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"{prefix} 名称无效（须为合法 C++ 标识符且非保留关键字）",
                )
            )
            continue
        if not isinstance(cfg, dict):
            diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} 类型错误，期望映射对象"))
            continue

        driver = cfg.get("driver")
        if not isinstance(driver, str) or driver not in MOTOR_DRIVERS:
            diags.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"{prefix}.driver 无效: {driver!r}（可选: {', '.join(MOTOR_DRIVERS)}）",
                )
            )
            continue

        bus = cfg.get("bus")
        if not isinstance(bus, str) or bus not in VALID_CAN_BUSES:
            diags.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"{prefix}.bus 无效: {bus!r}（可选: {', '.join(VALID_CAN_BUSES)}）",
                )
            )
            continue

        can_id = cfg.get("id")
        if not _is_strict_int(can_id):
            diags.append(ModuleDiagnostic("error", rel_path, f"{prefix}.id 缺失或不是整数"))
            continue
        assert isinstance(can_id, int)

        if driver == "DMMotor":
            allowed = {"driver", "bus", "id", "feedback_id", "mode"}
            for k in cfg:
                if k not in allowed:
                    diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} 包含未知键: {k}"))
            if not (1 <= can_id <= 255):
                diags.append(ModuleDiagnostic("error", rel_path, f"{prefix}.id 超出达妙电机范围 (1..255): {can_id}"))
                continue
            feedback_id = cfg.get("feedback_id")
            if not _is_strict_int(feedback_id) or not (0 <= feedback_id <= 0x7FF):
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.feedback_id 必填且须为 0..0x7FF 的整数（主控接收 master_id）",
                    )
                )
                continue
            assert isinstance(feedback_id, int)
            dm_mode = cfg.get("mode", "MIT")
            if not isinstance(dm_mode, str) or dm_mode not in VALID_DM_MODES:
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.mode 无效: {dm_mode!r}（可选: {', '.join(VALID_DM_MODES)}）",
                    )
                )
                continue
            motors[motor_name] = MotorSpec(
                name=motor_name,
                driver=driver,
                bus=bus,
                can_id=can_id,
                feedback_id=feedback_id,
                dm_mode=dm_mode,
            )

        elif driver == "DJIMotor":
            allowed = {"driver", "bus", "id", "model", "control_mode"}
            for k in cfg:
                if k not in allowed:
                    diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} 包含未知键: {k}"))
            model = cfg.get("model")
            if not isinstance(model, str) or model not in VALID_DJI_MODELS:
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.model 必填且须为 {', '.join(VALID_DJI_MODELS)}",
                    )
                )
                continue
            control_mode = cfg.get("control_mode", "CURRENT")
            if not isinstance(control_mode, str) or control_mode not in VALID_DJI_CONTROL_MODES:
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.control_mode 无效: {control_mode!r}（可选: {', '.join(VALID_DJI_CONTROL_MODES)}）",
                    )
                )
                continue
            if model != "GM6020" and control_mode != "CURRENT":
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.control_mode={control_mode} 仅允许用于 GM6020（{model} 须为 CURRENT）",
                    )
                )
                continue
            max_id = 7 if model == "GM6020" else 8
            if not (1 <= can_id <= max_id):
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.id 超出 {model} 范围 (1..{max_id}): {can_id}",
                    )
                )
                continue
            motors[motor_name] = MotorSpec(
                name=motor_name,
                driver=driver,
                bus=bus,
                can_id=can_id,
                dji_model=model,
                dji_control_mode=control_mode,
            )

        elif driver == "LKMotor":
            allowed = {"driver", "bus", "id", "mode"}
            for k in cfg:
                if k not in allowed:
                    diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} 包含未知键: {k}"))
            lk_mode = cfg.get("mode", "SINGLE")
            if not isinstance(lk_mode, str) or lk_mode not in VALID_LK_MODES:
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.mode 无效: {lk_mode!r}（可选: {', '.join(VALID_LK_MODES)}）",
                    )
                )
                continue
            max_id = 4 if lk_mode == "BROADCAST" else 32
            if not (1 <= can_id <= max_id):
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.id 超出 LKMotor({lk_mode}) 范围 (1..{max_id}): {can_id}",
                    )
                )
                continue
            motors[motor_name] = MotorSpec(
                name=motor_name,
                driver=driver,
                bus=bus,
                can_id=can_id,
                lk_mode=lk_mode,
            )

        elif driver == "VESCMotor":
            allowed = {"driver", "bus", "id"}
            for k in cfg:
                if k not in allowed:
                    diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} 包含未知键: {k}"))
            if not (0 <= can_id <= 254):
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.id 超出 VESCMotor 范围 (0..254，不允许 255 广播): {can_id}",
                    )
                )
                continue
            motors[motor_name] = MotorSpec(
                name=motor_name,
                driver=driver,
                bus=bus,
                can_id=can_id,
            )

        elif driver == "RobStrideMotor":
            allowed = {"driver", "bus", "id", "model", "host_id"}
            for k in cfg:
                if k not in allowed:
                    diags.append(ModuleDiagnostic("error", rel_path, f"{prefix} 包含未知键: {k}"))
            if not (1 <= can_id <= 253):
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.id 超出 RobStrideMotor 范围 (1..253): {can_id}",
                    )
                )
                continue
            rs_model = cfg.get("model", "EL05")
            if not isinstance(rs_model, str) or rs_model not in VALID_ROBSTRIDE_MODELS:
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.model 无效: {rs_model!r}（可选: {', '.join(VALID_ROBSTRIDE_MODELS)}）",
                    )
                )
                continue
            host_id = cfg.get("host_id", 0xFD)
            if not _is_strict_int(host_id) or not (0 <= host_id <= 253) or host_id == can_id:
                diags.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"{prefix}.host_id 须为 0..253 的整数且与电机 ID 不同: {host_id!r}",
                    )
                )
                continue
            assert isinstance(host_id, int)
            motors[motor_name] = MotorSpec(
                name=motor_name,
                driver=driver,
                bus=bus,
                can_id=can_id,
                feedback_id=host_id,
                robstride_model=rs_model,
            )

    return motors


def _check_can_id_conflicts(
    result: ResolvedManifest,
    rel_path: str,
) -> None:
    """Detect standard RX/TX CAN ID collisions and extended node collisions on each FDCAN bus."""
    # Per bus: std_rx[bus][can_id] = [label, ...]
    std_rx: dict[str, dict[int, list[str]]] = {b: {} for b in VALID_CAN_BUSES}
    # Per bus: std_tx[bus][can_id] = list of (kind, slot_or_none, label)
    # kind: "exclusive" | "dji" | "lk_broadcast"
    std_tx: dict[str, dict[int, list[tuple[str, int | None, str]]]] = {b: {} for b in VALID_CAN_BUSES}
    # Extended node uniqueness: ext_nodes[(bus, driver, can_id)] = [label, ...]
    ext_nodes: dict[tuple[str, str, int], list[str]] = {}

    def _add_rx(bus: str, can_id: int, label: str) -> None:
        if bus in std_rx:
            std_rx[bus].setdefault(can_id, []).append(label)

    def _add_tx(bus: str, can_id: int, kind: str, slot: int | None, label: str) -> None:
        if bus in std_tx:
            std_tx[bus].setdefault(can_id, []).append((kind, slot, label))

    if result.supercap_bus in VALID_CAN_BUSES:
        _add_rx(result.supercap_bus, SUPERCAP_RX_CAN_ID, "peripherals.supercap(RX)")
        _add_tx(result.supercap_bus, SUPERCAP_TX_CAN_ID, "exclusive", None, "peripherals.supercap(TX)")

    if result.transport_enabled and result.transport_bus in VALID_CAN_BUSES:
        for msg_name in result.transport_receive:
            spec = TRANSPORT_MESSAGES[msg_name]
            _add_rx(result.transport_bus, spec.can_id, f"board_transport.receive[{msg_name}]")
        for msg_name in result.transport_send:
            spec = TRANSPORT_MESSAGES[msg_name]
            _add_tx(result.transport_bus, spec.can_id, "exclusive", None, f"board_transport.send[{msg_name}]")

    for motor in result.motors.values():
        label = f"motors.{motor.name}"
        if motor.driver == "DMMotor":
            tx_id = motor.can_id + DM_MODE_ID_OFFSETS[motor.dm_mode]
            _add_tx(motor.bus, tx_id, "exclusive", None, label)
            _add_rx(motor.bus, motor.feedback_id, label)
        elif motor.driver == "DJIMotor":
            rx_id, tx_id, slot = _dji_protocol_ids(motor.dji_model, motor.dji_control_mode, motor.can_id)
            _add_rx(motor.bus, rx_id, f"{label}(DJI {motor.dji_model} id={motor.can_id} RX)")
            _add_tx(motor.bus, tx_id, "dji", slot, f"{label}(DJI {motor.dji_model} id={motor.can_id} slot={slot})")
        elif motor.driver == "LKMotor":
            rx_id = 0x140 + motor.can_id
            _add_rx(motor.bus, rx_id, label)
            if motor.lk_mode == "BROADCAST":
                # 广播电流和启停指令使用不同的共享帧。
                for tx_id in (0x280, 0x288):
                    _add_tx(motor.bus, tx_id, "lk_broadcast", motor.can_id - 1, label)
            else:
                _add_tx(motor.bus, rx_id, "exclusive", None, label)
        elif motor.driver in EXTENDED_FRAME_DRIVERS:
            ext_nodes.setdefault((motor.bus, motor.driver, motor.can_id), []).append(label)

    for bus in VALID_CAN_BUSES:
        for can_id, owners in sorted(std_rx[bus].items()):
            if len(owners) > 1:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"CAN 接收 ID 冲突 ({bus} 标准帧 0x{can_id:03X}): {', '.join(owners)}",
                    )
                )
        for can_id, entries in sorted(std_tx[bus].items()):
            # 同一电机可以复用收发 ID（例如 LK 单机），不同设备不可占用该 ID。
            for rx in std_rx[bus].get(can_id, []):
                for _, _, tx in entries:
                    if rx != tx:
                        result.diagnostics.append(
                            ModuleDiagnostic("error", rel_path, f"CAN 收发 ID 冲突 ({bus} 标准帧 0x{can_id:03X}): {rx}, {tx}")
                        )
            if len(entries) <= 1:
                continue
            kinds = {k for k, _, _ in entries}
            labels = [lbl for _, _, lbl in entries]
            if len(kinds) > 1 or "exclusive" in kinds:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"CAN 发送 ID 冲突 ({bus} 标准帧 0x{can_id:03X}): {', '.join(labels)}",
                    )
                )
            else:
                # Shared frame group (DJI or LK broadcast): check per-slot uniqueness.
                by_slot: dict[int | None, list[str]] = {}
                for _, slot, lbl in entries:
                    by_slot.setdefault(slot, []).append(lbl)
                for slot, slot_owners in sorted(by_slot.items(), key=lambda kv: (-1 if kv[0] is None else kv[0])):
                    if len(slot_owners) > 1:
                        result.diagnostics.append(
                            ModuleDiagnostic(
                                "error",
                                rel_path,
                                f"CAN 共享发送帧槽位冲突 ({bus} 0x{can_id:03X} slot={slot}): {', '.join(slot_owners)}",
                            )
                        )

    for (bus, driver, can_id), owners in sorted(ext_nodes.items()):
        if len(owners) > 1:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"扩展帧电机节点冲突 ({bus} {driver} id={can_id}): {', '.join(owners)}",
                )
            )


def input_policy_source(root: Path, source: object) -> str:
    if not isinstance(source, str) or not re.fullmatch(INPUT_POLICY_PATTERN, source):
        raise ValueError(f"input_policy 必须是 {INPUT_POLICY_DIR}/<名称>.cpp")
    path = root / source
    if not path.is_file() or path.resolve() != root.resolve() / source:
        raise ValueError(f"input_policy 文件不存在或使用了符号链接: {source}")
    return source


def create_input_policy(root: Path, name: str) -> Path:
    path = root / INPUT_POLICY_DIR / f"{name}.cpp"
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name):
        raise ValueError("策略名请使用字母、数字、下划线或短横线，并以字母或数字开头")
    if path.parent.resolve() != root.resolve() / INPUT_POLICY_DIR:
        raise ValueError(f"{INPUT_POLICY_DIR} 不支持符号链接")
    body = (root / DEFAULT_INPUT_POLICY).read_text(encoding="utf-8")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as output:
        output.write(body)
    return path


def control_source(root: Path, raw: object) -> str | None:
    if raw == {"mode": "generated"}:
        return None
    if not isinstance(raw, dict) or raw.get("mode") != "custom" or set(raw) != {"mode", "source"}:
        raise ValueError("control 应指定 mode: generated，或 mode: custom 并提供 source")
    source = raw["source"]
    if not isinstance(source, str) or not re.fullmatch(CONTROL_SOURCE_PATTERN, source):
        raise ValueError(f"control.source 必须是 {CONTROL_DIR}/<名称>.cpp")
    path = root / source
    if not path.is_file() or path.resolve() != root.resolve() / source:
        raise ValueError(f"control.source 文件不存在或使用了符号链接: {source}")
    return source


def resolve_manifest(
    root: Path, name: str | None = None, path_override: Path | None = None, *, draft: str | None = None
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

    raw_data, parse_diags = _parse_yaml_strict(draft if draft is not None else path.read_text(encoding="utf-8"), rel_path)
    result.diagnostics.extend(parse_diags)
    if raw_data is None:
        return result

    for key in raw_data:
        if key not in TOP_LEVEL_KEYS:
            result.diagnostics.append(ModuleDiagnostic("error", rel_path, f"未知顶层键: {key}"))

    if "control" in raw_data:
        try:
            result.control_source = control_source(root, raw_data["control"])
        except ValueError as err:
            result.diagnostics.append(ModuleDiagnostic("error", rel_path, str(err)))

    if "input_policy" in raw_data:
        try:
            result.input_policy = input_policy_source(root, raw_data["input_policy"])
        except ValueError as err:
            result.diagnostics.append(ModuleDiagnostic("error", rel_path, str(err)))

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

    # 1. Apps and optional extra standalone motor drivers
    app_specs = app_registry(root)
    raw_apps = raw_data.get("apps", [])
    manual_apps = _validate_string_list(
        raw_apps,
        "apps",
        rel_path,
        result.diagnostics,
        set(app_specs),
        unknown_label="未知应用模块",
    )
    raw_extra_drivers = raw_data.get("motor_drivers", [])
    manual_drivers = _validate_string_list(
        raw_extra_drivers,
        "motor_drivers",
        rel_path,
        result.diagnostics,
        set(MOTOR_DRIVERS),
        unknown_label="未知电机驱动",
    )
    hooks: set[str] = set()
    for app_name in manual_apps:
        spec = APP_MODULES.get(app_name) or load_custom_app(root, app_name, result.diagnostics)
        if spec and spec.control:
            for hook in (spec.control.init, spec.control.update):
                if hook in hooks:
                    result.diagnostics.append(ModuleDiagnostic("error", rel_path, f"应用 {app_name} 重复使用控制函数 {hook}"))
                hooks.add(hook)
            app_specs[app_name] = spec
            result.custom_apps[app_name] = spec.control
    result.manual_apps = manual_apps
    result.manual_drivers = manual_drivers

    # 2. Peripherals
    raw_periph = raw_data.get("peripherals", {})
    if raw_periph is None:
        raw_periph = {}
    if not isinstance(raw_periph, dict):
        result.diagnostics.append(ModuleDiagnostic("error", rel_path, "peripherals 类型错误，期望映射对象"))
        raw_periph = {}
    for key in raw_periph:
        if key == "can_fd":
            result.diagnostics.append(ModuleDiagnostic(
                "error", rel_path, "请删除 peripherals.can_fd，总线模式已由 CubeMX 管理，板间帧格式使用 peripherals.board_transport.fd"
            ))
        elif key not in ALL_PERIPHERAL_FIELDS:
            result.diagnostics.append(ModuleDiagnostic("error", rel_path, f"peripherals 包含未知键: {key}"))

    periph = default_peripherals()
    for field_name in ONBOARD_BOOL_FIELDS:
        if field_name in raw_periph:
            val = raw_periph[field_name]
            if not isinstance(val, bool):
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, f"peripherals.{field_name} 类型错误，期望 bool")
                )
            else:
                periph[field_name] = val

    for field_name, choices in ONBOARD_GROUPS.items():
        periph[field_name] = _validate_string_list(
            raw_periph.get(field_name, list(choices)), f"peripherals.{field_name}",
            rel_path, result.diagnostics, set(choices),
        )
    for group in ONBOARD_SETTINGS:
        periph[group] = _onboard_settings(group, raw_periph.get(group, {}), rel_path, result.diagnostics)
    rgb = raw_periph.get("ws2812_rgb", [0, 0, 0])
    if not isinstance(rgb, list) or len(rgb) != 3 or not all(_is_strict_int(v) and 0 <= v <= 255 for v in rgb):
        result.diagnostics.append(
            ModuleDiagnostic("error", rel_path, "peripherals.ws2812_rgb 需要三个 0～255 的整数 [R, G, B]")
        )
        rgb = [0, 0, 0]
    periph["ws2812_rgb"] = rgb

    if "referee_protocol" in raw_periph:
        year = raw_periph["referee_protocol"]
        if not _is_strict_int(year) or year not in VALID_REFEREE_PROTOCOLS:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"peripherals.referee_protocol 无效: {year!r}（可选整数 2026、2027）",
                )
            )
        else:
            periph["referee_protocol"] = year

    # peripherals.remote
    remote_uart: str | None = None
    remote_protocol = "sbus"
    if "remote" in raw_periph and raw_periph["remote"] is not None:
        raw_remote = raw_periph["remote"]
        if not isinstance(raw_remote, dict):
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "peripherals.remote 类型错误，期望 {uart, protocol} 映射或 null")
            )
        else:
            for k in raw_remote:
                if k not in ("uart", "protocol"):
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"peripherals.remote 包含未知键: {k}")
                    )
            u = raw_remote.get("uart")
            if not isinstance(u, str) or not u:
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, "peripherals.remote.uart 必填且须为串口名称")
                )
            else:
                remote_uart = u
            p = raw_remote.get("protocol", "sbus")
            if p not in VALID_REMOTE_PROTOCOLS:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"peripherals.remote.protocol 无效: {p!r}（可选: {', '.join(VALID_REMOTE_PROTOCOLS)}）",
                    )
                )
            else:
                remote_protocol = str(p)
            periph["remote"] = {"uart": remote_uart, "protocol": remote_protocol}

    # peripherals.referee
    referee_uart: str | None = None
    if "referee" in raw_periph and raw_periph["referee"] is not None:
        raw_ref = raw_periph["referee"]
        if not isinstance(raw_ref, dict):
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "peripherals.referee 类型错误，期望 {uart} 映射或 null")
            )
        else:
            for k in raw_ref:
                if k not in ("uart",):
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"peripherals.referee 包含未知键: {k}")
                    )
            u = raw_ref.get("uart")
            if not isinstance(u, str) or not u:
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, "peripherals.referee.uart 必填且须为串口名称")
                )
            else:
                referee_uart = u
            periph["referee"] = {"uart": referee_uart}

    # peripherals.vtm
    vtm_uart: str | None = None
    referee_year = int(periph["referee_protocol"])
    allowed_vtm = VTM_TYPES_BY_YEAR[referee_year]
    vtm_type = allowed_vtm[0]
    if "vtm" in raw_periph and raw_periph["vtm"] is not None:
        raw_vtm = raw_periph["vtm"]
        if not isinstance(raw_vtm, dict):
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "peripherals.vtm 类型错误，期望 {uart, type} 映射或 null")
            )
        else:
            for k in raw_vtm:
                if k not in ("uart", "type"):
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"peripherals.vtm 包含未知键: {k}")
                    )
            u = raw_vtm.get("uart")
            if not isinstance(u, str) or not u:
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, "peripherals.vtm.uart 必填且须为串口名称")
                )
            else:
                vtm_uart = u
            raw_vtm_type = raw_vtm.get("type")
            if raw_vtm_type is not None:
                if raw_vtm_type not in VALID_VTM_TYPES:
                    result.diagnostics.append(
                        ModuleDiagnostic(
                            "error",
                            rel_path,
                            f"peripherals.vtm.type 无效: {raw_vtm_type!r}（可选: legacy 老图传 115200、new 新图传 921600）",
                        )
                    )
                else:
                    vtm_type = str(raw_vtm_type)
            if vtm_type not in allowed_vtm:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"peripherals.vtm.type=legacy（老图传 115200）仅支持 RM2027 之前的裁判系统协议；"
                        f"当前 referee_protocol={referee_year} 请改用 type: new（新图传 921600）",
                    )
                )
            periph["vtm"] = {"uart": vtm_uart, "type": vtm_type}

    # peripherals.supercap
    supercap_bus: str | None = None
    if "supercap" in raw_periph and raw_periph["supercap"] is not None:
        raw_sc = raw_periph["supercap"]
        if not isinstance(raw_sc, dict):
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "peripherals.supercap 类型错误，期望 {bus} 映射或 null")
            )
        else:
            for k in raw_sc:
                if k not in ("bus",):
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"peripherals.supercap 包含未知键: {k}")
                    )
            b = raw_sc.get("bus")
            if not isinstance(b, str) or not b:
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, "peripherals.supercap.bus 必填且须为 FDCAN 名称")
                )
            else:
                supercap_bus = b
            periph["supercap"] = {"bus": supercap_bus}

    # peripherals.board_transport
    transport_enabled = False
    transport_bus: str | None = None
    transport_send: list[str] = []
    transport_receive: list[str] = []
    if "board_transport" in raw_periph and raw_periph["board_transport"] is not None:
        raw_tr = raw_periph["board_transport"]
        if not isinstance(raw_tr, dict):
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    "peripherals.board_transport 类型错误，期望 {bus, send, receive} 映射或 null",
                )
            )
        else:
            transport_enabled = True
            for k in raw_tr:
                if k not in TRANSPORT_KEYS:
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"peripherals.board_transport 包含未知键: {k}")
                    )
            raw_bus = raw_tr.get("bus")
            if raw_bus is not None and not isinstance(raw_bus, str):
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, "peripherals.board_transport.bus 类型错误，期望 FDCAN 名称")
                )
            else:
                transport_bus = raw_bus
            transport_send = _validate_string_list(
                raw_tr.get("send", []),
                "peripherals.board_transport.send",
                rel_path,
                result.diagnostics,
                set(TRANSPORT_MESSAGES),
                unknown_label="未知传输消息",
            )
            transport_receive = _validate_string_list(
                raw_tr.get("receive", []),
                "peripherals.board_transport.receive",
                rel_path,
                result.diagnostics,
                set(TRANSPORT_MESSAGES),
                unknown_label="未知传输消息",
            )
            if not isinstance(raw_tr.get("fd", False), bool):
                result.diagnostics.append(ModuleDiagnostic("error", rel_path, "peripherals.board_transport.fd 必须是 bool"))
            result.transport_fd = raw_tr.get("fd") is True
            periph["board_transport"] = {
                "fd": result.transport_fd,
                "bus": transport_bus,
                "send": transport_send,
                "receive": transport_receive,
            }

    # Optional explicit can_extended overrides
    explicit_can_ext: dict[str, bool] = {}
    if "can_extended" in raw_periph and raw_periph["can_extended"] is not None:
        raw_ext = raw_periph["can_extended"]
        if not isinstance(raw_ext, dict):
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "peripherals.can_extended 类型错误，期望映射对象")
            )
        else:
            for bus_name, flag in raw_ext.items():
                if bus_name not in VALID_CAN_BUSES:
                    result.diagnostics.append(
                        ModuleDiagnostic(
                            "error",
                            rel_path,
                            f"peripherals.can_extended 包含未知总线: {bus_name}（可选: {', '.join(VALID_CAN_BUSES)}）",
                        )
                    )
                elif not isinstance(flag, bool):
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"peripherals.can_extended.{bus_name} 类型错误，期望 bool")
                    )
                else:
                    explicit_can_ext[bus_name] = flag
            periph["can_extended"] = dict(explicit_can_ext)

    # peripherals.usb (optional; omitted preserves legacy usb_debug -> st_usb / none)
    usb_cfg = _parse_usb_config(
        raw_periph.get("usb"),
        bool(periph["usb_debug"]),
        rel_path,
        result.diagnostics,
    )
    periph["usb"] = {
        "stack": usb_cfg.stack,
        "vid": usb_cfg.vid,
        "pid": usb_cfg.pid,
        "manufacturer": usb_cfg.manufacturer,
        "product": usb_cfg.product,
        "ports": [
            {
                "id": p.id,
                "role": p.role,
                "label": p.label,
                **({"uart": p.uart} if p.uart else {}),
            }
            for p in usb_cfg.ports
        ],
    }

    result.peripherals = periph
    result.usb = usb_cfg
    result.supercap_bus = supercap_bus
    result.transport_enabled = transport_enabled
    result.transport_bus = transport_bus
    result.transport_send = transport_send
    result.transport_receive = transport_receive

    # 3. Motors
    motors = _parse_motors(raw_data.get("motors", {}), rel_path, result.diagnostics)
    result.motors = motors
    bindings = raw_data.get("motor_bindings", {})
    if not isinstance(bindings, dict):
        result.diagnostics.append(ModuleDiagnostic("error", rel_path, "motor_bindings 必须为角色到电机名的映射"))
        bindings = {}
    for role, target in bindings.items():
        if not _valid_identifier(role) or not isinstance(target, str) or target not in motors:
            result.diagnostics.append(ModuleDiagnostic(
                "error", rel_path, f"motor_bindings.{role} 角色无效或未声明物理电机 motors.{target}"))
        else:
            result.motor_bindings[role] = target
    result.auto_drivers = sorted({m.driver for m in motors.values()})

    # Derive effective can_extended (auto-enable on buses with VESC/RobStride; reject explicit false contradiction)
    can_ext_effective = {b: explicit_can_ext.get(b, False) for b in VALID_CAN_BUSES}
    for motor in motors.values():
        if motor.driver in EXTENDED_FRAME_DRIVERS:
            if explicit_can_ext.get(motor.bus) is False:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"电机 motors.{motor.name} ({motor.driver}) 需要 {motor.bus} 开启扩展帧，"
                        f"不能将 peripherals.can_extended.{motor.bus} 设为 false",
                    )
                )
            else:
                can_ext_effective[motor.bus] = True
    result.can_extended_effective = can_ext_effective

    # 4. Auto-dependency resolution for apps and peripherals
    manual_app_set = set(manual_apps)
    auto_apps_set: set[str] = set()
    auto_deps_set: set[str] = {"CoreBase"}

    queue = list(manual_apps)
    routes = [(TRANSPORT_MESSAGES[name], tx) for tx, names in
              ((True, transport_send), (False, transport_receive)) for name in names]
    a2 = any(spec.a2_sender for spec, _ in routes)
    if transport_enabled:
        auto_deps_set.add("SentinelLink" if a2 else "TransportProtocol")
        for spec, tx in routes:
            dep = spec.send_auto_dep if tx else spec.receive_auto_dep
            if dep and dep not in manual_app_set:
                auto_apps_set.add(dep)
                queue.append(dep)

    visited: set[str] = set()
    while queue:
        app_name = queue.pop(0)
        if app_name in visited:
            continue
        visited.add(app_name)
        spec = app_specs[app_name]
        for dep in spec.auto_deps:
            if dep in APP_MODULES:
                if dep not in manual_app_set and dep not in auto_apps_set:
                    auto_apps_set.add(dep)
                    queue.append(dep)
            elif dep in AUTO_DEPENDENCIES:
                auto_deps_set.add(dep)

    if periph["imu"]:
        auto_deps_set.add("IMU")
    if referee_uart is not None:
        auto_deps_set.add("Referee")
    if vtm_uart is not None:
        auto_deps_set.add("VTM")
    if supercap_bus is not None:
        auto_deps_set.add("SuperCap")
    if usb_cfg.stack != "none":
        auto_deps_set.add("UsbDevice")
    if periph["usb_debug"]:
        auto_deps_set.add("UsbTelemetry")
    if any(p.role == "uart_bridge" for p in usb_cfg.ports):
        auto_deps_set.add("UsbBridge")
    if periph["indicators"] and "buzzer" in periph["indicator_devices"]:
        auto_deps_set.add("Buzzer")
    periph["buzzer"] = "Buzzer" in auto_deps_set
    if periph["imu"] or periph["flash"] or periph["indicators"] or periph["adc"]:
        auto_deps_set.add("Tim1msTask")

    result.auto_apps = sorted(auto_apps_set)
    result.auto_deps = sorted(auto_deps_set)

    active_apps = result.active_apps
    active_drivers = result.active_drivers

    if "BlackBox" in active_apps and periph["flash_config"]["mode"] != "normal":
        result.diagnostics.append(ModuleDiagnostic(
            "error", rel_path, "BlackBox 需要可写 Flash，请将 peripherals.flash_config.mode 设为 normal"))

    # 5. Validate App requirements (required manual apps, peripherals, motors, and DJI TX groups)
    for app_name in sorted(active_apps):
        for capability in app_specs[app_name].provides:
            owner = result.providers.setdefault(capability, app_name)
            if owner != app_name:
                result.diagnostics.append(ModuleDiagnostic(
                    "error", rel_path, f"{owner} 与 {app_name} 同时提供 {capability}，请只保留一个实现"))
    motor_owners: dict[str, str] = {}
    dji_group_owners: dict[tuple[str, int], str] = {}
    for app_name in sorted(active_apps):
        spec = app_specs[app_name]
        for capability in spec.required_capabilities:
            if capability not in result.providers:
                result.diagnostics.append(ModuleDiagnostic(
                    "error", rel_path, f"应用 {app_name} 需要在 apps 中选择一个提供 {capability} 的实现"))
        if spec.control and spec.control.phase == "input" and "RobotCmd" not in active_apps:
            result.diagnostics.append(ModuleDiagnostic(
                "error", rel_path, f"应用 {app_name} 的 input 阶段需要 RobotCmd"))
        for req_app in spec.required_apps:
            if req_app not in manual_app_set:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"应用 {app_name} 依赖应用模块 {req_app}，请先在 apps 中加入 {req_app}（运行 `qyg add {req_app}`）",
                    )
                )
        for req_periph in spec.required_peripherals:
            if spec.control or req_periph == "flash":
                if not periph.get(req_periph):
                    result.diagnostics.append(ModuleDiagnostic(
                        "error", rel_path, f"应用 {app_name} 需要启用 peripherals.{req_periph}"))
            elif req_periph == "imu":
                if not periph["imu"]:
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"应用 {app_name} 需要将 peripherals.imu 设为 true")
                    )
            elif req_periph == "remote":
                if remote_uart is None and "A2RemoteChannels" not in transport_receive:
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"应用 {app_name} 需要配置 peripherals.remote（含 uart）")
                    )
            elif req_periph == "referee":
                if referee_uart is None:
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"应用 {app_name} 需要配置 peripherals.referee（含 uart）")
                    )
            elif req_periph == "vtm":
                if vtm_uart is None:
                    result.diagnostics.append(
                        ModuleDiagnostic("error", rel_path, f"应用 {app_name} 需要配置 peripherals.vtm（含 uart）")
                    )

        for req_motor in spec.required_motors:
            role = req_motor.motor_name
            target = result.motor_bindings.get(role, role)
            result.app_motors[role] = target
            if target in motor_owners:
                result.diagnostics.append(ModuleDiagnostic(
                    "error", rel_path, f"应用 {motor_owners[target]} 与 {app_name}.{role} 不能共用电机 motors.{target}"))
            motor_owners[target] = f"{app_name}.{role}"
            m = motors.get(target)
            if m is None:
                model_hint = f" ({'/'.join(req_motor.models)})" if req_motor.models else ""
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"应用 {app_name} 需要声明电机 motors.{req_motor.motor_name} "
                        + (f"（驱动: {req_motor.driver}{model_hint}）" if req_motor.driver else ""),
                    )
                )
                continue
            mode = m.dm_mode if m.driver == "DMMotor" else m.dji_control_mode
            for capability in req_motor.capabilities:
                drivers = MOTOR_CAPABILITIES[capability]
                if m.driver not in drivers or drivers[m.driver] not in (None, mode):
                    result.diagnostics.append(ModuleDiagnostic(
                        "error", rel_path, f"应用 {app_name} 的 {role} 绑定到 motors.{target}，缺少能力 {capability}"
                        + "（可用 " + " 或 ".join(d + (f" {v}" if v else "") for d, v in drivers.items()) + "）"))
            if req_motor.driver and m.driver != req_motor.driver:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"应用 {app_name} 要求 motors.{target} 使用 {req_motor.driver} 驱动，"
                        f"当前为 {m.driver}",
                    )
                )
            elif req_motor.models and m.dji_model not in req_motor.models:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"应用 {app_name} 要求 motors.{target} 型号为 "
                        f"{'/'.join(req_motor.models)}，当前为 {m.dji_model}",
                    )
                )
            elif req_motor.control_mode and mode != req_motor.control_mode:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"应用 {app_name} 要求 motors.{target} 控制模式为 "
                        f"{req_motor.control_mode}，当前为 {mode}",
                    )
                )

        groups = spec.dji_tx_groups
        if spec.control:
            # 未显式分组的角色沿用应用级帧所有权，不能漏掉与其他实现的冲突。
            grouped = {role for _, roles in groups for role in roles}
            groups = tuple((f"{app_name}.{label}", roles) for label, roles in groups)
            groups += tuple((app_name, (req.motor_name,)) for req in spec.required_motors
                            if req.motor_name not in grouped)
        for group_label, member_names in groups:
            targets = [result.app_motors[n] for n in member_names]
            members = [motors[n] for n in targets if n in motors and motors[n].driver == "DJIMotor"]
            if len(members) != len(member_names):
                continue
            buses = {m.bus for m in members}
            tx_ids = {_dji_protocol_ids(m.dji_model, m.dji_control_mode, m.can_id)[1] for m in members}
            if len(buses) > 1 or len(tx_ids) > 1:
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"应用 {app_name} 的{group_label} ({', '.join(member_names)}) 须位于同一 CAN 总线且共用同一 DJI 发送帧组（同为 1~4 或同为 5~8）",
                    )
                )
                continue
            # Class_DJIMotor_Group 独占整帧，即使槽位不同也不能分给两个组。
            bus, tx_id = members[0].bus, next(iter(tx_ids))
            owner = dji_group_owners.setdefault((bus, tx_id), group_label)
            if owner != group_label:
                result.diagnostics.append(
                    ModuleDiagnostic("error", rel_path, f"{owner}与{group_label}不能共用 DJI 发送帧 {bus} 0x{tx_id:03X}")
                )

    for role in sorted(result.motor_bindings.keys() - result.app_motors.keys()):
        result.diagnostics.append(ModuleDiagnostic(
            "warning", rel_path, f"motor_bindings.{role} 未被当前启用的应用使用，请核对角色名"))

    # Transport requirements refer to local functions, not the name of their implementation.
    local_roles = {role for role, key in APP_ROLES.items() if key in result.providers}
    local_apps = active_apps | local_roles

    # 6. Validate BoardTransport config
    if transport_enabled:
        if not transport_send and not transport_receive:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    "已启用 peripherals.board_transport，但 send 和 receive 均为空",
                )
            )
        for msg_name in sorted(set(transport_send) & set(transport_receive)):
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"peripherals.board_transport 消息 {msg_name} 不能同时出现在 send 和 receive 中（禁止自环）",
                )
            )
        if transport_bus is None:
            result.diagnostics.append(
                ModuleDiagnostic("error", rel_path, "已启用 peripherals.board_transport，但 bus 未配置")
            )
        for msg_name in transport_send:
            msg_spec = TRANSPORT_MESSAGES[msg_name]
            if msg_spec.send_requires_app and msg_spec.send_requires_app not in (manual_app_set | local_roles):
                result.diagnostics.append(
                    ModuleDiagnostic(
                        "error",
                        rel_path,
                        f"board_transport 发送 {msg_name} 需要应用模块 {msg_spec.send_requires_app}，"
                        f"请先在 apps 中加入（运行 `qyg add {msg_spec.send_requires_app}`）",
                    )
                )

    if a2:
        def a2_error(message: str) -> None:
            result.diagnostics.append(ModuleDiagnostic("error", rel_path, "peripherals.board_transport: " + message))

        if not result.transport_fd:
            a2_error("哨兵 A2 需要 fd: true 和 CubeMX CAN-FD 总线")
        if any(not spec.a2_sender for spec, _ in routes):
            a2_error("A2 不能与原 8 字节消息混用")
        local_sides = {spec.a2_sender if tx else ("chassis" if spec.a2_sender == "gimbal" else "gimbal")
                       for spec, tx in routes if spec.a2_sender}
        if len(local_sides) > 1:
            a2_error("A2 消息方向冲突，请核对云台和底盘收发方向")
        for spec, tx in routes:
            if not tx and spec.receive_requires_app and spec.receive_requires_app not in local_apps:
                a2_error(f"接收 {spec.name} 需要应用 {spec.receive_requires_app}")
        if "A2RemoteChannels" in transport_receive and remote_uart is not None:
            a2_error("接收 A2RemoteChannels 时请关闭本地 peripherals.remote，避免双输入")
        if "A2RemoteChannels" in transport_send and (not remote_uart or remote_protocol != "wfly"):
            a2_error("发送 A2RemoteChannels 需要本地 peripherals.remote 使用 wfly")
        if "A2Keyboard" in transport_receive and "KeyboardInput" in active_apps:
            a2_error("接收 A2Keyboard 与本地图传 KeyboardInput 不能同时启用")
        if "A2Keyboard" in transport_send and "A2ChassisFeedback" not in transport_receive:
            a2_error("发送 A2Keyboard 需要接收 A2ChassisFeedback 确认底盘就绪")

    # 7. Validate local topic publisher uniqueness & required local command sources
    cmd_publishers: list[str] = []
    command = TRANSPORT_MESSAGES["ChassisCmd"]
    remote_send_chassis_cmd = transport_enabled and command.name in transport_send
    if command.send_auto_dep in active_apps and not remote_send_chassis_cmd:
        cmd_publishers.append(command.send_auto_dep)
    if transport_enabled and "ChassisCmd" in transport_receive:
        cmd_publishers.append("board_transport.receive[ChassisCmd]")
    if len(cmd_publishers) > 1:
        result.diagnostics.append(
            ModuleDiagnostic(
                "error",
                rel_path,
                f"Chassis_Command_Topic 存在重复发布者: {', '.join(cmd_publishers)}",
            )
        )
    if command.command_for in local_apps:
        if remote_send_chassis_cmd:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    "本板启用了 Chassis，不能同时在 board_transport.send 中将 RobotCmd 的 ChassisCmd 转发到远端",
                )
            )
        elif not cmd_publishers:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    "应用 Chassis 缺少本地 ChassisCmd 发布者，请启用 RobotCmd 或在 peripherals.board_transport.receive 中加入 ChassisCmd",
                )
            )

    fb_publishers: list[str] = []
    if CHASSIS_CAPABILITY in result.providers:
        fb_publishers.append(result.providers[CHASSIS_CAPABILITY])
    for msg in transport_receive:
        if TRANSPORT_MESSAGES[msg].local_topic_key == "ChassisFeedback":
            fb_publishers.append(f"board_transport.receive[{msg}]")
    if len(fb_publishers) > 1:
        result.diagnostics.append(
            ModuleDiagnostic(
                "error",
                rel_path,
                f"Chassis_Feedback_Topic 存在重复发布者: {', '.join(fb_publishers)}",
            )
        )

    # 8. Validate CAN buses & UARTs against H7_BSP.ioc and UART conflicts
    enabled_fdcans, enabled_uarts = _extract_ioc_enabled_ips(root)

    def _check_can(label: str, bus: str | None) -> None:
        if bus is None:
            return
        if bus not in VALID_CAN_BUSES:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"{label} 引用了无效 CAN 总线 {bus!r}（可选: {', '.join(VALID_CAN_BUSES)}）",
                )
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

    if result.transport_fd and transport_bus in VALID_CAN_BUSES:
        import qyg_board

        ioc = root / IOC_NAME
        props = qyg_board.parse_ioc(ioc) if ioc.is_file() else {}
        error = qyg_board.transport_fd_error(props, transport_bus, result.transport_sizes)
        if error:
            result.diagnostics.append(ModuleDiagnostic("error", rel_path, error))
        else:
            generated = qyg_board.parse_fdcan_c(root / "Core/Src/fdcan.c").get(transport_bus, {})
            if a2 and any(generated.get(field) != props.get(f"{transport_bus}.{field}", "FDCAN_DATA_BYTES_8")
                          for field in result.transport_sizes):
                result.diagnostics.append(ModuleDiagnostic("error", rel_path,
                    f"peripherals.board_transport: {transport_bus} 元素大小与 Core/Src/fdcan.c 不一致，请用 CubeMX 重新生成代码"))
            if generated.get("FrameFormat") != props[f"{transport_bus}.FrameFormat"]:
                result.diagnostics.append(ModuleDiagnostic("error", rel_path,
                    f"peripherals.board_transport.fd 的 {transport_bus} 帧格式与 Core/Src/fdcan.c 不一致，请用 CubeMX 重新生成代码"))
        if supercap_bus == transport_bus or any(m.bus == transport_bus for m in result.motors.values()):
            result.diagnostics.append(ModuleDiagnostic("error", rel_path,
                f"peripherals.board_transport.bus {transport_bus} 发送或接收 CAN-FD 时不能与 Classic CAN 电机或超级电容共线"))
    _check_can("peripherals.supercap.bus", supercap_bus)
    if transport_enabled:
        _check_can("peripherals.board_transport.bus", transport_bus)
    for motor in motors.values():
        _check_can(f"motors.{motor.name}.bus", motor.bus)

    uart_owners: dict[str, list[str]] = {}
    uart_bindings: list[tuple[str, str | None]] = [
        ("peripherals.referee.uart", referee_uart),
        ("peripherals.vtm.uart", vtm_uart),
        ("peripherals.remote.uart", remote_uart),
    ]
    for port in usb_cfg.ports:
        if port.role == "uart_bridge" and port.uart:
            uart_bindings.append((f"peripherals.usb.ports[{port.id}].uart", port.uart))
    for label, uart_val in uart_bindings:
        if isinstance(uart_val, str):
            _check_uart(label, uart_val)
            uart_owners.setdefault(uart_val, []).append(label)
    for uart_name, owners in sorted(uart_owners.items()):
        if len(owners) > 1:
            result.diagnostics.append(
                ModuleDiagnostic(
                    "error",
                    rel_path,
                    f"串口冲突: {', '.join(owners)} 均绑定到 {uart_name}",
                )
            )

    # 9. Same-bus CAN ID conflict checking (motors + SuperCap + BoardTransport)
    _check_can_id_conflicts(result, rel_path)

    # 10. Build deterministic deduplicated source list and compile definitions
    sources: list[str] = []
    seen_sources: set[str] = set()

    def _add_source(src: str) -> None:
        if src not in seen_sources:
            seen_sources.add(src)
            sources.append(src)

    usb_backend_source = {
        "none": "User_File/Middleware/BSP/USB/bsp_usb_none.cpp",
        "st_usb": "User_File/Middleware/BSP/USB/bsp_usb_st.cpp",
        "cherryusb": "User_File/Middleware/BSP/USB/bsp_usb_cherry.cpp",
    }.get(usb_cfg.stack, "User_File/Middleware/BSP/USB/bsp_usb_none.cpp")
    _add_source(usb_backend_source)

    for dep in result.auto_deps:
        for src in AUTO_DEPENDENCIES.get(dep, ()):
            _add_source(src)
    for drv_name in sorted(active_drivers):
        _add_source(MOTOR_DRIVERS[drv_name].source)
    for app_name in sorted(active_apps):
        for src in app_specs[app_name].sources:
            _add_source(src)

    if "RobotCmd" in active_apps:
        _add_source(result.input_policy or DEFAULT_INPUT_POLICY)
    elif result.input_policy:
        result.diagnostics.append(ModuleDiagnostic("warning", rel_path, "未启用 RobotCmd，input_policy 不参与构建"))

    if "A2Keyboard" in transport_receive:
        _add_source("User_File/Application/Input/Keyboard/sentinel_keyboard.cpp")
    result.sources = sources

    result.defines = {
        **{role.upper(): int(key in result.providers) for role, key in APP_ROLES.items()},
        "H7_CLIENT_UI": int("ClientUI" in active_apps),
        "H7_CLIENT_UI_LOCAL_INPUT": int("ClientUI" in active_apps and "RobotCmd" in active_apps),
        "H7_INPUT_KEYBOARD": int("KeyboardInput" in active_apps or "A2Keyboard" in transport_receive),
        "H7_REMOTE_WFLY": int(remote_protocol == "wfly" or "A2RemoteChannels" in transport_receive),
        "H7_BLACK_BOX": int("BlackBox" in active_apps),
        "H7_DIAGNOSTICS": int("Diagnostics" in active_apps),
        "H7_SENTINEL_LINK": int(a2),
        **{f"H7_A2_{direction}_{spec.cpp_type.upper()}": int(spec.name in names)
           for spec in TRANSPORT_MESSAGES.values() if spec.a2_sender
           for direction, names in (("TX", transport_send), ("RX", transport_receive))},
        "H7_BOARD_TRANSPORT": int(transport_enabled),
        "H7_TRANSPORT_RX": int(bool(transport_receive)),
        "H7_ROBOT_CMD": int("RobotCmd" in active_apps),
        "H7_REFEREE_PROTOCOL": int(periph["referee_protocol"]),
        "H7_VTM_TYPE_NEW": int(vtm_type == "new"),
        "H7_MOD_REFEREE": int("Referee" in auto_deps_set),
        "H7_MOD_VTM": int("VTM" in auto_deps_set),
        "H7_MOD_SUPERCAP": int("SuperCap" in auto_deps_set),
        "H7_MOD_USB_DEBUG": int(bool(periph["usb_debug"])),
        "H7_USB_ENABLED": int(usb_cfg.stack != "none"),
        "H7_USB_STACK_NONE": int(usb_cfg.stack == "none"),
        "H7_USB_STACK_ST": int(usb_cfg.stack == "st_usb"),
        "H7_USB_STACK_CHERRYUSB": int(usb_cfg.stack == "cherryusb"),
        "H7_USB_PORT_COUNT": len(usb_cfg.ports),
        "H7_USB_ERICTOOL_PORT": usb_cfg.erictool_port if usb_cfg.erictool_port is not None else 0,
        "H7_USB_BRIDGE_COUNT": sum(1 for p in usb_cfg.ports if p.role == "uart_bridge"),
        "H7_MOD_IMU": int(periph["imu"]),
        "H7_MOD_FLASH": int(periph["flash"]),
        "H7_ADC_PERIOD_MS": periph["adc_config"]["period_ms"] if periph["adc"] else 0,
        "H7_LED_PERIOD_MS": periph["indicators_config"]["led_period_ms"],
        "H7_KEY_PERIOD_MS": periph["indicators_config"]["key_period_ms"],
        "H7_BUZZER_MUSIC": int("BuzzerMusic" in active_apps),
        "H7_MOD_BUZZER": int(periph["buzzer"]),
        "H7_MOD_WS2812": int(periph["indicators"] and "ws2812" in periph["indicator_devices"]),
        "H7_MOD_KEY": int(periph["indicators"] and "key" in periph["indicator_devices"]),
        "H7_CAN1_EXTENDED": int(bool(can_ext_effective.get("FDCAN1", False))),
        "H7_CAN2_EXTENDED": int(bool(can_ext_effective.get("FDCAN2", False))),
        "H7_CAN3_EXTENDED": int(bool(can_ext_effective.get("FDCAN3", False))),
    }
    for role, key in APP_ROLES.items():
        if key in result.providers and role not in active_apps:
            result.defines[f"H7_CUSTOM_{role.upper()}"] = 1
    for app_name in result.custom_apps:
        result.defines[f"H7_APP_{app_name.upper()}"] = 1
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

    msg_item_schema = {
        "type": "string",
        "oneOf": [
            {
                "const": spec.name,
                "description": (f"{spec.topic}，CAN ID 0x{spec.can_id:03X}，{spec.wire_bytes} 字节"
                                if spec.a2_sender else f"{spec.name}（CAN ID 0x{spec.can_id:03X}，本地 Topic: {spec.topic}）"),
            }
            for spec in TRANSPORT_MESSAGES.values()
        ],
    }

    periph_props: dict[str, object] = {
        "imu": {"type": "boolean", "description": "启用板载 BMI088 IMU 与姿态解算任务（Gimbal 启用时必须为 true）"},
        "flash": {"type": "boolean", "description": "启用板载 W25Q64JV OSPI Flash"},
        "adc": {"type": "boolean", "description": "启用板载 ADC1 采样"},
        "power": {"type": "boolean", "description": "启用板载可控电源输出"},
        "indicators": {"type": "boolean", "description": "启用 WS2812、蜂鸣器与按键"},
        **{
            name: {
                "type": "array",
                "description": "总开关开启时启用的子项，省略表示全部，空列表表示全部关闭",
                "items": {"type": "string", "enum": list(choices)},
                "uniqueItems": True,
                "default": list(choices),
            }
            for name, choices in ONBOARD_GROUPS.items()
        },
        **{
            name: {"type": "object", "additionalProperties": False, "properties": fields}
            for name, fields in ONBOARD_SETTINGS.items()
        },
        "ws2812_rgb": {
            "type": "array", "description": "WS2812 启动颜色 [R, G, B]",
            "minItems": 3, "maxItems": 3, "default": [0, 0, 0],
            "items": {"type": "integer", "minimum": 0, "maximum": 255},
        },
        "usb_debug": {"type": "boolean", "description": "启用 EricTool USB CDC 调试遥测模块（与 peripherals.usb 联动；未声明 usb 时默认走 st_usb 单口）"},
        "usb": _nullable_schema(
            {
                "type": "object",
                "additionalProperties": False,
                "required": ["stack"],
                "properties": {
                    "stack": {
                        "type": "string",
                        "enum": list(VALID_USB_STACKS),
                        "default": "st_usb",
                        "description": "USB 协议栈后端：none（关闭）、st_usb（ST 单路 CDC）或 cherryusb（多路 CDC 复合设备）",
                    },
                    "vid": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 65535,
                        "default": USB_DEFAULT_VID,
                        "description": "USB Vendor ID（仅 cherryusb 描述符生效，默认 0x0483）",
                    },
                    "pid": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 65535,
                        "default": 0x5741,
                        "description": "USB Product ID（仅 cherryusb 描述符生效，默认 0x5741）",
                    },
                    "manufacturer": {
                        "type": "string",
                        "minLength": 1,
                        "maxLength": 32,
                        "default": USB_DEFAULT_MANUFACTURER,
                        "description": "USB 厂商字符串（ASCII，仅 cherryusb 生效）",
                    },
                    "product": {
                        "type": "string",
                        "minLength": 1,
                        "maxLength": 32,
                        "default": USB_DEFAULT_PRODUCT,
                        "description": "USB 产品字符串（ASCII，仅 cherryusb 生效）",
                    },
                    "ports": {
                        "type": "array",
                        "maxItems": 4,
                        "description": "逻辑 USB CDC 端口列表（st_usb 最多 1 路，cherryusb 1～4 路）",
                        "items": {
                            "type": "object",
                            "additionalProperties": False,
                            "required": ["id", "role"],
                            "properties": {
                                "id": {
                                    "type": "string",
                                    "pattern": r"^[a-z][a-z0-9_]{0,23}$",
                                    "description": "端口标识（生成 USB_PORT_<ID> 枚举与 udev 名称）",
                                },
                                "role": {
                                    "type": "string",
                                    "enum": list(VALID_USB_PORT_ROLES),
                                    "description": "端口用途：erictool（遥测波形）、raw_cdc（业务自定义协议，如视觉/导航）或 uart_bridge（USB<->UART 透传桥接）",
                                },
                                "label": {
                                    "type": "string",
                                    "minLength": 1,
                                    "maxLength": 40,
                                    "description": "可选：USB 接口描述字符串（ASCII）",
                                },
                                "uart": {
                                    **uart_inner,
                                    "description": "role=uart_bridge 时必填，须同时配置 RX/TX DMA 且不与其他外设冲突",
                                },
                            },
                        },
                    },
                },
            },
            "USB 协议栈与逻辑端口配置（省略或 null 时按 usb_debug 自动兼容 st_usb / none）",
        ),
        "referee_protocol": {
            "type": "integer",
            "enum": list(VALID_REFEREE_PROTOCOLS),
            "default": 2026,
            "description": "裁判系统和图传串口协议赛季，选 2027 时图传使用 921600 波特率",
        },
        "remote": _nullable_schema(
            {
                "type": "object",
                "additionalProperties": False,
                "required": ["uart"],
                "properties": {
                    "uart": {**uart_inner, "description": "遥控器串口（RobotCmd 启用时必填）"},
                    "protocol": {
                        "type": "string",
                        "enum": list(VALID_REMOTE_PROTOCOLS),
                        "default": "sbus",
                        "description": "遥控器协议（sbus 或 wfly）",
                    },
                },
            },
            "遥控器外设配置（null 表示未启用）",
        ),
        "referee": _nullable_schema(
            {
                "type": "object",
                "additionalProperties": False,
                "required": ["uart"],
                "properties": {
                    "uart": {**uart_inner, "description": "裁判系统串口（ClientUI 启用时必填）"},
                },
            },
            "裁判系统外设配置（null 表示未启用，关闭时不编译裁判源码）",
        ),
        "vtm": _nullable_schema(
            {
                "type": "object",
                "additionalProperties": False,
                "required": ["uart"],
                "properties": {
                    "uart": {**uart_inner, "description": "图传链路串口（KeyboardInput 启用时必填）"},
                    "type": {
                        "type": "string",
                        "enum": list(VALID_VTM_TYPES),
                        "description": "图传类型：legacy（老图传 115200，仅支持 RM2027 之前协议）或 new（新图传 921600）",
                    },
                },
            },
            "图传链路 VTM 外设配置（null 表示未启用，关闭时不编译 VTM 源码）",
        ),
        "supercap": _nullable_schema(
            {
                "type": "object",
                "additionalProperties": False,
                "required": ["bus"],
                "properties": {
                    "bus": {**can_inner, "description": "超级电容所在 Classic CAN 总线（标准帧 0x061/0x051）"},
                },
            },
            "超级电容独立外设模块（null 表示未启用，不编译 super_cap.cpp；启用后自动初始化）",
        ),
        "board_transport": _nullable_schema(
            {
                "type": "object",
                "additionalProperties": False,
                "required": ["bus", "send", "receive"],
                "properties": {
                    "bus": {**can_inner, "description": "板间通信 CAN 总线"},
                    "fd": {"type": "boolean", "default": False, "description": "使用 CAN-FD 无变速帧，要求 CubeMX 已为该路启用 FD 并重新生成代码"},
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
            "可选板间 CAN 通信外设（null 表示未启用）",
        ),
        "can_extended": {
            "type": "object",
            "description": "可选：手动覆盖各路 CAN 扩展帧开关（挂有 VESC / RobStride 电机时自动开启）",
            "additionalProperties": False,
            "properties": {
                bus: {"type": "boolean", "description": f"{bus} 扩展帧开关"}
                for bus in VALID_CAN_BUSES
            },
        },
    }

    motor_variant_dm = {
        "type": "object",
        "additionalProperties": False,
        "required": ["driver", "bus", "id", "feedback_id"],
        "properties": {
            "driver": {"const": "DMMotor"},
            "bus": dict(can_inner),
            "id": {"type": "integer", "minimum": 1, "maximum": 255, "description": "达妙电机 CAN ID (1..255)"},
            "feedback_id": {"type": "integer", "minimum": 0, "maximum": 0x7FF, "description": "达妙主控接收 master_id (0..0x7FF)"},
            "mode": {"type": "string", "enum": list(VALID_DM_MODES), "default": "MIT", "description": "控制模式（决定发送 CAN ID 偏移）"},
        },
    }
    motor_variant_dji = {
        "type": "object",
        "additionalProperties": False,
        "required": ["driver", "model", "bus", "id"],
        "properties": {
            "driver": {"const": "DJIMotor"},
            "model": {"type": "string", "enum": list(VALID_DJI_MODELS), "description": "大疆电机型号"},
            "bus": dict(can_inner),
            "id": {"type": "integer", "minimum": 1, "maximum": 8, "description": "电机编号（M3508/M2006: 1..8，GM6020: 1..7）"},
            "control_mode": {"type": "string", "enum": list(VALID_DJI_CONTROL_MODES), "default": "CURRENT", "description": "控制模式（VOLTAGE 仅限 GM6020）"},
        },
    }
    motor_variant_lk = {
        "type": "object",
        "additionalProperties": False,
        "required": ["driver", "bus", "id"],
        "properties": {
            "driver": {"const": "LKMotor"},
            "bus": dict(can_inner),
            "id": {"type": "integer", "minimum": 1, "maximum": 32, "description": "瓴控节点编号（SINGLE: 1..32，BROADCAST: 1..4）"},
            "mode": {"type": "string", "enum": list(VALID_LK_MODES), "default": "SINGLE"},
        },
    }
    motor_variant_vesc = {
        "type": "object",
        "additionalProperties": False,
        "required": ["driver", "bus", "id"],
        "properties": {
            "driver": {"const": "VESCMotor"},
            "bus": dict(can_inner),
            "id": {"type": "integer", "minimum": 0, "maximum": 254, "description": "VESC CAN ID (0..254)"},
        },
    }
    motor_variant_robstride = {
        "type": "object",
        "additionalProperties": False,
        "required": ["driver", "bus", "id"],
        "properties": {
            "driver": {"const": "RobStrideMotor"},
            "bus": dict(can_inner),
            "id": {"type": "integer", "minimum": 1, "maximum": 253, "description": "RobStride 节点 ID (1..253)"},
            "model": {"type": "string", "enum": list(VALID_ROBSTRIDE_MODELS), "default": "EL05"},
            "host_id": {"type": "integer", "minimum": 0, "maximum": 253, "default": 0xFD, "description": "主机 ID (默认 0xFD，不得与节点 ID 相同)"},
        },
    }

    return {
        "$schema": "http://json-schema.org/draft-07/schema#",
        "title": "H7_Framework QYG Three-Layer Module Manifest",
        "description": "由 `qyg sync` 自动生成，按「外设 peripherals + 电机 motors + 应用 apps」三层配置固件。",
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
            "input_policy": {
                "type": "string", "pattern": INPUT_POLICY_PATTERN,
                "description": "RobotCmd 使用的项目输入策略源码，省略时使用默认映射",
            },
            "control": {
                "description": "当前清单的 Control_Task 默认由 QYG 生成，切换为 custom 时由指定源码完整实现。",
                "oneOf": [
                    {"type": "object", "required": ["mode"], "additionalProperties": False,
                     "properties": {"mode": {"const": "generated"}}},
                    {"type": "object", "required": ["mode", "source"], "additionalProperties": False,
                     "properties": {"mode": {"const": "custom"},
                                    "source": {"type": "string", "pattern": CONTROL_SOURCE_PATTERN}}},
                ],
            },
            "apps": {
                "type": "array",
                "description": "可选内置应用与自定义应用列表",
                "uniqueItems": True,
                "items": {
                    "type": "string",
                    "oneOf": [
                        {"const": name, "description": spec.description}
                        for name, spec in app_registry(root).items()
                    ],
                },
            },
            "peripherals": {
                "type": "object",
                "description": "板载与通信外设配置（未启用的外设不编译、不初始化）",
                "additionalProperties": False,
                "required": list(REQUIRED_PERIPHERAL_FIELDS),
                "properties": periph_props,
            },
            "motors": {
                "type": "object",
                "description": "按实际硬件声明的电机实例（生成 BoardMotors::<name>()，自动引入对应驱动并校验同总线 CAN ID 冲突）",
                "additionalProperties": False,
                "patternProperties": {
                    r"^[A-Za-z][A-Za-z0-9_]*$": {
                        "oneOf": [
                            motor_variant_dm,
                            motor_variant_dji,
                            motor_variant_lk,
                            motor_variant_vesc,
                            motor_variant_robstride,
                        ]
                    }
                },
            },
            "motor_bindings": {
                "type": "object",
                "description": "应用电机角色到 motors 物理实例的映射，省略时使用同名电机",
                "propertyNames": {"pattern": VALID_MOTOR_NAME_RE.pattern},
                "additionalProperties": {"type": "string", "pattern": VALID_MOTOR_NAME_RE.pattern},
            },
            "motor_drivers": {
                "type": "array",
                "description": "可选：额外预编译的独立电机驱动（motors 已声明的驱动会自动引入，无需重复列出）",
                "uniqueItems": True,
                "items": {
                    "type": "string",
                    "oneOf": [
                        {"const": name, "description": spec.description}
                        for name, spec in MOTOR_DRIVERS.items()
                    ],
                },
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

    app_specs = app_registry(root)
    valid_all = set(app_specs) | set(MOTOR_DRIVERS)
    for item in items:
        if item not in valid_all:
            apps = ", ".join(sorted(app_specs))
            drvs = ", ".join(sorted(MOTOR_DRIVERS))
            raise ValueError(f"未知应用模块或电机驱动: {item}（应用模块: {apps}；独立电机驱动: {drvs}）")

    original_text = target.read_text(encoding="utf-8")
    raw_data, parse_diags = _parse_yaml_strict(original_text, _rel_posix(target, root))
    if raw_data is None or any(d.severity == "error" for d in parse_diags):
        for d in parse_diags:
            print(f"{d.location}: {d.severity}: {d.message}")
        return 1

    apps = list(raw_data.get("apps") or []) if isinstance(raw_data.get("apps"), list) else []
    drivers = list(raw_data.get("motor_drivers") or []) if isinstance(raw_data.get("motor_drivers"), list) else []
    changes = []

    for item in items:
        if item in app_specs:
            if action == "add":
                if item not in apps:
                    apps.append(item)
                    changes.append(f"已添加应用模块 {item} 到 {_rel_posix(target, root)}")
                else:
                    print(f"应用模块 {item} 已在清单中")
            else:
                if item in apps:
                    apps.remove(item)
                    changes.append(f"已从 {_rel_posix(target, root)} 移除应用模块 {item}")
                else:
                    print(f"应用模块 {item} 未在清单中")
        else:
            if action == "add":
                if item not in drivers:
                    drivers.append(item)
                    changes.append(f"已添加独立电机驱动 {item} 到 {_rel_posix(target, root)}")
                else:
                    print(f"独立电机驱动 {item} 已在清单中")
            else:
                if item in drivers:
                    drivers.remove(item)
                    changes.append(f"已从 {_rel_posix(target, root)} 移除独立电机驱动 {item}")
                else:
                    print(f"独立电机驱动 {item} 未在清单中")

    if changes:
        raw_data["apps"] = apps
        raw_data["motor_drivers"] = drivers
        ordered = {k: raw_data[k] for k in TOP_LEVEL_KEYS if k in raw_data}
        for k, v in raw_data.items():
            if k not in ordered:
                ordered[k] = v
        rendered = yaml.safe_dump(ordered, allow_unicode=True, sort_keys=False, default_flow_style=False)
        header = _extract_leading_comments(original_text)
        if action == "add" and any(isinstance(app, str) and app not in APP_MODULES for app in apps):
            draft = resolve_manifest(root, name, draft=header + rendered)
            if draft.has_errors:
                for d in draft.diagnostics:
                    print(f"{d.location}: {d.severity}: {d.message}")
                return 1
        _write_changed(target, header + rendered)
        for message in changes:
            print(message)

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


def render_usb_udev_rules(usb: UsbResolvedConfig, manifest_name: str) -> str:
    if usb.stack == "none" or not usb.ports:
        return f"# USB disabled in manifest {manifest_name}\n"
    vid = f"{usb.vid:04x}"
    pid = f"{usb.pid:04x}"
    lines = [
        f"# Generated by qyg from Config/modules/{manifest_name}.yaml ({usb.stack}).",
        "# Copy to /etc/udev/rules.d/99-h7-usb.rules then run: sudo udevadm control --reload-rules",
    ]
    for port in usb.ports:
        intf = f"{port.ctrl_intf:02x}"
        lines.append(
            f'SUBSYSTEM=="tty", KERNEL=="ttyACM[0-9]*", '
            f'ATTRS{{idVendor}}=="{vid}", ATTRS{{idProduct}}=="{pid}", '
            f'ENV{{ID_USB_INTERFACE_NUM}}=="{intf}", SYMLINK+="h7_{port.id}"'
        )
    return "\n".join(lines) + "\n"


def _render_usb_generated_h(resolved: ResolvedManifest) -> str:
    usb = resolved.usb
    bridge_count = sum(1 for p in usb.ports if p.role == "uart_bridge")
    erictool_port = usb.erictool_port if usb.erictool_port is not None else 0
    lines = [
        f"// Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        "#ifndef H7_USB_GENERATED_H",
        "#define H7_USB_GENERATED_H",
        "",
        '#include "usart.h"',
        "#include <stdbool.h>",
        "#include <stddef.h>",
        "#include <stdint.h>",
        "",
        "#ifndef H7_USB_ENABLED",
        f"#define H7_USB_ENABLED {int(usb.stack != 'none')}U",
        "#endif",
        "#ifndef H7_USB_STACK_NONE",
        f"#define H7_USB_STACK_NONE {int(usb.stack == 'none')}U",
        "#endif",
        "#ifndef H7_USB_STACK_ST",
        f"#define H7_USB_STACK_ST {int(usb.stack == 'st_usb')}U",
        "#endif",
        "#ifndef H7_USB_STACK_CHERRYUSB",
        f"#define H7_USB_STACK_CHERRYUSB {int(usb.stack == 'cherryusb')}U",
        "#endif",
        "#ifndef H7_USB_PORT_COUNT",
        f"#define H7_USB_PORT_COUNT {len(usb.ports)}U",
        "#endif",
        "#ifndef H7_USB_ERICTOOL_PORT",
        f"#define H7_USB_ERICTOOL_PORT {erictool_port}U",
        "#endif",
        "#ifndef H7_USB_BRIDGE_COUNT",
        f"#define H7_USB_BRIDGE_COUNT {bridge_count}U",
        "#endif",
        "",
    ]
    if usb.ports:
        lines.append("typedef enum")
        lines.append("{")
        for idx, port in enumerate(usb.ports):
            lines.append(f"    USB_PORT_{port.id.upper()} = {idx},")
        lines.append(f"    USB_PORT_COUNT = {len(usb.ports)},")
        lines.append("} Enum_USB_Logical_Port;")
        lines.append("")
    lines.extend(
        [
            "typedef struct Struct_USB_Bridge_Binding",
            "{",
            "    uint8_t usb_port;",
            "    UART_HandleTypeDef *uart;",
            "} Struct_USB_Bridge_Binding;",
            "",
            "#ifdef __cplusplus",
            'extern "C" {',
            "#endif",
            "",
            "const Struct_USB_Bridge_Binding *BSP_USB_GetBridges(size_t *count);",
            "bool BSP_USB_IsBridgeUart(const UART_HandleTypeDef *huart);",
            "",
            "#ifdef __cplusplus",
            "}",
            "#endif",
            "",
            "#endif /* H7_USB_GENERATED_H */",
            "",
        ]
    )
    return "\n".join(lines)


def _render_usb_generated_cpp(resolved: ResolvedManifest) -> str:
    usb = resolved.usb
    bridges = [(idx, p.uart) for idx, p in enumerate(usb.ports) if p.role == "uart_bridge" and p.uart]
    lines = [
        f"// Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        '#include "usb_generated.h"',
        "",
    ]
    if usb.stack == "cherryusb":
        lines.extend(
            [
                '#include "usbd_cdc_acm.h"',
                "#define CONFIG_USB_MEMCPY_DISABLE",
                '#include "usbd_core.h"',
                '#include "usb_dwc2_param.h"',
                "",
                "namespace",
                "{",
                f"constexpr uint16_t kConfigLength = 9U + {len(usb.ports)}U * CDC_ACM_DESCRIPTOR_LEN;",
                "constexpr uint8_t kDeviceDescriptor[] = {",
                f"    USB_DEVICE_DESCRIPTOR_INIT(0x0200, 0xEF, 0x02, 0x01, 0x{usb.vid:04X}, 0x{usb.pid:04X}, 0x0200, 0x01),",
                "};",
                "constexpr uint8_t kConfigDescriptor[] = {",
                f"    USB_CONFIG_DESCRIPTOR_INIT(kConfigLength, {len(usb.ports) * 2}, 1, USB_CONFIG_SELF_POWERED, 100),",
            ]
        )
        for idx, port in enumerate(usb.ports):
            str_idx = 4 + idx
            lines.append(
                f"    CDC_ACM_DESCRIPTOR_INIT(0x{port.ctrl_intf:02X}, 0x{port.int_in_ep:02X}, "
                f"0x{port.out_ep:02X}, 0x{port.in_ep:02X}, 64, 0x{str_idx:02X}),"
            )
        lines.extend(
            [
                "    0, // CherryUSB 终止标记，不计入 wTotalLength。",
                "};",
                "static_assert(sizeof(kConfigDescriptor) == kConfigLength + 1U);",
                "",
                "char serial_number[25];",
                "constexpr const char *kStrings[] = {",
                '    "\\x09\\x04",',
                f"    {_c_string_literal(usb.manufacturer)},",
                f"    {_c_string_literal(usb.product)},",
                "    serial_number,",
                *(f"    {_c_string_literal(port.label)}," for port in usb.ports),
                "};",
                "",
                "const uint8_t *DeviceDescriptor(uint8_t) { return kDeviceDescriptor; }",
                "const uint8_t *ConfigDescriptor(uint8_t) { return kConfigDescriptor; }",
                "const char *StringDescriptor(uint8_t, uint8_t index)",
                "{",
                "    return index < sizeof(kStrings) / sizeof(kStrings[0]) ? kStrings[index] : nullptr;",
                "}",
                "",
                "constexpr usb_descriptor kDescriptors{",
                "    DeviceDescriptor,",
                "    ConfigDescriptor,",
                "    nullptr,",
                "    nullptr,",
                "    StringDescriptor,",
                "    nullptr,",
                "    nullptr,",
                "    nullptr,",
                "    nullptr,",
                "};",
                "} // namespace",
                "",
                'extern "C" const struct usb_descriptor *BSP_USB_CherryGetDescriptors(void)',
                "{",
                "    return &kDescriptors;",
                "}",
                "",
                'extern "C" char *BSP_USB_CherrySerialBuffer(void)',
                "{",
                "    return serial_number;",
                "}",
                "",
                'extern "C" void BSP_USB_FillDwc2FifoParams(struct dwc2_user_params *params)',
                "{",
                f"    params->device_rx_fifo_size = {USB_DWC2_RX_FIFO_WORDS}U;",
                f"    params->device_tx_fifo_size[0] = {USB_DWC2_EP0_TX_FIFO_WORDS}U;",
            ]
        )
        for idx in range(len(usb.ports)):
            lines.append(f"    params->device_tx_fifo_size[{1 + idx * 2}] = {USB_DWC2_BULK_IN_FIFO_WORDS}U;")
            lines.append(f"    params->device_tx_fifo_size[{2 + idx * 2}] = {USB_DWC2_INT_IN_FIFO_WORDS}U;")
        lines.extend(["}", ""])

    if bridges:
        lines.append("static const Struct_USB_Bridge_Binding kUsbBridges[] = {")
        for usb_port, uart in bridges:
            lines.append(f"    {{{usb_port}U, {_uart_ptr(uart)}}},")
        lines.extend(
            [
                "};",
                "",
                'extern "C" const Struct_USB_Bridge_Binding *BSP_USB_GetBridges(size_t *count)',
                "{",
                "    if (count != nullptr) { *count = sizeof(kUsbBridges) / sizeof(kUsbBridges[0]); }",
                "    return kUsbBridges;",
                "}",
                "",
                'extern "C" bool BSP_USB_IsBridgeUart(const UART_HandleTypeDef *huart)',
                "{",
                "    if (huart == nullptr) { return false; }",
                "    for (size_t i = 0U; i < sizeof(kUsbBridges) / sizeof(kUsbBridges[0]); ++i)",
                "    {",
                "        if (kUsbBridges[i].uart == huart) { return true; }",
                "    }",
                "    return false;",
                "}",
                "",
            ]
        )
    else:
        lines.extend(
            [
                'extern "C" const Struct_USB_Bridge_Binding *BSP_USB_GetBridges(size_t *count)',
                "{",
                "    if (count != nullptr) { *count = 0U; }",
                "    return nullptr;",
                "}",
                "",
                'extern "C" bool BSP_USB_IsBridgeUart(const UART_HandleTypeDef *huart)',
                "{",
                "    (void) huart;",
                "    return false;",
                "}",
                "",
            ]
        )
    return "\n".join(lines)


def _render_board_config_cpp(resolved: ResolvedManifest) -> str:
    p = resolved.peripherals
    imu, usb, flash, adc = (p[k] for k in ("imu_config", "usb_debug_config", "flash_config", "adc_config"))
    channels = [f"&Debug_IMU_Data.{USB_CHANNELS[k]}" for k in usb["channels"]] if p["usb_debug"] else []
    outputs = p["power_outputs"] if p["power"] else []
    rgb = ", ".join(str(v) for v in p["ws2812_rgb"])
    remote = p.get("remote") if isinstance(p.get("remote"), dict) else None
    referee = p.get("referee") if isinstance(p.get("referee"), dict) else None
    vtm = p.get("vtm") if isinstance(p.get("vtm"), dict) else None
    lines = [
        f"// Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        '#include "board_config.h"',
        *(['#include "sys_debug.h"', '#include "dvc_erictool.h"', '',
           'static const volatile float *const usb_channels[] = {' + ', '.join(channels) + '};',
           f'static_assert({len(channels)}U <= ERICTOOL_MAX_CHANNELS);'] if channels else []),
        "",
        "const BoardHardware &BoardConfig_Get(void)",
        "{",
        "    static const BoardHardware hardware{",
        f"        .supercap_bus = {_can_ptr(resolved.supercap_bus)},",
        f"        .imu = {_c_bool(p['imu'])},",
        f"        .flash = {_c_bool(p['flash'])},",
        f"        .adc = {_c_bool(p['adc'])},",
        f"        .power = {_c_bool(p['power'])},",
        f"        .indicators = {_c_bool(p['indicators'])},",
        f"        .dc24_0 = {_c_bool('dc24_0' in outputs)},",
        f"        .dc24_1 = {_c_bool('dc24_1' in outputs)},",
        f"        .dc5 = {_c_bool('dc5' in outputs)},",
        f"        .ws2812 = {_c_bool(resolved.defines['H7_MOD_WS2812'])},",
        f"        .buzzer = {_c_bool(p['buzzer'])},",
        f"        .key = {_c_bool(resolved.defines['H7_MOD_KEY'])},",
        f"        .ws2812_rgb = {{{rgb}}},",
        f"        .buzzer_hz = {p['indicators_config']['buzzer_hz']}U,",
        f"        .usb_debug = {_c_bool(p['usb_debug'])},",
        f"        .imu_tau_accel_s = {float(imu['tau_accel_s'])}f,",
        f"        .imu_rest_min_s = {float(imu['rest_min_s'])}f,",
        f"        .imu_rest_filter_s = {float(imu['rest_filter_s'])}f,",
        f"        .imu_rest_gyro_deg_s = {float(imu['rest_gyro_deg_s'])}f,",
        f"        .imu_rest_accel_m_s2 = {float(imu['rest_accel_m_s2'])}f,",
        f"        .imu_bias_clip_deg_s = {float(imu['bias_clip_deg_s'])}f,",
        f"        .imu_motion_bias = {_c_bool(imu['motion_bias'])},",
        f"        .imu_rest_bias = {_c_bool(imu['rest_bias'])},",
        f"        .usb_period_ms = {1000 // usb['frequency_hz']}U,",
        f"        .usb_channels = {'usb_channels' if channels else 'nullptr'},",
        f"        .usb_channel_count = {len(channels)}U,",
        f"        .flash_memory_mapped = {_c_bool(flash['mode'] == 'memory_mapped')},",
        f"        .flash_timeout_ms = {flash['timeout_ms']}U,",
        f"        .adc_vref_v = {float(adc['vref_v'])}f,",
        f"        .adc_divider_ratio = {float(adc['divider_ratio'])}f,",
        f"        .referee_uart = {_uart_ptr(referee['uart'] if referee else None)},",
        f"        .vtm_uart = {_uart_ptr(vtm['uart'] if vtm else None)},",
        f"        .remote_uart = {_uart_ptr(remote['uart'] if remote else None)},",
        "    };",
        "    return hardware;",
        "}",
        "",
    ]
    return "\n".join(lines)


def _render_board_motors_hpp(resolved: ResolvedManifest) -> str:
    lines = [
        f"// Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        "#pragma once",
        "",
        "#include <cstddef>",
        "",
    ]
    for name in resolved.motors:
        lines.append(f"#define H7_HAS_MOTOR_{name.upper()} 1")
    if resolved.motors:
        lines.append("")
    lines.extend(
        [
            "namespace BoardMotors",
            "{",
            f"inline constexpr std::size_t kCount = {len(resolved.motors)}U;",
        ]
    )
    for name, motor in resolved.motors.items():
        id_lit = f"0x{motor.can_id:02X}U" if motor.driver == "DMMotor" else f"{motor.can_id}U"
        fb_lit = f"0x{motor.feedback_id:03X}U" if motor.feedback_id else "0U"
        lines.extend(
            [
                "",
                f"inline const BoardMotorBinding &{name}()",
                "{",
                "    static const BoardMotorBinding binding{",
                f"        .bus = {_can_ptr(motor.bus)},",
                f"        .id = {id_lit},",
                f"        .feedback_id = {fb_lit},",
                f"        .driver = BoardMotorDriver::{motor.driver},",
                f"        .dji_model = BoardDJIMotorModel::{motor.dji_model},",
                f"        .dji_control_mode = BoardDJIMotorControlMode::{motor.dji_control_mode},",
                f"        .dm_mode = BoardDMMotorMode::{motor.dm_mode},",
                f"        .lk_mode = BoardLKMotorMode::{motor.lk_mode},",
                f"        .robstride_model = BoardRobStrideModel::{motor.robstride_model},",
                "    };",
                "    return binding;",
                "}",
            ]
        )
    lines.extend(["} // namespace BoardMotors", "", "namespace AppMotors", "{"])
    for role, target in resolved.app_motors.items():
        lines.append(f"#define H7_HAS_APP_MOTOR_{role.upper()} 1")
        lines.append(f"inline const BoardMotorBinding &{role}() {{ return BoardMotors::{target}(); }}")
    lines.extend(["} // namespace AppMotors", "", "namespace AppMotorDrivers", "{"])
    for role, target in resolved.app_motors.items():
        lines.append(f"inline constexpr BoardMotorDriver {role} = BoardMotorDriver::{resolved.motors[target].driver};")
    lines.extend(["} // namespace AppMotorDrivers", ""])
    return "\n".join(lines)


def _render_board_tasks_c(resolved: ResolvedManifest) -> str:
    p = resolved.peripherals
    tasks: list[tuple[str, str, str]] = []
    if resolved.usb.stack != "none":
        tasks.append(("TransportTaskHandle", "Transport_Task", "TransportTask_attributes"))
    tasks.append(("CanTxTaskHandle", "Can_Tx_Task", "CanTxTask_attributes"))
    tasks.append(("StatusTaskHandle", "Status_Task", "StatusTask_attributes"))
    if "Tim1msTask" in resolved.auto_deps:
        tasks.append(("TIM_1ms_TaskHandle", "TIM1msTask", "TIM_1ms_Task_attributes"))
    if p["imu"]:
        tasks.append(("BMI088TaskHandle", "BMI088_Task", "BMI088Task_attributes"))
    if "StorageTask" in resolved.auto_deps:
        tasks.append(("StorageTaskHandle", "Storage_Task", "StorageTask_attributes"))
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
    apps = resolved.active_apps
    has_transport = resolved.transport_enabled
    has_supercap = resolved.supercap_bus is not None
    has_robot_cmd = "RobotCmd" in apps
    providers = [resolved.providers[key] for key in APP_ROLES.values() if key in resolved.providers]
    has_keyboard = "KeyboardInput" in apps
    diagnostics = "Diagnostics" in apps
    keyboard_rx = "A2Keyboard" in resolved.transport_receive
    has_client_ui = "ClientUI" in apps
    remote_chassis_tx = has_transport and "ChassisCmd" in resolved.transport_send

    includes = ['"Init.h"', '"cmsis_os2.h"', '"rtos_monitor.hpp"']
    if has_supercap:
        includes.extend(['"board_config.h"', '"super_cap.h"'])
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
    if "BlackBox" in apps:
        includes.append('"BlackBox/BlackBox.hpp"')
    if diagnostics:
        includes.append('"Diagnostics.hpp"')
    if keyboard_rx:
        includes.append('"sentinel_keyboard.hpp"')
    if has_keyboard:
        includes.append('"keyboard_input.hpp"')
    for provider in providers:
        if provider not in resolved.custom_apps:
            includes.append(f'"{provider}.hpp"')
    if has_client_ui:
        includes.append('"ClientUI.hpp"')
    if resolved.custom_apps:
        includes.append("<type_traits>")
    for control in resolved.custom_apps.values():
        includes.append(f'"{control.header}"')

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
    if has_supercap:
        lines.append("    (void)SuperCap_Init(BoardConfig_Get().supercap_bus);")
    if has_transport:
        if resolved.defines["H7_SENTINEL_LINK"]:
            lines.append("    if (!BoardTransport_Init())")
            lines.append("    {")
            if diagnostics:
                lines.append("        Diagnostics_InitFailed();")
            lines.append("        for (;;) osDelay(1000U);")
            lines.append("    }")
        else:
            lines.append("    (void)BoardTransport_Init();")
    if has_robot_cmd:
        lines.append("    static LocalPublisher<GimbalCmd> gimbal_output(MessageCenter::Gimbal_Command_Topic);")
        if remote_chassis_tx:
            lines.append("    static RemotePublisher<ChassisCmd> chassis_output;")
        else:
            lines.append("    static LocalPublisher<ChassisCmd> chassis_output(MessageCenter::Chassis_Command_Topic);")
        lines.append("    static LocalPublisher<ShootCmd> shoot_output(MessageCenter::Shoot_Command_Topic);")
        shoot_flag = "true" if SHOOT_CAPABILITY in resolved.providers else "false"
        lines.extend(
            [
                f"    if (!RobotCmd_Init(gimbal_output.Bind(), chassis_output.Bind(), shoot_output.Bind(), {shoot_flag}))",
                "    {",
                *(["        Diagnostics_InitFailed();"] if diagnostics else []),
                "        for (;;)",
                "        {",
                "            osDelay(1000U);",
                "        }",
                "    }",
                "    if (!RemoteInput_Init()) Diagnostics_InitFailed();" if diagnostics else "    (void)RemoteInput_Init();",
                "    VisionInput_Init();",
            ]
        )

    def custom_init(name: str, control: AppControl) -> None:
        lines.append(f"    static_assert(std::is_same_v<decltype({control.init}()), bool>);")
        lines.append(f"    static_assert(std::is_same_v<decltype({control.update}()), void>);")
        lines.append(f"    const bool app_{name}_initialized = {control.init}();")
        if control.period_ms > 1:
            lines.append(f"    unsigned app_{name}_ticks = 0U;")

    measured: list[str] = []

    def measure(name: str, call: str, custom: bool = False) -> None:
        indent = "            " if custom else "        "
        while name in measured or (not custom and name in resolved.custom_apps):
            name = "Builtin_" + name
        measured.append(name)
        lines.extend([f"{indent}RTOS_BEGIN(app_{name});", f"{indent}{call};",
                      f"{indent}RTOS_APP_END({name});"])

    def custom_update(name: str, control: AppControl) -> None:
        condition = f"app_{name}_initialized"
        if control.period_ms > 1:
            condition += f" && ++app_{name}_ticks >= {control.period_ms}U"
        lines.extend([f"        if ({condition})", "        {"])
        if control.period_ms > 1:
            lines.append(f"            app_{name}_ticks = 0U;")
        measure(name, f"{control.update}()", custom=True)
        lines.append("        }")

    for name, control in resolved.custom_apps.items():
        if control.phase == "input":
            custom_init(name, control)
    for provider in providers:
        if provider in resolved.custom_apps:
            custom_init(provider, resolved.custom_apps[provider])
            if diagnostics:
                lines.append(f"    if (!app_{provider}_initialized) Diagnostics_InitFailed();")
        elif diagnostics:
            lines.append(f"    if (!{provider}_Init()) Diagnostics_InitFailed();")
        else:
            prefix = "" if provider == "Gimbal" else "(void)"
            lines.append(f"    {prefix}{provider}_Init();")
    for name, control in resolved.custom_apps.items():
        if name not in providers and control.phase == "application":
            custom_init(name, control)

    lines.extend(
        [
            "",
            "    for (;;)",
            "    {",
            "        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);",
            "        RTOS_BEGIN(control);",
        ]
    )
    if has_transport:
        measure("BoardTransport", "BoardTransport_Poll()")
    if has_robot_cmd:
        measure("RemoteInput", "RemoteInput_Update()")
        if has_keyboard:
            measure("KeyboardInput", "KeyboardInput_Update()")
        if keyboard_rx:
            measure("SentinelKeyboard", "SentinelKeyboard_Update()")
        measure("VisionInput", "VisionInput_Update()")
        for name, control in resolved.custom_apps.items():
            if control.phase == "input":
                custom_update(name, control)
        measure("RobotCmd", "RobotCmd_Update()")
    for provider in providers:
        if provider in resolved.custom_apps:
            custom_update(provider, resolved.custom_apps[provider])
        else:
            measure(provider, f"{provider}_Update()")
    for name, control in resolved.custom_apps.items():
        if name not in providers and control.phase == "application":
            custom_update(name, control)
    if diagnostics:
        measure("Diagnostics", "Diagnostics_Update()")
    if "BlackBox" in apps:
        measure("BlackBox", "BlackBox::Update()")
    if has_client_ui:
        measure("ClientUI", "ClientUI_Capture()")
    lines.extend(["        RTOS_END(control, 1000U);", "    }", "}", ""])
    if measured:
        start = lines.index('extern "C" void Control_Task(void *argument)')
        lines[start:start] = [
            "#if H7_RTOS_MONITOR", "struct Struct_RtosApps", "{",
            *(f"    Struct_RtosTiming app_{name};" for name in measured),
            "};", 'extern "C" { volatile Struct_RtosApps Debug_RTOS_Apps{}; }', "#endif", "",
        ]
    return "\n".join(lines)


def _render_transport_cpp(resolved: ResolvedManifest) -> str:
    if resolved.defines["H7_SENTINEL_LINK"]:
        return ('#include "transport_config.h"\n\nFDCAN_HandleTypeDef *TransportConfig_Bus(void)\n'
                '{\n    return ' + _can_ptr(resolved.transport_bus) + ';\n}\n')
    rx_msgs = [TRANSPORT_MESSAGES[m] for m in resolved.transport_receive]
    tx_direct_msgs = [
        TRANSPORT_MESSAGES[m] for m in resolved.transport_send if TRANSPORT_MESSAGES[m].tx_mode == "direct"
    ]
    tx_topic_msgs = [
        TRANSPORT_MESSAGES[m] for m in resolved.transport_send if TRANSPORT_MESSAGES[m].tx_mode == "topic"
    ]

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
    mode = ", true" if resolved.transport_fd else ""
    for spec in rx_msgs:
        lines.append(f"TransportRxChannel<{spec.cpp_type}{mode}> rx_{spec.name.lower()};")
    for spec in tx_direct_msgs:
        lines.append(f"TransportDirectTxChannel<{spec.cpp_type}{mode}> tx_{spec.name.lower()};")
    for spec in tx_topic_msgs:
        lines.append(f"TransportTopicTxChannel<{spec.cpp_type}{mode}> tx_{spec.name.lower()};")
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
    elif resolved.transport_fd:
        lines.append("        initialized = BSP_CAN_IsFdEnabled(TransportConfig_Bus());")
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


def create_control_task(root: Path, name: str | None) -> Path:
    resolved = resolve_manifest(root, name)
    resolved.raise_for_errors()
    if resolved.control_source:
        raise ValueError("当前清单已使用手写控制任务")
    path = root / CONTROL_DIR / f"{resolved.name}.cpp"
    if path.parent.resolve() != root.resolve() / CONTROL_DIR:
        raise ValueError(f"{CONTROL_DIR} 不支持符号链接")
    path.parent.mkdir(parents=True, exist_ok=True)
    body = _render_control_task_cpp(resolved).split("\n", 1)[1]
    with path.open("x", encoding="utf-8") as output:
        output.write(f"// Control_Task snapshot of {resolved.name}. Maintain initialization and scheduling here.\n" + body)
    return path


def _render_cmake_fragment(resolved: ResolvedManifest, output_dir: Path, root: Path) -> str:
    gen_posix = output_dir.resolve().as_posix()
    all_sources = [f"${{CMAKE_SOURCE_DIR}}/{src}" for src in resolved.sources]
    all_sources.extend(
        [
            f"{gen_posix}/bsp_generated.cpp",
            f"{gen_posix}/usb_generated.cpp",
            f"{gen_posix}/board_config_generated.cpp",
            f"{gen_posix}/board_tasks_generated.c",
            f"${{CMAKE_SOURCE_DIR}}/{resolved.control_source}" if resolved.control_source
            else f"{gen_posix}/control_task_generated.cpp",
        ]
    )
    if resolved.transport_enabled:
        all_sources.append(f"{gen_posix}/transport_generated.cpp")

    lines = [
        f"# Generated by qyg from Config/modules/{resolved.name}.yaml. Do not edit.",
        f'set(H7_ACTIVE_MANIFEST "{resolved.name}")',
        f'set(H7_ROBOT_PARAMS "${{CMAKE_SOURCE_DIR}}/{resolved.params_rel}")',
        f'set(H7_USB_STACK "{resolved.usb.stack}")',
        *(f'set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS '
          f'"${{CMAKE_SOURCE_DIR}}/{module_dir(name)}/module.yaml")' for name in resolved.custom_apps),
        "set(H7_CUSTOM_CONFIG_HEADERS",
        *(f'    "{gen_posix}/{section}_config_values.hpp"' for section in custom_param_apps(root)),
        ")",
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
    import qyg_bsp

    resolved = resolve_manifest(root, name)
    if resolved.has_errors:
        return resolved

    if output_dir.resolve() == (root / CONTROL_DIR).resolve():
        raise ValueError(f"不能将生成文件写入手写控制任务目录 {CONTROL_DIR}")
    control = output_dir / "control_task_generated.cpp"
    if control.exists() and not control.read_bytes().startswith(b"// Generated by qyg from Config/modules/"):
        raise ValueError(f"拒绝覆盖或移除非 QYG 生成的控制任务: {control}")

    output_dir.mkdir(parents=True, exist_ok=True)
    bsp_inv = qyg_bsp.parse_bsp_inventory(root, manifest_name=resolved.name)
    _write_changed(output_dir / "bsp_generated.h", qyg_bsp.render_bsp_generated_h(bsp_inv))
    _write_changed(output_dir / "bsp_generated.cpp", qyg_bsp.render_bsp_generated_cpp(bsp_inv))
    _write_changed(output_dir / "usb_generated.h", _render_usb_generated_h(resolved))
    _write_changed(output_dir / "usb_generated.cpp", _render_usb_generated_cpp(resolved))
    _write_changed(output_dir / "board_config_generated.cpp", _render_board_config_cpp(resolved))
    _write_changed(output_dir / "board_motors_generated.hpp", _render_board_motors_hpp(resolved))
    _write_changed(output_dir / "board_tasks_generated.c", _render_board_tasks_c(resolved))
    if resolved.control_source:
        control.unlink(missing_ok=True)
    else:
        _write_changed(control, _render_control_task_cpp(resolved))

    udev_out = output_dir / "99-h7-usb.rules"
    if resolved.usb.stack != "none":
        _write_changed(udev_out, render_usb_udev_rules(resolved.usb, resolved.name))
    elif udev_out.exists():
        udev_out.unlink()

    transport_out = output_dir / "transport_generated.cpp"
    if resolved.transport_enabled:
        _write_changed(transport_out, _render_transport_cpp(resolved))
    elif transport_out.exists():
        transport_out.unlink()

    _write_changed(output_dir / "h7_modules.cmake", _render_cmake_fragment(resolved, output_dir, root))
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
        gen_dir / "bsp_generated.h",
        gen_dir / "bsp_generated.cpp",
        gen_dir / "usb_generated.h",
        gen_dir / "usb_generated.cpp",
        gen_dir / "board_config_generated.cpp",
        gen_dir / "board_motors_generated.hpp",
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
    import qyg_bsp

    if resolved.has_errors:
        return "invalid", []
    cmake_path = gen_dir / "h7_modules.cmake"
    if not cmake_path.is_file():
        return "missing", ["h7_modules.cmake"]

    bsp_inv = qyg_bsp.parse_bsp_inventory(root, manifest_name=resolved.name)
    expected_files: dict[str, str] = {
        "bsp_generated.h": qyg_bsp.render_bsp_generated_h(bsp_inv),
        "bsp_generated.cpp": qyg_bsp.render_bsp_generated_cpp(bsp_inv),
        "usb_generated.h": _render_usb_generated_h(resolved),
        "usb_generated.cpp": _render_usb_generated_cpp(resolved),
        "board_config_generated.cpp": _render_board_config_cpp(resolved),
        "board_motors_generated.hpp": _render_board_motors_hpp(resolved),
        "board_tasks_generated.c": _render_board_tasks_c(resolved),
        "h7_modules.cmake": _render_cmake_fragment(resolved, gen_dir, root),
    }
    changed: list[str] = []
    if not resolved.control_source:
        expected_files["control_task_generated.cpp"] = _render_control_task_cpp(resolved)
    elif (gen_dir / "control_task_generated.cpp").exists():
        changed.append("control_task_generated.cpp")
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


def _format_motor_summary(m: MotorSpec) -> str:
    if m.driver == "DMMotor":
        return f"{m.driver} ({m.dm_mode}) id=0x{m.can_id:02X} fb=0x{m.feedback_id:03X}"
    if m.driver == "DJIMotor":
        mode_part = f"/{m.dji_control_mode}" if m.dji_model == "GM6020" else ""
        return f"{m.driver} ({m.dji_model}{mode_part}) id={m.can_id}"
    if m.driver == "LKMotor":
        return f"{m.driver} ({m.lk_mode}) id={m.can_id}"
    if m.driver == "RobStrideMotor":
        return f"{m.driver} ({m.robstride_model}) id={m.can_id} host=0x{m.feedback_id:02X}"
    return f"{m.driver} id={m.can_id}"


def print_manifest_list(root: Path, name: str | None = None) -> int:
    resolved = resolve_manifest(root, name)
    available = list_manifest_names(root)
    print(f"Active manifest: {resolved.name} ({_rel_posix(resolved.path, root)})")
    print(f"Params file:     {resolved.params_rel}")
    print(f"Control task:    {resolved.control_source or 'generated'}")
    if "RobotCmd" in resolved.active_apps:
        print(f"Input policy:    {resolved.input_policy or DEFAULT_INPUT_POLICY}")
    if available:
        print(f"Available:       {', '.join(available)}")

    print(f"Built-in apps:   {', '.join(APP_MODULES)}")
    custom_names = sorted(app_registry(root).keys() - APP_MODULES.keys())
    print(f"Custom apps:     {', '.join(custom_names) or '(无)'}")

    print("Peripherals:")
    p = resolved.peripherals
    onboard = [k for k in ONBOARD_BOOL_FIELDS if p.get(k)]
    print(f"  onboard:         {', '.join(onboard) or '(无)'}")
    usb = resolved.usb
    if usb.stack == "none":
        usb_desc = "未启用 (none)"
    else:
        port_parts = [
            f"{pt.id}:{pt.role}({pt.uart})" if pt.uart else f"{pt.id}:{pt.role}"
            for pt in usb.ports
        ]
        usb_desc = (
            f"{usb.stack} ({len(usb.ports)} 端口: {', '.join(port_parts) or '无'}; "
            f"IN {usb.in_eps_used}/{USB_MAX_IN_EPS}, OUT {usb.out_eps_used}/{USB_MAX_OUT_EPS}, "
            f"FIFO {usb.fifo_words_used}/{USB_DWC2_FIFO_WORDS_MAX}w)"
        )
    print(f"  usb:             {usb_desc}")
    remote = p.get("remote") if isinstance(p.get("remote"), dict) else None
    referee = p.get("referee") if isinstance(p.get("referee"), dict) else None
    vtm = p.get("vtm") if isinstance(p.get("vtm"), dict) else None
    ref_proto = p.get("referee_protocol", 2026)
    remote_desc = f"{remote['uart']} ({remote['protocol']})" if remote else "未启用"
    referee_desc = f"{referee['uart']} (RM{ref_proto})" if referee else "未启用"
    vtm_desc = (
        f"{vtm['uart']} ({'新图传 921600' if vtm.get('type') == 'new' else '老图传 115200'}, RM{ref_proto})"
        if vtm
        else "未启用"
    )
    print(f"  remote:          {remote_desc}")
    print(f"  referee:         {referee_desc}")
    print(f"  vtm:             {vtm_desc}")
    print(f"  supercap:        {resolved.supercap_bus or '未启用'}")
    if resolved.transport_enabled:
        print(
            f"  board_transport: bus={resolved.transport_bus}, "
            f"send={resolved.transport_send}, receive={resolved.transport_receive}, "
            f"format={'CAN-FD' if resolved.transport_fd else 'Classic CAN'}"
        )
    else:
        print("  board_transport: 未启用")
    ext_buses = [b for b in VALID_CAN_BUSES if resolved.can_extended_effective.get(b)]
    print(f"  can_extended:    {', '.join(ext_buses) or '全部关闭'}")

    print("Motors:")
    if resolved.motors:
        for bus in VALID_CAN_BUSES:
            on_bus = [m for m in resolved.motors.values() if m.bus == bus]
            if not on_bus:
                continue
            print(f"  [{bus}]")
            for m in on_bus:
                print(f"    - {m.name:<22} {_format_motor_summary(m)}")
    else:
        print("  (无)")

    if resolved.motor_bindings:
        print("Motor bindings:")
        for role, target in resolved.motor_bindings.items():
            print(f"  {role} -> {target}")

    print("Apps:")
    if resolved.manual_apps:
        for app in resolved.manual_apps:
            custom = resolved.custom_apps.get(app)
            desc = APP_MODULES[app].description if app in APP_MODULES else "自定义应用"
            if custom:
                desc += f"（{custom.period_ms} ms）"
                if custom.phase == "input":
                    desc += " 输入阶段"
            for capability, provider in resolved.providers.items():
                if provider == app:
                    desc += f" 提供 {capability}"
            print(f"  - {app:<16} {desc}")
    else:
        print("  (无)")

    print("Motor drivers:")
    if resolved.active_drivers:
        for drv in sorted(resolved.active_drivers):
            sources = []
            if drv in resolved.auto_drivers:
                sources.append("auto")
            if drv in resolved.manual_drivers:
                sources.append("manual")
            print(f"  - {drv:<16} ({'+'.join(sources)}) {MOTOR_DRIVERS[drv].description}")
    else:
        print("  (无)")

    print("Auto dependencies:")
    auto_all = [*resolved.auto_apps, *resolved.auto_deps]
    if auto_all:
        for dep in auto_all:
            tag = "app" if dep in resolved.auto_apps else "base"
            print(f"  - {dep:<16} ({tag})")
    else:
        print("  (无)")

    if resolved.diagnostics:
        print("Diagnostics:")
        for d in resolved.diagnostics:
            print(f"  {d.location}: {d.severity}: {d.message}")
    return 1 if resolved.has_errors else 0
