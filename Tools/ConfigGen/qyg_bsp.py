#!/usr/bin/env python3
"""Parse CubeMX H7_BSP.ioc to generate BSP instance tables, validate DMA/NVIC, and inspect BSP topology."""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
import re

IOC_NAME = "H7_BSP.ioc"
FREERTOS_CONFIG_REL = Path("Core/Inc/FreeRTOSConfig.h")
DEFAULT_MAX_SYSCALL_PRIO = 5

ALL_DMA_STREAMS = tuple(
    f"DMA{ctrl}_Stream{idx}" for ctrl in (1, 2) for idx in range(8)
)

# Approximate .dma_buffer sizes matching Struct_*_Manage_Object layouts (32-byte aligned).
UART_MANAGE_OBJECT_EST_BYTES = 1632
SPI_MANAGE_OBJECT_EST_BYTES = 1088
ADC_MANAGE_OBJECT_EST_BYTES = 288
OSPI_MANAGE_OBJECT_EST_BYTES = 1088


def _natural_key(text: str) -> tuple[tuple[int, int | str], ...]:
    parts = re.split(r"(\d+)", text)
    return tuple((0, int(p)) if p.isdigit() else (1, p) for p in parts if p)


@dataclass(frozen=True)
class IrqInfo:
    name: str
    enabled: bool
    preempt_priority: int | None
    sub_priority: int | None


@dataclass(frozen=True)
class DmaBinding:
    request: str
    stream: str
    direction: str
    mode: str
    priority: str
    irq: IrqInfo
    mem_alignment: str
    periph_alignment: str
    mem_inc: str
    periph_inc: str


@dataclass(frozen=True)
class UartBspInfo:
    name: str
    handle: str
    baud_rate: int
    rx_dma: DmaBinding | None
    tx_dma: DmaBinding | None
    irq: IrqInfo
    managed: bool
    bound_to: str | None = None
    role_errors: dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class SpiBspInfo:
    name: str
    handle: str
    mode: str
    direction: str
    baud_rate: str
    rx_dma: DmaBinding | None
    tx_dma: DmaBinding | None
    irq: IrqInfo


@dataclass(frozen=True)
class OspiBspInfo:
    name: str      # e.g. OCTOSPI2
    bsp_name: str  # e.g. OSPI2
    handle: str    # e.g. hospi2
    irq: IrqInfo


@dataclass(frozen=True)
class AdcBspInfo:
    name: str
    handle: str
    conversion_mode: str
    dma: DmaBinding | None


@dataclass(frozen=True)
class FdcanBspInfo:
    name: str
    handle: str
    frame_format: str
    ram_offset: int
    ram_words: int
    it0_irq: IrqInfo
    it1_irq: IrqInfo


@dataclass
class BspInventory:
    ioc_present: bool
    priority_group: str
    max_syscall_priority: int
    uarts: list[UartBspInfo] = field(default_factory=list)
    spis: list[SpiBspInfo] = field(default_factory=list)
    ospis: list[OspiBspInfo] = field(default_factory=list)
    adcs: list[AdcBspInfo] = field(default_factory=list)
    fdcans: list[FdcanBspInfo] = field(default_factory=list)
    irqs: dict[str, IrqInfo] = field(default_factory=dict)
    dma_streams: dict[str, list[DmaBinding]] = field(default_factory=dict)
    estimated_ram_dma_bytes: int = 0
    binding_errors: list[str] = field(default_factory=list)
    onboard: dict[str, str] = field(default_factory=dict)
    usb_clock: str = ""


def read_max_syscall_priority(root: Path) -> int:
    cfg_path = root / FREERTOS_CONFIG_REL
    if not cfg_path.is_file():
        return DEFAULT_MAX_SYSCALL_PRIO
    text = cfg_path.read_text(encoding="utf-8", errors="replace")
    m = re.search(r"#define\s+configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY\s+(\d+)", text)
    return int(m.group(1)) if m else DEFAULT_MAX_SYSCALL_PRIO


def _parse_ioc_props(ioc_path: Path) -> dict[str, str]:
    props: dict[str, str] = {}
    for raw in ioc_path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        props[key.strip()] = value.strip()
    return props


def _parse_irqs(props: dict[str, str]) -> dict[str, IrqInfo]:
    irqs: dict[str, IrqInfo] = {}
    for key, val in props.items():
        if not key.startswith("NVIC.") or not key.endswith("_IRQn"):
            continue
        irq_name = key.removeprefix("NVIC.")
        # CubeMX escapes colons as "\:" in .ioc
        parts = val.replace("\\:", ":").split(":")
        enabled = len(parts) >= 1 and parts[0].strip().lower() == "true"
        preempt = int(parts[1]) if len(parts) >= 2 and re.fullmatch(r"\d+", parts[1].strip()) else None
        sub = int(parts[2]) if len(parts) >= 3 and re.fullmatch(r"\d+", parts[2].strip()) else None
        irqs[irq_name] = IrqInfo(
            name=irq_name,
            enabled=enabled,
            preempt_priority=preempt,
            sub_priority=sub,
        )
    return irqs


def _irq_for(irqs: dict[str, IrqInfo], irq_name: str) -> IrqInfo:
    return irqs.get(irq_name, IrqInfo(name=irq_name, enabled=False, preempt_priority=None, sub_priority=None))


def _uart_handle(name: str) -> str:
    m = re.fullmatch(r"U(?:S)?ART(\d+)", name)
    return f"huart{m.group(1)}" if m else name.lower()


def _spi_handle(name: str) -> str:
    return f"hspi{name.removeprefix('SPI')}"


def _adc_handle(name: str) -> str:
    return f"hadc{name.removeprefix('ADC')}"


def _ospi_bsp_and_handle(name: str) -> tuple[str, str]:
    idx = name.removeprefix("OCTOSPI")
    return f"OSPI{idx}", f"hospi{idx}"


def _fdcan_ram_words(props: dict[str, str], ip: str) -> tuple[int, int]:
    size_words = {
        "FDCAN_DATA_BYTES_8": 2,
        "FDCAN_DATA_BYTES_12": 3,
        "FDCAN_DATA_BYTES_16": 4,
        "FDCAN_DATA_BYTES_20": 5,
        "FDCAN_DATA_BYTES_24": 6,
        "FDCAN_DATA_BYTES_32": 8,
        "FDCAN_DATA_BYTES_48": 12,
        "FDCAN_DATA_BYTES_64": 16,
    }

    def _i(field_name: str) -> int:
        raw = props.get(f"{ip}.{field_name}", "0")
        return int(raw) if re.fullmatch(r"\d+", raw) else 0

    def _dw(field_name: str) -> int:
        return size_words.get(props.get(f"{ip}.{field_name}", "FDCAN_DATA_BYTES_8"), 2)

    offset = _i("MessageRAMOffset")
    words = (
        _i("StdFiltersNbr") * 1
        + _i("ExtFiltersNbr") * 2
        + _i("RxFifo0ElmtsNbr") * (2 + _dw("RxFifo0ElmtSize"))
        + _i("RxFifo1ElmtsNbr") * (2 + _dw("RxFifo1ElmtSize"))
        + _i("RxBuffersNbr") * (2 + _dw("RxBufferSize"))
        + _i("TxEventsNbr") * 2
        + (_i("TxBuffersNbr") + _i("TxFifoQueueElmtsNbr")) * (2 + _dw("TxElmtSize"))
    )
    return offset, words


UART_BAUD = {"remote": 100000, "referee": 115200, "vtm": 115200, "vtm_new": 921600}


def _uart_limits(props: dict[str, str], uart: str, rx_dma: bool, tx_dma: bool) -> dict[str, str]:
    """Read the CubeMX line settings without reconfiguring the peripheral."""
    if not rx_dma:
        return {role: "未配置 RX DMA" for role in ("remote", "referee", "vtm", "vtm_new", "usb_bridge")}
    errors = {}
    if not tx_dma:
        errors["referee"] = "未配置 TX DMA"
        errors["usb_bridge"] = "未配置 TX DMA"
    mode = props.get(f"{uart}.Mode", "MODE_TX_RX").removeprefix("UART_")
    is_8n1 = all(props.get(f"{uart}.{key}", default).removeprefix("UART_") == default
                 for key, default in (("WordLength", "WORDLENGTH_8B"), ("Parity", "PARITY_NONE"), ("StopBits", "STOPBITS_1")))
    for role in ("referee", "vtm", "vtm_new"):
        baud = UART_BAUD[role]
        modes = ("MODE_TX_RX",) if role == "referee" else ("MODE_RX", "MODE_TX_RX")
        if not is_8n1 or props.get(f"{uart}.BaudRate", "115200") != str(baud) or mode not in modes:
            direction = "TX + RX" if role == "referee" else "RX"
            errors.setdefault(role, f"请在 CubeMX 配置 {baud} baud、8N1、{direction} 并重新生成代码")
    if (props.get(f"{uart}.BaudRate") != str(UART_BAUD["remote"])
            or props.get(f"{uart}.WordLength") not in ("WORDLENGTH_9B", "UART_WORDLENGTH_9B")
            or props.get(f"{uart}.Parity") not in ("PARITY_EVEN", "UART_PARITY_EVEN")
            or props.get(f"{uart}.StopBits") not in ("STOPBITS_2", "UART_STOPBITS_2")
            or props.get(f"{uart}.Mode", "MODE_TX_RX") not in ("MODE_RX", "MODE_TX_RX", "UART_MODE_RX", "UART_MODE_TX_RX")):
        errors["remote"] = "不符合 S.BUS 接收要求，须为 100000 baud、9 位字长含偶校验、2 停止位并启用 RX。"
    return errors


def timer_value(value: str) -> int | None:
    # CubeMX emits e.g. 240-1, 239 or 239U. Do not evaluate arbitrary C expressions.
    m = re.fullmatch(r"\s*(\d+)[uUlL]*\s*(?:-\s*(\d+)[uUlL]*)?\s*", value)
    return int(m[1]) - int(m[2] or 0) if m else None


def onboard_bindings(props: dict[str, str]) -> dict[str, str]:
    """Use functional GPIO labels, not a peripheral number, to follow a CubeMX remap."""
    ips = {v for k, v in props.items() if re.fullmatch(r"Mcu\.IP\d+", k)}
    labels = {k.removesuffix(".GPIO_Label"): v for k, v in props.items() if k.endswith(".GPIO_Label")}

    def signal(label: str) -> str:
        pins = [pin for pin, name in labels.items() if name == label]
        # The original MC-02 board has an unlabelled PB15 buzzer.
        if not pins and label == "BUZZER__PWM" and "PB15" not in labels:
            pins = ["PB15"]
        return props.get(f"{pins[0]}.Signal", "") if len(pins) == 1 else ""

    result = {}
    for role, label in (("imu", "BMI088_RX__SPI_MOSI"), ("ws2812", "WS2812_RX__SPI_MOSI")):
        match = re.fullmatch(r"(SPI\d+)_MOSI", signal(label))
        if match and match[1] in ips:
            result[role] = match[1]
    for role, label in (("heater", "HEATER__PWM"), ("buzzer", "BUZZER__PWM")):
        match = re.fullmatch(r"(?:S_)?(TIM\d+)_CH([1-4])", signal(label))
        if match and match[1] in ips:
            result[role] = f"{match[1]}_CH{match[2]}"
    return result


def device_binding_errors(props: dict[str, str], peripherals: dict[str, object]) -> list[str]:
    errors = []
    bindings = onboard_bindings(props)
    indicators = peripherals.get("indicator_devices", []) if peripherals.get("indicators") else []
    if peripherals.get("imu"):
        spi = bindings.get("imu")
        for label, line in (("BMI088_CLK__SPI_CLK", "SCK"), ("BMI088_TX__SPI_MISO", "MISO")):
            if not spi or not any(v == label and props.get(k.replace(".GPIO_Label", ".Signal")) == f"{spi}_{line}"
                                  for k, v in props.items() if k.endswith(".GPIO_Label")):
                errors.append(f"peripherals.imu 需要 CubeMX 将 {label} 和 BMI088_RX__SPI_MOSI 绑定到同一 SPI")
        if "heater" not in bindings:
            errors.append("peripherals.imu 需要 CubeMX HEATER__PWM 通道")
    if peripherals.get("imu") and "ws2812" in indicators and bindings.get("imu") == bindings.get("ws2812"):
        errors.append("peripherals.imu 与 WS2812 不能使用同一 SPI。")
    for role, enabled in (("imu", peripherals.get("imu")), ("ws2812", "ws2812" in indicators)):
        if enabled and role in bindings:
            spi = bindings[role]
            if props.get(f"{spi}.Mode") != "SPI_MODE_MASTER" or props.get(f"{spi}.DataSize") != "SPI_DATASIZE_8BIT":
                errors.append(f"{role} 要求 {spi} 为 8 位 SPI 主机。")
            if role == "imu" and props.get(f"{spi}.Direction") != "SPI_DIRECTION_2LINES":
                errors.append(f"BMI088 要求 {spi} 使用双线全双工。")
    if "ws2812" in indicators and "ws2812" not in bindings:
        errors.append("peripherals.indicators 需要 CubeMX WS2812_RX__SPI_MOSI")
    buzzer = peripherals.get("buzzer", "buzzer" in indicators)
    if buzzer and "buzzer" not in bindings:
        errors.append("蜂鸣器需要 CubeMX BUZZER__PWM 通道")
    for role, enabled in (("buzzer", buzzer), ("heater", peripherals.get("imu"))):
        if not enabled or role not in bindings:
            continue
        timer, channel = bindings[role].split("_CH")
        if not any(k.startswith(f"{timer}.Channel-PWM") and v == f"TIM_CHANNEL_{channel}" for k, v in props.items()):
            errors.append(f"{bindings[role]} 未配置为 PWM，请检查 {role} 引脚。")
        if timer in ("TIM4", "TIM5", props.get("NVIC.TimeBaseIP")) or (role == "buzzer" and timer == bindings.get("heater", "").split("_")[0]):
            errors.append(f"{role} 不可与调度、时基或加热器共用 {timer}。")
        if role == "buzzer":
            clock = "Tim2" if timer in ("TIM1", "TIM8", "TIM15", "TIM16", "TIM17") else "Tim1"
            psc = timer_value(props.get(f"{timer}.Prescaler", "0"))
            if psc is None or psc < 0 or props.get(f"RCC.{clock}OutputFreq_Value") != str(1000000 * (psc + 1)):
                errors.append(f"蜂鸣器 {timer} 需要 1 MHz 计数频率，请核对 CubeMX Prescaler。")
    for key, irq in (("imu", "EXTI15_10_IRQn"), ("flash", "OCTOSPI2_IRQn")):
        if peripherals.get(key) and not props.get(f"NVIC.{irq}", "").startswith("true"):
            errors.append(f"peripherals.{key} 需要开启 {irq}。")
    usb = peripherals.get("usb")
    usb_stack = usb.get("stack") if isinstance(usb, dict) else ("st_usb" if peripherals.get("usb_debug") else "none")
    if usb_stack != "none" and not props.get("NVIC.OTG_HS_IRQn", "").startswith("true"):
        errors.append(f"peripherals.usb ({usb_stack}) 需要开启 OTG_HS_IRQn。")
    if usb_stack == "cherryusb":
        if props.get("RCC.USBCLockSelection") not in ("RCC_USBCLKSOURCE_HSI48", "RCC_USBCLKSOURCE_PLL", "RCC_USBCLKSOURCE_PLL3") or props.get("RCC.USBFreq_Value") != "48000000":
            errors.append("peripherals.usb 需要在 CubeMX 选择有效的 48 MHz USB 时钟")
    if peripherals.get("adc") and props.get("ADC1.ConversionDataManagement") != "ADC_CONVERSIONDATA_DMA_CIRCULAR":
        errors.append("板载电源采样要求 ADC1.ConversionDataManagement=ADC_CONVERSIONDATA_DMA_CIRCULAR。")
    requests = {v for k, v in props.items() if re.fullmatch(r"Dma\.Request\d+", k)}
    for role in ("remote", "referee", "vtm"):
        device = peripherals.get(role)
        if isinstance(device, dict) and device.get("uart"):
            uart = device["uart"]
            profile = "vtm_new" if role == "vtm" and device.get("type") == "new" else role
            reason = _uart_limits(props, uart, f"{uart}_RX" in requests, f"{uart}_TX" in requests).get(profile)
            if reason:
                errors.append(f"peripherals.{role}.uart {uart} {reason}")
    if isinstance(usb, dict) and isinstance(usb.get("ports"), list):
        for port in usb["ports"]:
            if isinstance(port, dict) and port.get("role") == "uart_bridge" and isinstance(port.get("uart"), str):
                uart = port["uart"]
                reason = _uart_limits(props, uart, f"{uart}_RX" in requests, f"{uart}_TX" in requests).get("usb_bridge")
                if reason:
                    errors.append(f"peripherals.usb.ports[{port.get('id', '?')}].uart {uart} {reason}")
    return errors


def parse_bsp_inventory(root: Path, manifest_name: str | None = None, *, inspect: bool = False) -> BspInventory:
    ioc_path = root / IOC_NAME
    max_sys_prio = read_max_syscall_priority(root)
    if not ioc_path.is_file():
        return BspInventory(
            ioc_present=False,
            priority_group="",
            max_syscall_priority=max_sys_prio,
        )

    props = _parse_ioc_props(ioc_path)
    irqs = _parse_irqs(props)
    ips = sorted(
        {v for k, v in props.items() if re.fullmatch(r"Mcu\.IP\d+", k) and v},
        key=_natural_key,
    )

    dma_by_req: dict[str, DmaBinding] = {}
    dma_streams: dict[str, list[DmaBinding]] = {s: [] for s in ALL_DMA_STREAMS}
    for key, req_name in sorted(props.items()):
        m = re.fullmatch(r"Dma\.Request(\d+)", key)
        if not m or not req_name:
            continue
        idx = m.group(1)
        prefix = f"Dma.{req_name}.{idx}."
        stream = props.get(prefix + "Instance", "")
        binding = DmaBinding(
            request=req_name,
            stream=stream,
            direction=props.get(prefix + "Direction", ""),
            mode=props.get(prefix + "Mode", ""),
            priority=props.get(prefix + "Priority", ""),
            irq=_irq_for(irqs, f"{stream}_IRQn") if stream else IrqInfo("", False, None, None),
            mem_alignment=props.get(prefix + "MemDataAlignment", ""),
            periph_alignment=props.get(prefix + "PeriphDataAlignment", ""),
            mem_inc=props.get(prefix + "MemInc", ""),
            periph_inc=props.get(prefix + "PeriphInc", ""),
        )
        dma_by_req[req_name] = binding
        if stream:
            dma_streams.setdefault(stream, []).append(binding)

    # Optional overlay: which peripheral in the active manifest uses each UART
    uart_usage: dict[str, str] = {}
    import qyg_modules

    resolved = qyg_modules.resolve_manifest(root, manifest_name)
    if inspect or manifest_name is not None:
        resolved.raise_for_errors()
    for role in ("remote", "referee", "vtm"):
        entry = resolved.peripherals.get(role)
        if isinstance(entry, dict) and isinstance(entry.get("uart"), str):
            uart_usage[entry["uart"]] = role
    for port in resolved.usb.ports:
        if port.role == "uart_bridge" and port.uart:
            uart_usage[port.uart] = f"usb:{port.id}"

    uarts: list[UartBspInfo] = []
    spis: list[SpiBspInfo] = []
    ospis: list[OspiBspInfo] = []
    adcs: list[AdcBspInfo] = []
    fdcans: list[FdcanBspInfo] = []

    for ip in ips:
        if re.fullmatch(r"U(?:S)?ART\d+", ip):
            raw_baud = props.get(f"{ip}.BaudRate", "115200")
            baud = int(raw_baud) if re.fullmatch(r"\d+", raw_baud) else 115200
            rx_dma = dma_by_req.get(f"{ip}_RX")
            tx_dma = dma_by_req.get(f"{ip}_TX")
            uarts.append(
                UartBspInfo(
                    name=ip,
                    handle=_uart_handle(ip),
                    baud_rate=baud,
                    rx_dma=rx_dma,
                    tx_dma=tx_dma,
                    irq=_irq_for(irqs, f"{ip}_IRQn"),
                    managed=bool(rx_dma or tx_dma),
                    bound_to=uart_usage.get(ip),
                    role_errors=_uart_limits(props, ip, rx_dma is not None, tx_dma is not None),
                )
            )
        elif re.fullmatch(r"SPI\d+", ip):
            spis.append(
                SpiBspInfo(
                    name=ip,
                    handle=_spi_handle(ip),
                    mode=props.get(f"{ip}.Mode", ""),
                    direction=props.get(f"{ip}.Direction", ""),
                    baud_rate=props.get(f"{ip}.CalculateBaudRate", ""),
                    rx_dma=dma_by_req.get(f"{ip}_RX"),
                    tx_dma=dma_by_req.get(f"{ip}_TX"),
                    irq=_irq_for(irqs, f"{ip}_IRQn"),
                )
            )
        elif re.fullmatch(r"OCTOSPI\d+", ip):
            bsp_name, handle = _ospi_bsp_and_handle(ip)
            ospis.append(
                OspiBspInfo(
                    name=ip,
                    bsp_name=bsp_name,
                    handle=handle,
                    irq=_irq_for(irqs, f"{ip}_IRQn"),
                )
            )
        elif re.fullmatch(r"ADC\d+", ip):
            adcs.append(
                AdcBspInfo(
                    name=ip,
                    handle=_adc_handle(ip),
                    conversion_mode=props.get(f"{ip}.ConversionDataManagement", ""),
                    dma=dma_by_req.get(ip),
                )
            )
        elif re.fullmatch(r"FDCAN\d+", ip):
            offset, words = _fdcan_ram_words(props, ip)
            fdcans.append(
                FdcanBspInfo(
                    name=ip,
                    handle=f"hfdcan{ip.removeprefix('FDCAN')}",
                    frame_format=props.get(f"{ip}.FrameFormat", "FDCAN_FRAME_CLASSIC"),
                    ram_offset=offset,
                    ram_words=words,
                    it0_irq=_irq_for(irqs, f"{ip}_IT0_IRQn"),
                    it1_irq=_irq_for(irqs, f"{ip}_IT1_IRQn"),
                )
            )

    managed_uart_count = sum(1 for u in uarts if u.managed)
    est_bytes = (
        managed_uart_count * UART_MANAGE_OBJECT_EST_BYTES
        + len(spis) * SPI_MANAGE_OBJECT_EST_BYTES
        + len(adcs) * ADC_MANAGE_OBJECT_EST_BYTES
        + len(ospis) * OSPI_MANAGE_OBJECT_EST_BYTES
    )

    return BspInventory(
        ioc_present=True,
        onboard=onboard_bindings(props),
        usb_clock=props.get("RCC.USBCLockSelection", ""),
        priority_group=props.get("NVIC.PriorityGroup", ""),
        max_syscall_priority=max_sys_prio,
        uarts=uarts,
        spis=spis,
        ospis=ospis,
        adcs=adcs,
        fdcans=fdcans,
        irqs=irqs,
        dma_streams=dma_streams,
        estimated_ram_dma_bytes=est_bytes,
        binding_errors=device_binding_errors(props, resolved.peripherals) if inspect else [],
    )


def validate_bsp_dma_and_nvic(inventory: BspInventory) -> list[tuple[str, str, str]]:
    """Check DMA bindings, directions, modes, NVIC enablement, and FreeRTOS priority."""
    diags: list[tuple[str, str, str]] = []
    if not inventory.ioc_present:
        return diags
    for msg in inventory.binding_errors:
        diags.append(("error", IOC_NAME, msg))

    max_prio = inventory.max_syscall_priority
    if inventory.priority_group and inventory.priority_group != "NVIC_PRIORITYGROUP_4":
        diags.append(
            (
                "error",
                IOC_NAME,
                f"NVIC.PriorityGroup 为 {inventory.priority_group}，FreeRTOS 需要 NVIC_PRIORITYGROUP_4。",
            )
        )

    def _check_rtos_prio(irq: IrqInfo, owner_label: str) -> None:
        if irq.enabled and irq.preempt_priority is not None and irq.preempt_priority < max_prio:
            diags.append(
                (
                    "error",
                    IOC_NAME,
                    f"{owner_label} 中断 {irq.name} 抢占优先级为 {irq.preempt_priority}，"
                    f"高于 FreeRTOS configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY ({max_prio})，回调访问 RTOS/BSP 时会触发断言。",
                )
            )

    def _check_dma_layout(dma: DmaBinding, width: str = "BYTE") -> None:
        expected = "DMA_MEMORY_TO_PERIPH" if dma.request.endswith("_TX") else "DMA_PERIPH_TO_MEMORY"
        if dma.direction != expected:
            diags.append(
                ("error", IOC_NAME, f"{dma.request} DMA 方向为 {dma.direction or '未配置'}，要求 {expected}。")
            )
        if dma.mem_alignment != f"DMA_MDATAALIGN_{width}" or dma.periph_alignment != f"DMA_PDATAALIGN_{width}":
            diags.append(("error", IOC_NAME, f"{dma.request} DMA 内存和外设的数据宽度均须为 {width}。"))
        if dma.mem_inc != "DMA_MINC_ENABLE" or dma.periph_inc != "DMA_PINC_DISABLE":
            diags.append(("error", IOC_NAME, f"{dma.request} DMA 必须开启内存地址递增、关闭外设地址递增。"))

    for u in inventory.uarts:
        if u.rx_dma:
            _check_dma_layout(u.rx_dma)
            if not u.irq.enabled:
                diags.append(
                    ("error", IOC_NAME, f"{u.name} 配置了 RX DMA ({u.rx_dma.stream})，但未开启 {u.irq.name}（IDLE 接收必需）。")
                )
            if not u.rx_dma.irq.enabled:
                diags.append(
                    ("error", IOC_NAME, f"{u.name} RX DMA ({u.rx_dma.stream}) 未开启 {u.rx_dma.irq.name}。")
                )
            if u.rx_dma.mode and u.rx_dma.mode != "DMA_NORMAL":
                diags.append(
                    ("error", IOC_NAME, f"{u.name} RX DMA 模式为 {u.rx_dma.mode}，BSP ReceiveToIdle 双缓冲要求 DMA_NORMAL。")
                )
            _check_rtos_prio(u.rx_dma.irq, f"{u.name}_RX")
        if u.tx_dma:
            _check_dma_layout(u.tx_dma)
            if not u.irq.enabled:
                diags.append(
                    ("error", IOC_NAME, f"{u.name} 配置了 TX DMA ({u.tx_dma.stream})，但未开启 {u.irq.name}（HAL DMA 发送完成需要 TC 中断）。")
                )
            if not u.tx_dma.irq.enabled:
                diags.append(
                    ("error", IOC_NAME, f"{u.name} TX DMA ({u.tx_dma.stream}) 未开启 {u.tx_dma.irq.name}。")
                )
            if u.tx_dma.mode and u.tx_dma.mode != "DMA_NORMAL":
                diags.append(
                    ("error", IOC_NAME, f"{u.name} TX DMA 模式为 {u.tx_dma.mode}，发送通道要求 DMA_NORMAL。")
                )
            _check_rtos_prio(u.tx_dma.irq, f"{u.name}_TX")
        if u.irq.enabled:
            _check_rtos_prio(u.irq, u.name)

    for s in inventory.spis:
        # BMI088 需要全双工 DMA。
        if s.name == inventory.onboard.get("imu") or s.rx_dma or s.tx_dma:
            if not s.irq.enabled:
                diags.append(("error", IOC_NAME, f"{s.name} 配置了 DMA，但未开启 {s.irq.name}。"))
            for label, dma in (("RX", s.rx_dma), ("TX", s.tx_dma)):
                if dma is None:
                    if s.name == inventory.onboard.get("imu"):
                        diags.append(("error", IOC_NAME, f"{s.name} {label} DMA 未配置，BMI088 全双工通信需要 RX 和 TX DMA。"))
                    continue
                _check_dma_layout(dma)
                if not dma.irq.enabled:
                    diags.append(("error", IOC_NAME, f"{s.name} {label} DMA ({dma.stream}) 未开启 {dma.irq.name}。"))
                if dma.mode and dma.mode != "DMA_NORMAL":
                    diags.append(("error", IOC_NAME, f"{s.name} {label} DMA 模式为 {dma.mode}，要求 DMA_NORMAL。"))
                _check_rtos_prio(dma.irq, f"{s.name}_{label}")
        if s.irq.enabled:
            _check_rtos_prio(s.irq, s.name)

    for o in inventory.ospis:
        if o.irq.enabled:
            _check_rtos_prio(o.irq, o.name)

    for a in inventory.adcs:
        if a.dma:
            _check_dma_layout(a.dma, "HALFWORD")
        if a.conversion_mode == "ADC_CONVERSIONDATA_DMA_CIRCULAR":
            if a.dma is None:
                diags.append(("error", IOC_NAME, f"{a.name} 启用了 DMA 循环采样，但未分配 DMA 流。"))
            else:
                if a.dma.mode and a.dma.mode != "DMA_CIRCULAR":
                    diags.append(("error", IOC_NAME, f"{a.name} DMA 模式为 {a.dma.mode}，循环采样要求 DMA_CIRCULAR。"))
                if not a.dma.irq.enabled:
                    diags.append(("error", IOC_NAME, f"{a.name} DMA ({a.dma.stream}) 未开启 {a.dma.irq.name}。"))
                _check_rtos_prio(a.dma.irq, a.name)

    for c in inventory.fdcans:
        if not c.it0_irq.enabled:
            diags.append(("error", IOC_NAME, f"{c.name} 未开启 {c.it0_irq.name}（BSP CAN 接收 FIFO0 必需）。"))
        _check_rtos_prio(c.it0_irq, c.name)
        _check_rtos_prio(c.it1_irq, c.name)

    if not _irq_for(inventory.irqs, "TIM5_IRQn").enabled:
        diags.append(("error", IOC_NAME, "未开启 TIM5_IRQn，时间戳无法累计定时器溢出。"))
    tim4 = _irq_for(inventory.irqs, "TIM4_IRQn")
    if not tim4.enabled:
        diags.append(("error", IOC_NAME, "未开启 TIM4_IRQn，Control_Task 无法按 1 kHz 唤醒。"))
    _check_rtos_prio(tim4, "TIM4 (1 kHz Control_Task)")

    for irq_name, label in (
        ("EXTI15_10_IRQn", "EXTI15_10 (BMI088)"),
        ("OTG_HS_IRQn", "USB OTG_HS"),
    ):
        irq = inventory.irqs.get(irq_name)
        if irq is not None:
            _check_rtos_prio(irq, label)

    return diags


def render_bsp_generated_h(inventory: BspInventory) -> str:
    managed_uarts = [u for u in inventory.uarts if u.managed]
    lines = [
        f"// Generated by qyg from {IOC_NAME}. Do not edit.",
        "#ifndef H7_BSP_GENERATED_H",
        "#define H7_BSP_GENERATED_H",
        "",
        "#include <stddef.h>",
        '#include "main.h"',
        "",
        "struct Struct_UART_Manage_Object;",
        "struct Struct_SPI_Manage_Object;",
        "struct Struct_ADC_Manage_Object;",
        "struct Struct_OSPI_Manage_Object;",
        "",
    ]

    for role in ("imu", "ws2812"):
        spi = next((s for s in inventory.spis if s.name == inventory.onboard.get(role)), None)
        lines.append(f"#define BSP_{role.upper()}_SPI " + (f"(&{spi.handle})" if spi else "NULL"))
        if role == "imu" and spi and spi.rx_dma and spi.tx_dma:
            lines.append(f"#define BSP_IMU_SPI_IRQ {spi.irq.name}")
            for direction, dma in (("RX", spi.rx_dma), ("TX", spi.tx_dma)):
                if dma.stream in ALL_DMA_STREAMS:
                    lines.append(f"#define BSP_IMU_{direction}_IRQ {dma.irq.name}")
    for role in ("heater", "buzzer"):
        binding = inventory.onboard.get(role)
        timer, _, channel = (binding or "").partition("_CH")
        lines.append(f"#define BSP_{role.upper()}_TIM " + (f"(&h{timer.lower()})" if timer else "NULL"))
        lines.append(f"#define BSP_{role.upper()}_CHANNEL TIM_CHANNEL_{channel or '1'}")
    usb_irq = inventory.irqs.get("OTG_HS_IRQn")
    if usb_irq and usb_irq.enabled and usb_irq.preempt_priority is not None:
        lines.append(f"#define BSP_USB_PRIORITY {usb_irq.preempt_priority}")
        lines.append(f"#define BSP_USB_SUBPRIORITY {usb_irq.sub_priority or 0}")
    if inventory.usb_clock in ("RCC_USBCLKSOURCE_HSI48", "RCC_USBCLKSOURCE_PLL", "RCC_USBCLKSOURCE_PLL3"):
        lines.append(f"#define BSP_USB_CLOCK {inventory.usb_clock}")

    if inventory.fdcans:
        lines.append("#define BSP_CAN_HANDLES " + ", ".join(f"&{c.handle}" for c in inventory.fdcans))
        lines.append("#define BSP_CAN_EXTENDED_FLAGS " + ", ".join(
            f"H7_CAN{c.name.removeprefix('FDCAN')}_EXTENDED" for c in inventory.fdcans))
    else:
        lines.append('#error "CubeMX must enable at least one FDCAN controller"')

    for u in managed_uarts:
        lines.append(f"#define H7_BSP_HAS_{u.name} 1")
    for s in inventory.spis:
        lines.append(f"#define H7_BSP_HAS_{s.name} 1")
    for a in inventory.adcs:
        lines.append(f"#define H7_BSP_HAS_{a.name} 1")
    for o in inventory.ospis:
        lines.append(f"#define H7_BSP_HAS_{o.bsp_name} 1")

    lines.append("")
    for u in managed_uarts:
        lines.append(f"extern struct Struct_UART_Manage_Object {u.name}_Manage_Object;")
    for s in inventory.spis:
        lines.append(f"extern struct Struct_SPI_Manage_Object {s.name}_Manage_Object;")
    for a in inventory.adcs:
        lines.append(f"extern struct Struct_ADC_Manage_Object {a.name}_Manage_Object;")
    for o in inventory.ospis:
        lines.append(f"extern struct Struct_OSPI_Manage_Object {o.bsp_name}_Manage_Object;")

    lines.extend(
        [
            "",
            "#ifdef __cplusplus",
            'extern "C" {',
            "#endif",
            "",
            "struct Struct_UART_Manage_Object *BSP_UART_GetManageObject(const UART_HandleTypeDef *huart);",
            "struct Struct_UART_Manage_Object *const *BSP_UART_GetManageList(size_t *count);",
            "UART_HandleTypeDef *const *BSP_UART_GetInitHandles(size_t *count);",
            "struct Struct_SPI_Manage_Object *BSP_SPI_GetManageObject(const SPI_HandleTypeDef *hspi);",
            "struct Struct_ADC_Manage_Object *BSP_ADC_GetManageObject(const ADC_HandleTypeDef *hadc);",
            "struct Struct_OSPI_Manage_Object *BSP_OSPI_GetManageObject(const OSPI_HandleTypeDef *hospi);",
            "",
            "#ifdef __cplusplus",
            "}",
            "#endif",
            "",
            "#endif",
            "",
        ]
    )
    return "\n".join(lines)


def render_bsp_generated_cpp(inventory: BspInventory) -> str:
    managed_uarts = [u for u in inventory.uarts if u.managed]
    lines = [
        f"// Generated by qyg from {IOC_NAME}. Do not edit.",
        '#include "bsp_uart.h"',
        '#include "bsp_spi.h"',
        '#include "bsp_adc.h"',
        '#include "bsp_ospi.h"',
        "",
        "// 仅针对 H7_BSP.ioc 实际启用的外设分配 .dma_buffer（RAM_DMA，不可缓存）。",
    ]
    for u in managed_uarts:
        lines.append(f'__attribute__((section(".dma_buffer"), aligned(32))) Struct_UART_Manage_Object {u.name}_Manage_Object;')
    for s in inventory.spis:
        lines.append(f'__attribute__((section(".dma_buffer"), aligned(32))) Struct_SPI_Manage_Object {s.name}_Manage_Object = {{nullptr}};')
    for a in inventory.adcs:
        lines.append(f'__attribute__((section(".dma_buffer"), aligned(32))) Struct_ADC_Manage_Object {a.name}_Manage_Object = {{nullptr}};')
    for o in inventory.ospis:
        lines.append(f'__attribute__((section(".dma_buffer"), aligned(32))) Struct_OSPI_Manage_Object {o.bsp_name}_Manage_Object = {{nullptr}};')

    lines.extend(
        [
            "",
            'extern "C" Struct_UART_Manage_Object *BSP_UART_GetManageObject(const UART_HandleTypeDef *huart)',
            "{",
            "    if (huart == nullptr) { return nullptr; }",
        ]
    )
    for u in managed_uarts:
        lines.append(f"    if (huart->Instance == {u.name}) {{ return &{u.name}_Manage_Object; }}")
    lines.extend(["    return nullptr;", "}", ""])

    lines.append('extern "C" Struct_UART_Manage_Object *const *BSP_UART_GetManageList(size_t *count)')
    lines.append("{")
    if managed_uarts:
        lines.append("    static Struct_UART_Manage_Object *const list[] = {")
        for u in managed_uarts:
            lines.append(f"        &{u.name}_Manage_Object,")
        lines.append("    };")
        lines.append("    if (count != nullptr) { *count = sizeof(list) / sizeof(list[0]); }")
        lines.append("    return list;")
    else:
        lines.append("    if (count != nullptr) { *count = 0U; }")
        lines.append("    return nullptr;")
    lines.extend(["}", ""])

    lines.append('extern "C" UART_HandleTypeDef *const *BSP_UART_GetInitHandles(size_t *count)')
    lines.append("{")
    if inventory.uarts:
        lines.append("    static UART_HandleTypeDef *const handles[] = {")
        for u in inventory.uarts:
            lines.append(f"        &{u.handle},")
        lines.append("    };")
        lines.append("    if (count != nullptr) { *count = sizeof(handles) / sizeof(handles[0]); }")
        lines.append("    return handles;")
    else:
        lines.append("    if (count != nullptr) { *count = 0U; }")
        lines.append("    return nullptr;")
    lines.extend(["}", ""])

    lines.extend(
        [
            'extern "C" Struct_SPI_Manage_Object *BSP_SPI_GetManageObject(const SPI_HandleTypeDef *hspi)',
            "{",
            "    if (hspi == nullptr) { return nullptr; }",
        ]
    )
    for s in inventory.spis:
        lines.append(f"    if (hspi->Instance == {s.name}) {{ return &{s.name}_Manage_Object; }}")
    lines.extend(["    return nullptr;", "}", ""])

    lines.extend(
        [
            'extern "C" Struct_ADC_Manage_Object *BSP_ADC_GetManageObject(const ADC_HandleTypeDef *hadc)',
            "{",
            "    if (hadc == nullptr) { return nullptr; }",
        ]
    )
    for a in inventory.adcs:
        lines.append(f"    if (hadc->Instance == {a.name}) {{ return &{a.name}_Manage_Object; }}")
    lines.extend(["    return nullptr;", "}", ""])

    lines.extend(
        [
            'extern "C" Struct_OSPI_Manage_Object *BSP_OSPI_GetManageObject(const OSPI_HandleTypeDef *hospi)',
            "{",
            "    if (hospi == nullptr) { return nullptr; }",
        ]
    )
    for o in inventory.ospis:
        lines.append(f"    if (hospi->Instance == {o.name}) {{ return &{o.bsp_name}_Manage_Object; }}")
    lines.extend(["    return nullptr;", "}", ""])

    return "\n".join(lines)


def bsp_inventory_to_dict(inventory: BspInventory) -> dict[str, object]:
    diags = [
        {"severity": sev, "location": loc, "message": msg}
        for sev, loc, msg in validate_bsp_dma_and_nvic(inventory)
    ]
    dma_table = []
    for stream in ALL_DMA_STREAMS:
        bindings = inventory.dma_streams.get(stream, [])
        dma_table.append(
            {
                "stream": stream,
                "owners": [asdict(b) for b in bindings],
            }
        )
    return {
        "ioc_present": inventory.ioc_present,
        "priority_group": inventory.priority_group,
        "max_syscall_priority": inventory.max_syscall_priority,
        "estimated_ram_dma_bytes": inventory.estimated_ram_dma_bytes,
        "uarts": [asdict(u) for u in inventory.uarts],
        "spis": [asdict(s) for s in inventory.spis],
        "ospis": [asdict(o) for o in inventory.ospis],
        "adcs": [asdict(a) for a in inventory.adcs],
        "fdcans": [asdict(c) for c in inventory.fdcans],
        "onboard": inventory.onboard,
        "dma_streams": dma_table,
        "diagnostics": diags,
    }


def run_bsp_inspect(root: Path, as_json: bool = False, manifest_name: str | None = None) -> int:
    inventory = parse_bsp_inventory(root, manifest_name=manifest_name, inspect=True)
    if not inventory.ioc_present:
        print(f"{IOC_NAME}: error: 缺少 CubeMX 工程文件。")
        return 1

    if as_json:
        print(json.dumps(bsp_inventory_to_dict(inventory), indent=2, ensure_ascii=False))
        return 0

    print(f"BSP Inventory ({IOC_NAME})")
    print(f"  PriorityGroup:        {inventory.priority_group or '未知'}")
    print(f"  FreeRTOS MaxSyscall:  {inventory.max_syscall_priority}")
    print(f"  Est. BSP .dma_buffer: {inventory.estimated_ram_dma_bytes} B")

    print("\nUARTs:")
    for u in inventory.uarts:
        rx = f"{u.rx_dma.stream}({u.rx_dma.mode.removeprefix('DMA_')},p{u.rx_dma.irq.preempt_priority})" if u.rx_dma else "-"
        tx = f"{u.tx_dma.stream}({u.tx_dma.mode.removeprefix('DMA_')},p{u.tx_dma.irq.preempt_priority})" if u.tx_dma else "-"
        irq_s = f"ON(p{u.irq.preempt_priority})" if u.irq.enabled else "OFF"
        tag = "BSP接管" if u.managed else "无DMA"
        role = f" -> {u.bound_to}" if u.bound_to else ""
        print(f"  {u.name:<8} {u.baud_rate:>7} bps | RX:{rx:<24} | TX:{tx:<24} | IRQ:{irq_s:<7} | {tag}{role}")

    print("\nSPI / OSPI / ADC:")
    for s in inventory.spis:
        rx = s.rx_dma.stream if s.rx_dma else "-"
        tx = s.tx_dma.stream if s.tx_dma else "-"
        irq_s = f"ON(p{s.irq.preempt_priority})" if s.irq.enabled else "OFF"
        print(f"  {s.name:<8} {s.baud_rate or '-':<12} | RX:{rx:<13} TX:{tx:<13} | IRQ:{irq_s}")
    for o in inventory.ospis:
        irq_s = f"ON(p{o.irq.preempt_priority})" if o.irq.enabled else "OFF"
        print(f"  {o.name:<8} ({o.bsp_name})       | IRQ:{irq_s}")
    for a in inventory.adcs:
        dma_s = f"{a.dma.stream}({a.dma.mode.removeprefix('DMA_')},p{a.dma.irq.preempt_priority})" if a.dma else "-"
        print(f"  {a.name:<8} {a.conversion_mode:<30} | DMA:{dma_s}")

    print("\nFDCAN:")
    for c in inventory.fdcans:
        it0 = f"ON(p{c.it0_irq.preempt_priority})" if c.it0_irq.enabled else "OFF"
        print(f"  {c.name:<8} {c.frame_format:<20} | RAM:[{c.ram_offset},{c.ram_offset + c.ram_words}) ({c.ram_words}w) | IT0:{it0}")

    used_streams = sum(1 for s in ALL_DMA_STREAMS if inventory.dma_streams.get(s))
    print(f"\nDMA Streams: {used_streams}/{len(ALL_DMA_STREAMS)} 已分配")
    diags = validate_bsp_dma_and_nvic(inventory)
    if diags:
        print("\nDiagnostics:")
        for sev, loc, msg in diags:
            print(f"  {loc}: {sev}: {msg}")
        return 1
    return 0
