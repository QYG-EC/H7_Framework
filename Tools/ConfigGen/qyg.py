#!/usr/bin/env python3
"""Sync, check, inspect status, and emit constexpr headers from Application YAML config."""
import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile
from textwrap import indent

try:
    import yaml
except ImportError:
    sys.exit("qyg: PyYAML is required. Run: python3 -m pip install PyYAML")

ROOT = Path(__file__).resolve().parents[2]
PARAMS = ROOT / "Config/robot_params.yaml"
SCHEMA = PARAMS.with_suffix(".schema.json")
# YAML section, header relative to Application, optional aggregate, optional constants.
MODULES = {
    "keyboard": ("Input/Keyboard/Input", None, "Keyboard"),
    "gimbal": ("Gimbal/Gimbal", "Struct_Gimbal_Config", None),
    "shoot": ("Shoot/Shoot", "ShootConfig", None),
    "chassis": ("Chassis/Chassis", "ChassisConfig", "Chassis"),
    "client_ui": ("ClientUI/ClientUI", None, "ClientUI"),
}
UINT_MAX = {"uint8_t": 255, "uint16_t": 65535, "uint32_t": 4294967295, "uint64_t": 2**53}
FLOAT_MAX = 3.4028234663852886e38
CMAKE_TRUE = {"ON", "TRUE", "YES", "Y", "1"}


@dataclass
class Field:
    member: str
    kind: str
    default: object
    conversion: str = ""
    constant: bool = False


@dataclass(frozen=True)
class SourceLoc:
    line: int
    column: int


@dataclass(frozen=True)
class Diagnostic:
    severity: str
    file: str
    line: int | None
    column: int | None
    path: str
    message: str


def rel_posix(path: Path, base: Path = ROOT) -> str:
    try:
        return os.path.relpath(path.resolve(), base.resolve()).replace("\\", "/")
    except ValueError:
        return path.resolve().as_posix()


def c_escape(text: str) -> str:
    return text.replace("\\", "\\\\").replace('"', '\\"')


def format_diagnostic(diag: Diagnostic) -> str:
    if diag.line is not None and diag.column is not None:
        loc = f"{diag.file}:{diag.line}:{diag.column}"
    elif diag.line is not None:
        loc = f"{diag.file}:{diag.line}"
    else:
        loc = diag.file
    return f"{loc}: {diag.severity}: {diag.message}"


def has_errors(diagnostics: list[Diagnostic]) -> bool:
    return any(diag.severity == "error" for diag in diagnostics)


def print_diagnostics(diagnostics: list[Diagnostic], stream) -> None:
    for diag in diagnostics:
        print(format_diagnostic(diag), file=stream)


def parse_scalar(text: str, kind: str) -> tuple[object, str | None]:
    if kind == "GimbalGyroAxis":
        if text in ("X", "Y", "Z"):
            return text, None
        return None, f"取值无效，期望 GimbalGyroAxis (X/Y/Z)，实际值为 {text!r}"
    if kind == "bool":
        if text in ("true", "false"):
            return text == "true", None
        return None, f"类型错误，期望 bool (true/false)，实际值为 {text!r}"
    if kind in UINT_MAX:
        if re.fullmatch(r"[+-]?(?:0|[1-9]\d*|0x[\da-fA-F]+)", text):
            value = int(text, 0)
            if 0 <= value <= UINT_MAX[kind]:
                return value, None
            return None, f"超出 {kind} 范围 (0..{UINT_MAX[kind]})，实际值为 {value}"
        return None, f"类型错误，期望 {kind}，实际值为 {text!r}"
    if kind == "float":
        if re.fullmatch(r"[+-]?(?:\d+\.?\d*|\.\d+)(?:[Ee][+-]?\d+)?", text):
            value = float(text)
            if math.isfinite(value) and abs(value) <= FLOAT_MAX:
                return value, None
            return None, f"超出 float 有限范围，实际值为 {text!r}"
        return None, f"类型错误，期望 float，实际值为 {text!r}"
    return None, f"未知类型 {kind}，实际值为 {text!r}"


def scalar(text, kind, path):
    value, reason = parse_scalar(text, kind)
    if reason is not None:
        raise ValueError(f"{path}: {reason}")
    return value


def field(member, kind, expr, constant):
    name, conversion = member, ""
    if constant:
        short = member.removeprefix("kChassis").removeprefix("k")
        name = re.sub(r"(?<!^)([A-Z])", r"_\1", short).lower()
    call = re.fullmatch(r"(\w+)\((.+)\)", expr)
    if call:
        conversion, expr = call.groups()
        if conversion == "ConfigDegToRad":
            if member == "output_limit":
                name += "_deg_s"
            else:
                name = name.replace("_rad", "_deg") if "_rad" in name else name + "_deg"
        elif conversion == "SteerRpmToRadS":
            name += "_rpm"
        elif conversion != "WheelTorqueRaw":
            raise ValueError(f"{member}: unsupported conversion {conversion}")
    if kind == "GimbalGyroAxis":
        expr = expr.removeprefix("GimbalGyroAxis::")
    elif kind == "float":
        expr = expr.removesuffix("f").removesuffix("F")
    elif kind in UINT_MAX:
        expr = re.sub("[uUlL]+$", "", expr)
    return name, Field(member, kind, scalar(expr, kind, member), conversion, constant)


def fields(header, owner, overrides=None):
    # Only accept the configuration structs' simple declarations. Fail on unsupported syntax.
    match = re.search(rf"\b(struct|namespace)\s+{owner}\s*\{{(.*?)^\}};?", header, re.S | re.M)
    if not match:
        raise ValueError(f"missing {owner}")
    constant = match[1] == "namespace"
    result = {}
    for statement in match[2].split(";"):
        statement = statement.strip()
        if not statement or re.match(r"(?:FDCAN_HandleTypeDef\s*\*|BoardMotorBinding\s+|static constexpr )", statement):
            continue
        decl = re.fullmatch(
            r"(?:inline )?(?:constexpr )?(\w+)\s+(\w+)(?:\[(\d+)\])?\s*(?:=\s*(.+)|(\{.*\}))",
            statement,
            re.S,
        )
        if not decl:
            raise ValueError(f"{owner}: invalid declaration {statement!r}")
        kind, member, length, expr, braces = decl.groups()
        expr = expr or braces
        if overrides and member in overrides:
            expr = overrides.pop(member)
        if length:
            items = [field(member, kind, v.strip(), False) for v in expr.strip("{}").split(",")]
            if len(items) != int(length) or len({key for key, _ in items}) != 1:
                raise ValueError(f"{owner}.{member}: inconsistent array defaults")
            result[items[0][0]] = [item for _, item in items]
        elif expr.startswith("{") and kind not in UINT_MAX and kind not in ("bool", "float"):
            # Read the named overrides on each motor or PID instance.
            args = {}
            for item in expr.strip("{}").split(","):
                if item.strip():
                    key, value = item.split("=", 1)
                    args[key.strip().removeprefix(".")] = value.strip()
            result[member] = fields(header, kind, args)
            if args:
                raise ValueError(f"{owner}.{member}: unknown overrides {list(args)}")
        else:
            key, spec = field(member, kind, expr.strip("{}").strip(), constant)
            if key in result:
                raise ValueError(f"{owner}: duplicate parameter {key}")
            result[key] = spec
    return result


def param_modules():
    import qyg_modules

    custom = {}
    for section, app in qyg_modules.custom_param_apps(ROOT).items():
        directory = qyg_modules.module_dir(app)
        header = qyg_modules.read_config_header(ROOT / directory / f"{app}_Config.hpp")
        namespace = app if re.search(rf"\bnamespace\s+{app}Defaults\b", header) else None
        path = directory.relative_to(qyg_modules.APP_DIR) / app
        custom[section] = (path.as_posix(), f"Struct_{app}_Config", namespace)
    return {**MODULES, **custom}


def contract(definitions=None):
    import qyg_modules

    if definitions is None:
        definitions = param_modules()
    modules = {}
    for name, (path, struct, namespace) in definitions.items():
        header = ROOT / f"User_File/Application/{path}_Config.hpp"
        source = qyg_modules.read_config_header(header)
        modules[name] = fields(source, struct) if struct else {}
        if namespace:
            modules[name].update(fields(source, namespace + "Defaults"))
    return {key: spec for key, spec in modules.items() if spec}


def schema(spec):
    if isinstance(spec, dict):
        return {
            "type": "object",
            "additionalProperties": False,
            "required": list(spec),
            "properties": {k: schema(v) for k, v in spec.items()},
        }
    if isinstance(spec, list):
        item = schema(spec[0])
        del item["default"]
        return {
            "type": "array",
            "minItems": len(spec),
            "maxItems": len(spec),
            "items": item,
            "default": defaults(spec),
        }
    if spec.kind in UINT_MAX:
        rule = {"type": "integer", "minimum": 0, "maximum": UINT_MAX[spec.kind]}
    elif spec.kind == "GimbalGyroAxis":
        rule = {"type": "string", "enum": ["X", "Y", "Z"]}
    else:
        rule = {"type": "boolean" if spec.kind == "bool" else "number"}
    rule["default"] = spec.default
    return rule


def defaults(spec):
    if isinstance(spec, dict):
        return {key: defaults(child) for key, child in spec.items()}
    if isinstance(spec, list):
        return [item.default for item in spec]
    return spec.default


def last_value(node):
    # A block's end mark may point past the next field's leading comments.
    while not isinstance(node, yaml.ScalarNode) and not node.flow_style and node.value:
        node = node.value[-1][1] if isinstance(node, yaml.MappingNode) else node.value[-1]
    return node.end_mark.index


def resolve_params_path(params_arg: str | None = None, manifest_arg: str | None = None) -> Path:
    # A standalone --params path is independent of the local qyg select choice.
    if params_arg is None or manifest_arg is not None:
        import qyg_modules

        resolved = qyg_modules.resolve_manifest(ROOT, manifest_arg)
        resolved.raise_for_errors()
        if params_arg is None:
            return resolved.params_path.resolve()
    raw = Path(params_arg)
    if raw.is_absolute() or raw.exists():
        return raw.resolve()
    return (ROOT / raw).resolve()


def read_params(
    text: str, spec: dict, sync: bool, params_path: Path = PARAMS
) -> tuple[dict | None, str, dict[str, SourceLoc], list[Diagnostic]]:
    # Insert only missing keys at a block boundary. Keep user comments, ordering and numeric spelling.
    params_rel = rel_posix(params_path, ROOT)
    diagnostics: list[Diagnostic] = []
    locations: dict[str, SourceLoc] = {}
    additions: list[tuple[int, str]] = []

    def emit_error(loc: SourceLoc | None, path: str, message: str) -> None:
        diagnostics.append(
            Diagnostic(
                "error",
                params_rel,
                loc.line if loc else None,
                loc.column if loc else None,
                path,
                message,
            )
        )

    def yaml_error_loc(err: yaml.YAMLError) -> SourceLoc | None:
        mark = getattr(err, "problem_mark", None)
        if mark is not None:
            return SourceLoc(mark.line + 1, mark.column + 1)
        return None

    forbidden_tokens = False
    try:
        for token in yaml.scan(text):
            if isinstance(token, (yaml.tokens.AliasToken, yaml.tokens.AnchorToken, yaml.tokens.TagToken)):
                forbidden_tokens = True
                loc = SourceLoc(token.start_mark.line + 1, token.start_mark.column + 1)
                emit_error(loc, "", "不允许使用 YAML 锚点、别名或标签")
    except yaml.YAMLError as err:
        detail = getattr(err, "problem", None) or str(err)
        emit_error(yaml_error_loc(err), "", f"YAML 语法错误: {detail}")
        return None, text, locations, diagnostics

    if forbidden_tokens:
        return None, text, locations, diagnostics

    try:
        root_node = yaml.compose(text, Loader=yaml.SafeLoader)
    except yaml.YAMLError as err:
        detail = getattr(err, "problem", None) or str(err)
        emit_error(yaml_error_loc(err), "", f"YAML 语法错误: {detail}")
        return None, text, locations, diagnostics

    if root_node is None:
        emit_error(SourceLoc(1, 1), "", "配置文件为空，期望映射对象")
        return None, text, locations, diagnostics

    def read(node, rule, path: str, parent_loc: SourceLoc):
        loc = SourceLoc(node.start_mark.line + 1, node.start_mark.column + 1)
        if isinstance(rule, Field):
            locations[path] = loc
            if not isinstance(node, yaml.ScalarNode):
                emit_error(loc, path, f"{path} 类型错误，期望 {rule.kind} 标量")
                return None
            if node.style and rule.kind != "GimbalGyroAxis":
                emit_error(loc, path, f"{path} 类型错误，期望不带引号的 {rule.kind}，实际值为 {node.value!r}")
                return None
            value, reason = parse_scalar(node.value, rule.kind)
            if reason is not None:
                emit_error(loc, path, f"{path} {reason}")
                return None
            return value
        if isinstance(rule, list):
            locations[path] = loc
            if not isinstance(node, yaml.SequenceNode):
                emit_error(loc, path, f"{path} 类型错误，期望长度为 {len(rule)} 的数组")
                return None
            if len(node.value) != len(rule):
                emit_error(loc, path, f"{path} 数组长度错误，期望 {len(rule)} 项，实际为 {len(node.value)} 项")
                return None
            items = []
            valid = True
            for i, item_node in enumerate(node.value):
                item_val = read(item_node, rule[i], f"{path}[{i}]", loc)
                if item_val is None:
                    valid = False
                items.append(item_val)
            return items if valid else None

        locations[path] = parent_loc if path else loc
        if not isinstance(node, yaml.MappingNode):
            msg = f"{path} 类型错误，期望映射对象" if path else "根节点类型错误，期望映射对象"
            emit_error(loc, path, msg)
            return None
        values = {}
        seen = set()
        node_by_key = {}
        for key, child in node.value:
            key_loc = SourceLoc(key.start_mark.line + 1, key.start_mark.column + 1)
            name = (
                key.value
                if isinstance(key, yaml.ScalarNode) and key.tag == "tag:yaml.org,2002:str"
                else None
            )
            if name is None or name not in rule:
                bad_name = key.value if isinstance(key, yaml.ScalarNode) else "<non-scalar>"
                full = f"{path}.{bad_name}" if path else str(bad_name)
                emit_error(key_loc, full, f"{full} 为未知键")
                continue
            full = f"{path}.{name}" if path else name
            if name in seen:
                emit_error(key_loc, full, f"{full} 为重复键")
                continue
            seen.add(name)
            node_by_key[name] = child
            val = read(child, rule[name], full, key_loc)
            if val is not None:
                values[name] = val

        # Insert beside the preceding declared field, keeping tuned values and their comments intact.
        offset = node.start_mark.index - node.start_mark.column
        blocks: dict[int, dict] = {}
        for name, child_rule in rule.items():
            if name in seen:
                offset = text.find("\n", last_value(node_by_key[name])) + 1 or len(text)
                continue
            full = f"{path}.{name}" if path else name
            if not sync:
                emit_error(parent_loc, full, f"{full} 缺失，请运行 qyg sync")
                continue
            if node.flow_style:
                emit_error(loc, path, f"{path or '<root>'} 为行内映射，同步前请先展开为多行块映射")
                continue
            values[name] = defaults(child_rule)
            blocks.setdefault(offset, {})[name] = values[name]
        if sync and not has_errors(diagnostics):
            for block_offset, block in blocks.items():
                snippet = yaml.safe_dump(block, sort_keys=False)
                additions.append((block_offset, indent(snippet, " " * node.start_mark.column)))
        return values

    data = read(root_node, spec, "", SourceLoc(1, 1))
    if sync and not has_errors(diagnostics):
        for block_offset, block in reversed(sorted(additions, key=lambda change: change[0])):
            if block_offset and text[block_offset - 1] != "\n":
                block = "\n" + block
            text = text[:block_offset] + block + text[block_offset:]
    return data, text, locations, diagnostics


def validate_modules(
    data: dict | None, locations: dict[str, SourceLoc], params_path: Path = PARAMS
) -> list[Diagnostic]:
    if not isinstance(data, dict):
        return []
    params_rel = rel_posix(params_path, ROOT)
    diagnostics: list[Diagnostic] = []

    keyboard = data.get("keyboard")
    if isinstance(keyboard, dict) and "slow_scale" in keyboard and "normal_scale" in keyboard:
        slow = keyboard["slow_scale"]
        normal = keyboard["normal_scale"]
        if not (0 < slow <= normal <= 1):
            path = "keyboard.slow_scale" if (slow <= 0 or slow > normal) else "keyboard.normal_scale"
            loc = locations.get(path) or locations.get("keyboard")
            diagnostics.append(
                Diagnostic(
                    "error",
                    params_rel,
                    loc.line if loc else None,
                    loc.column if loc else None,
                    path,
                    f"keyboard.slow_scale / keyboard.normal_scale 需满足 0 < slow_scale <= normal_scale <= 1"
                    f"（当前 slow_scale={slow}, normal_scale={normal}）",
                )
            )

    shoot = data.get("shoot")
    if isinstance(shoot, dict) and shoot.get("loader_gear_ratio", 0) < 0:
        path = "shoot.loader_gear_ratio"
        loc = locations[path]
        diagnostics.append(Diagnostic("error", params_rel, loc.line, loc.column, path,
                                      f"{path} 须为正值或 0（沿用型号默认减速比）"))

    chassis = data.get("chassis")
    if isinstance(chassis, dict) and chassis.get("calibration_confirmed") is False:
        loc = locations.get("chassis.calibration_confirmed")
        diagnostics.append(
            Diagnostic(
                "note",
                params_rel,
                loc.line if loc else None,
                loc.column if loc else None,
                "chassis.calibration_confirmed",
                "chassis.calibration_confirmed 为 false（允许保留的安全默认状态，底盘输出保持禁止；"
                "仅在实际完成实车标定后再按需修改）",
            )
        )
    return diagnostics


def diff_schema_summary(actual: object, expected: object, prefix: str = "") -> list[str]:
    if type(actual) is not type(expected):
        return [prefix or "<root>"]
    if isinstance(expected, dict):
        actual_props = actual.get("properties") if isinstance(actual.get("properties"), dict) else None
        expected_props = expected.get("properties") if isinstance(expected.get("properties"), dict) else None
        if actual_props is not None and expected_props is not None:
            changes = []
            for key in expected_props:
                child_path = f"{prefix}.{key}" if prefix else key
                if key not in actual_props:
                    changes.append(f"+{child_path}")
                elif actual_props[key] != expected_props[key]:
                    changes.extend(diff_schema_summary(actual_props[key], expected_props[key], child_path))
            for key in actual_props:
                if key not in expected_props:
                    child_path = f"{prefix}.{key}" if prefix else key
                    changes.append(f"-{child_path}")
            return changes
        if actual != expected:
            return [prefix or "<root>"]
        return []
    if actual != expected:
        return [prefix or "<root>"]
    return []


def check_schema(spec: dict) -> tuple[str, list[Diagnostic]]:
    schema_rel = rel_posix(SCHEMA, ROOT)
    expected_obj = schema(spec)
    expected_text = json.dumps(expected_obj, indent=2) + "\n"
    if not SCHEMA.exists():
        return (
            "missing",
            [Diagnostic("error", schema_rel, None, None, "", "Schema 文件缺失，请运行 qyg sync 生成")],
        )
    actual_text = SCHEMA.read_text(encoding="utf-8")
    if actual_text == expected_text:
        return "synced", []
    detail = ""
    try:
        actual_obj = json.loads(actual_text)
    except json.JSONDecodeError as err:
        detail = f"（JSON 解析失败: {err.msg}）"
    else:
        changed = diff_schema_summary(actual_obj, expected_obj)
        if changed:
            preview = ", ".join(changed[:6])
            if len(changed) > 6:
                preview += f" 等 {len(changed)} 处"
            detail = f"（差异: {preview}）"
    return (
        "stale",
        [Diagnostic("error", schema_rel, None, None, "", f"Schema 与当前 C++ 配置头不一致，请运行 qyg sync 更新{detail}")],
    )


def validate_config(
    spec: dict, sync: bool = False, params_path: Path = PARAMS
) -> tuple[dict | None, str, dict[str, SourceLoc], list[Diagnostic]]:
    if sync and not params_path.exists():
        schema_rel = rel_posix(SCHEMA, params_path.parent)
        if "/" not in schema_rel:
            schema_rel = f"./{schema_rel}"
        text = f"# yaml-language-server: $schema={schema_rel}\n" + yaml.safe_dump(
            defaults(spec), sort_keys=False
        )
    elif not params_path.exists():
        params_rel = rel_posix(params_path, ROOT)
        return (
            None,
            "",
            {},
            [Diagnostic("error", params_rel, None, None, "", "配置文件不存在，请运行 qyg sync 生成")],
        )
    else:
        text = params_path.read_text(encoding="utf-8")
    data, text, locations, diagnostics = read_params(text, spec, sync, params_path=params_path)
    diagnostics.extend(validate_modules(data, locations, params_path=params_path))
    return data, text, locations, diagnostics


def literal(spec, value):
    if spec.kind == "GimbalGyroAxis":
        return "GimbalGyroAxis::" + value
    if spec.conversion:
        return f"{spec.conversion}({value})"
    suffix = {"float": "f", "bool": "", "uint64_t": "ULL"}.get(spec.kind, "U")
    return str(value).lower() + suffix


def generate(
    name: str,
    definition,
    spec: dict,
    values: dict,
    locations: dict[str, SourceLoc],
    output_dir: Path | None = None,
    params_path: Path = PARAMS,
) -> str:
    path, struct, namespace = definition
    lines = [f"// Generated from {rel_posix(params_path, ROOT)}. Do not edit.", "#pragma once", ""]
    use_line_map = output_dir is not None
    yaml_line_path = ""
    header_line_path = ""
    current_file: str | None = None
    next_yaml_line: int | None = None

    if use_line_map:
        base_dir = output_dir.resolve().parent
        yaml_line_path = c_escape(rel_posix(params_path, base_dir))
        header_line_path = c_escape(rel_posix(output_dir / f"{name}_config_values.hpp", base_dir))
        current_file = header_line_path

    def restore_header_line() -> None:
        nonlocal current_file, next_yaml_line
        if use_line_map and current_file != header_line_path:
            # The directive occupies physical line len(lines) + 1, so the next line is len(lines) + 2.
            lines.append(f'#line {len(lines) + 2} "{header_line_path}"')
            current_file = header_line_path
            next_yaml_line = None

    def emit_yaml_line(stmt: str, field_path: str) -> None:
        nonlocal current_file, next_yaml_line
        loc = locations.get(field_path)
        if use_line_map and loc is not None:
            if current_file != yaml_line_path or next_yaml_line != loc.line:
                lines.append(f'#line {loc.line} "{yaml_line_path}"')
            lines.append(stmt)
            current_file = yaml_line_path
            next_yaml_line = loc.line + 1
        else:
            restore_header_line()
            lines.append(stmt)

    if namespace:
        if not struct:
            lines.extend([f"namespace {namespace}Config", "{"])
        for key, item in spec.items():
            if isinstance(item, Field) and item.constant:
                emit_yaml_line(
                    f"inline constexpr {item.kind} {item.member} = {literal(item, values[key])};",
                    f"{name}.{key}",
                )
        restore_header_line()
        if not struct:
            lines.append("}")
        lines.append("")

    def emit(sub_spec, data, prefix: str, path_prefix: str) -> None:
        for key, item in sub_spec.items():
            value = data[key]
            yaml_path = f"{path_prefix}.{key}"
            if isinstance(item, dict):
                emit(item, value, prefix + key + ".", yaml_path)
            elif isinstance(item, list):
                for i, entry in enumerate(item):
                    emit_yaml_line(
                        f"    {prefix}{entry.member}[{i}] = {{{literal(entry, value[i])}}};",
                        f"{yaml_path}[{i}]",
                    )
            elif not item.constant:
                emit_yaml_line(
                    f"    {prefix}{item.member} = {{{literal(item, value)}}};",
                    yaml_path,
                )

    if struct:
        owner = name.title() if name in MODULES else Path(path).name
        lines.extend([f"inline constexpr {struct} Make_{owner}_Config()", "{", f"    {struct} cfg{{}};"])
        emit(spec, values, "cfg.", name)
        restore_header_line()
        lines.extend(["    return cfg;", "}", ""])
    return "\n".join(lines)


def write_changed(path, content):
    if path.exists() and path.read_text(encoding="utf-8") == content:
        return
    with NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, delete=False) as tmp:
        tmp.write(content)
    file = Path(tmp.name)
    file.chmod(path.stat().st_mode if path.exists() else 0o644)
    file.replace(path)
    print(f"Updated {path}")


def parse_cmake_cache(cache_path: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    for raw in cache_path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or line.startswith("//"):
            continue
        match = re.fullmatch(r"([^:=\s]+):([^=]+)=(.*)", line)
        if match:
            values[match[1]] = match[3]
    return values


def cmake_bool(value: str | None) -> bool:
    if value is None:
        return False
    upper = value.strip().upper()
    if upper in CMAKE_TRUE:
        return True
    return False


def discover_build_dirs() -> list[Path]:
    candidates: list[Path] = []
    build_root = ROOT / "build"
    if (build_root / "CMakeCache.txt").is_file():
        candidates.append(build_root)
    if build_root.is_dir():
        for child in sorted(build_root.iterdir()):
            if child.is_dir() and (child / "CMakeCache.txt").is_file():
                candidates.append(child)
    matched: list[Path] = []
    for candidate in candidates:
        cache = parse_cmake_cache(candidate / "CMakeCache.txt")
        home = cache.get("CMAKE_HOME_DIRECTORY")
        if home:
            try:
                if Path(home).resolve() != ROOT:
                    continue
            except OSError:
                continue
        matched.append(candidate)
    return matched


def resolve_build_dir_arg(arg: str) -> Path:
    raw = Path(arg)
    if raw.is_absolute():
        return raw
    cwd_candidate = Path.cwd() / raw
    if (cwd_candidate / "CMakeCache.txt").is_file():
        return cwd_candidate
    root_candidate = ROOT / raw
    if (root_candidate / "CMakeCache.txt").is_file():
        return root_candidate
    return cwd_candidate


def _diff_values(a: object, b: object, prefix: str = "") -> list[str]:
    if isinstance(a, dict) and isinstance(b, dict):
        lines: list[str] = []
        keys = list(dict.fromkeys([*a.keys(), *b.keys()]))
        for key in keys:
            path = f"{prefix}.{key}" if prefix else str(key)
            if key not in a:
                lines.append(f"+ {path}: {b[key]!r}")
            elif key not in b:
                lines.append(f"- {path}: {a[key]!r}")
            elif a[key] != b[key]:
                lines.extend(_diff_values(a[key], b[key], path))
        return lines
    if isinstance(a, list) and isinstance(b, list):
        lines = []
        max_len = max(len(a), len(b))
        for i in range(max_len):
            path = f"{prefix}[{i}]"
            if i >= len(a):
                lines.append(f"+ {path}: {b[i]!r}")
            elif i >= len(b):
                lines.append(f"- {path}: {a[i]!r}")
            elif a[i] != b[i]:
                lines.extend(_diff_values(a[i], b[i], path))
        return lines
    return [f"~ {prefix}: {a} -> {b}"]


def _classify_diff_target(target: str) -> tuple[str, object]:
    import qyg_modules

    if qyg_modules.VALID_NAME_RE.fullmatch(target):
        candidate = qyg_modules.manifest_path(ROOT, target)
        if candidate.is_file():
            return ("manifest", target)
    raw = Path(target)
    resolved: Path | None = None
    if raw.is_absolute() and raw.is_file():
        resolved = raw.resolve()
    else:
        for base in (Path.cwd(), ROOT):
            cand = base / raw
            if cand.is_file():
                resolved = cand.resolve()
                break
    if resolved is None:
        raise ValueError(f"未找到对比目标（既不是已存在的模块清单名，也不是有效 YAML 文件）: {target}")
    modules_dir = (ROOT / qyg_modules.MODULES_DIR_REL).resolve()
    if resolved.parent == modules_dir and resolved.suffix in (".yaml", ".yml"):
        return ("manifest", resolved.stem)
    parsed = yaml.safe_load(resolved.read_text(encoding="utf-8"))
    if isinstance(parsed, dict) and ("apps" in parsed or "peripherals" in parsed or "motors" in parsed):
        return ("manifest_path", resolved)
    return ("params", resolved)


def _diff_list_lines(a: list[str], b: list[str]) -> list[str]:
    out: list[str] = []
    set_a, set_b = set(a), set(b)
    for item in a:
        if item not in set_b:
            out.append(f"  - {item}")
    for item in b:
        if item not in set_a:
            out.append(f"  + {item}")
    return out


def run_diff(spec: dict, target_a: str, target_b: str) -> int:
    import qyg_modules

    kind_a, val_a = _classify_diff_target(target_a)
    kind_b, val_b = _classify_diff_target(target_b)
    is_man_a = kind_a in ("manifest", "manifest_path")
    is_man_b = kind_b in ("manifest", "manifest_path")
    if is_man_a != is_man_b:
        raise ValueError("不能将模块清单与参数文件直接对比，请传入两份清单或两份参数文件")

    if not is_man_a:
        assert isinstance(val_a, Path) and isinstance(val_b, Path)
        data_a, _, _, diags_a = validate_config(spec, sync=False, params_path=val_a)
        data_b, _, _, diags_b = validate_config(spec, sync=False, params_path=val_b)
        errors = [d for d in (*diags_a, *diags_b) if d.severity == "error"]
        if errors or data_a is None or data_b is None:
            print_diagnostics(errors, sys.stderr)
            return 1
        diffs = _diff_values(data_a, data_b)
        if not diffs:
            print("无差异")
            return 0
        print(f"diff params: {rel_posix(val_a, ROOT)} -> {rel_posix(val_b, ROOT)}")
        for line in diffs:
            print(f"  {line}")
        return 0

    man_a = (
        qyg_modules.resolve_manifest(ROOT, str(val_a))
        if kind_a == "manifest"
        else qyg_modules.resolve_manifest(ROOT, path_override=val_a)  # type: ignore[arg-type]
    )
    man_b = (
        qyg_modules.resolve_manifest(ROOT, str(val_b))
        if kind_b == "manifest"
        else qyg_modules.resolve_manifest(ROOT, path_override=val_b)  # type: ignore[arg-type]
    )
    man_a.raise_for_errors()
    man_b.raise_for_errors()
    sections: list[str] = []

    if man_a.control_source != man_b.control_source:
        sections.append(f"control: {man_a.control_source or 'generated'} -> {man_b.control_source or 'generated'}")
    if man_a.input_policy != man_b.input_policy:
        sections.append(f"input_policy: {man_a.input_policy or 'default'} -> {man_b.input_policy or 'default'}")
    mod_diff = _diff_list_lines(man_a.manual_apps, man_b.manual_apps)
    if mod_diff:
        sections.append("apps:\n" + "\n".join(mod_diff))
    drv_diff = _diff_list_lines(sorted(man_a.active_drivers), sorted(man_b.active_drivers))
    if drv_diff:
        sections.append("motor_drivers:\n" + "\n".join(drv_diff))
    auto_a = [*man_a.auto_apps, *man_a.auto_deps]
    auto_b = [*man_b.auto_apps, *man_b.auto_deps]
    auto_diff = _diff_list_lines(auto_a, auto_b)
    if auto_diff:
        sections.append("auto_deps:\n" + "\n".join(auto_diff))

    periph_diffs = _diff_values(man_a.peripherals, man_b.peripherals)
    if periph_diffs:
        sections.append("peripherals:\n" + "\n".join(f"  {line}" for line in periph_diffs))

    def _motor_dict(motors_map: dict) -> dict[str, dict[str, object]]:
        out_m: dict[str, dict[str, object]] = {}
        for m_name, m in motors_map.items():
            entry: dict[str, object] = {"driver": m.driver, "bus": m.bus, "id": m.can_id}
            if m.driver == "DMMotor":
                entry["feedback_id"] = m.feedback_id
                entry["mode"] = m.dm_mode
            elif m.driver == "DJIMotor":
                entry["model"] = m.dji_model
                entry["control_mode"] = m.dji_control_mode
            elif m.driver == "LKMotor":
                entry["mode"] = m.lk_mode
            elif m.driver == "RobStrideMotor":
                entry["model"] = m.robstride_model
                entry["host_id"] = m.feedback_id
            out_m[m_name] = entry
        return out_m

    motor_diffs = _diff_values(_motor_dict(man_a.motors), _motor_dict(man_b.motors))
    if motor_diffs:
        sections.append("motors:\n" + "\n".join(f"  {line}" for line in motor_diffs))

    binding_diffs = _diff_values(man_a.motor_bindings, man_b.motor_bindings)
    if binding_diffs:
        sections.append("motor_bindings:\n" + "\n".join(f"  {line}" for line in binding_diffs))

    if man_a.params_rel != man_b.params_rel:
        p_lines = [f"  ~ params_file: {man_a.params_rel} -> {man_b.params_rel}"]
        if man_a.params_path.is_file() and man_b.params_path.is_file():
            data_a, _, _, diags_a = validate_config(spec, sync=False, params_path=man_a.params_path)
            data_b, _, _, diags_b = validate_config(spec, sync=False, params_path=man_b.params_path)
            if not has_errors(diags_a) and not has_errors(diags_b) and data_a is not None and data_b is not None:
                p_vals = _diff_values(data_a, data_b)
                p_lines.extend(f"  {line}" for line in p_vals)
            else:
                p_lines.append("  (参数文件存在错误，跳过值对比)")
        else:
            p_lines.append("  (至少一方参数文件尚未创建，跳过值对比)")
        sections.append("params:\n" + "\n".join(p_lines))

    if not sections:
        print("无差异")
        return 0
    print(f"diff manifest: {man_a.name} -> {man_b.name}")
    print("\n".join(sections))
    return 0


def validate_motor_params(resolved, values, locations, params_path: Path) -> list[Diagnostic]:
    import qyg_modules

    diags = []
    if resolved.has_errors or not values:
        return diags

    def error(path, message):
        loc = locations[path]
        diags.append(Diagnostic("error", rel_posix(params_path), loc.line, loc.column, path, f"{path} {message}"))

    provider = resolved.providers.get(qyg_modules.GIMBAL_CAPABILITY)
    if provider:
        section = "gimbal" if provider == "Gimbal" else "custom_" + provider.lower()
        for axis in ("yaw", "pitch"):
            target = resolved.app_motors.get("gimbal_" + axis)
            settings = values.get(section, {}).get(axis)
            if not target or resolved.motors[target].driver != "RobStrideMotor" or not isinstance(settings, dict):
                continue
            for key in ("rs_position_max_rad", "rs_current_limit_a", "rs_torque_limit_nm", "rs_timeout_ms"):
                if key in settings and settings[key] <= 0:
                    error(f"{section}.{axis}.{key}", f"绑定灵足电机 {target} 时须显式配置正值")

    provider = resolved.providers.get(qyg_modules.SHOOT_CAPABILITY)
    if provider and provider != "Shoot":
        section = "custom_" + provider.lower()
        ratio = values.get(section, {}).get("loader_gear_ratio")
        if isinstance(ratio, (int, float)) and ratio < 0:
            error(f"{section}.loader_gear_ratio", "须为正值或 0（沿用型号默认减速比）")

    provider = resolved.providers.get(qyg_modules.CHASSIS_CAPABILITY)
    if not provider:
        return diags
    section = "chassis" if provider == "Chassis" else "custom_" + provider.lower()
    chassis = values.get(section, {})
    pid = chassis.get("m2006_speed_pid")
    if "m2006_gear_ratio" in chassis and isinstance(pid, dict) and all(
        key in pid for key in ("kp", "output_limit", "integral_limit", "d_filter_cutoff_hz")
    ) and any(
        role.startswith("chassis_wheel_") and resolved.motors[target].dji_model == "M2006"
        for role, target in resolved.app_motors.items()
    ):
        if chassis["m2006_gear_ratio"] <= 0:
            error(f"{section}.m2006_gear_ratio", "须填写 M2006 实际减速比（正值）")
        if pid["kp"] <= 0:
            error(f"{section}.m2006_speed_pid.kp", "须填写 M2006 速度环比例增益（正值）")
        if not 0 < pid["output_limit"] <= 10000:
            error(f"{section}.m2006_speed_pid.output_limit", "须在 C610 电流指令范围 (0, 10000] 内")
        if not 0 <= pid["integral_limit"] <= pid["output_limit"]:
            error(f"{section}.m2006_speed_pid.integral_limit", "须在 0 到输出限幅之间")
        if pid["d_filter_cutoff_hz"] < 0:
            error(f"{section}.m2006_speed_pid.d_filter_cutoff_hz", "不能为负数")
    return diags


def run_check(spec: dict, params_arg: str | None = None, manifest_arg: str | None = None) -> int:
    import qyg_modules

    resolved = qyg_modules.resolve_manifest(ROOT, manifest_arg)
    params_path = resolve_params_path(params_arg) if params_arg is not None else resolved.params_path
    values, _, locations, diags = validate_config(spec, sync=False, params_path=params_path)
    if not has_errors(diags):
        diags.extend(validate_motor_params(resolved, values, locations, params_path))
    _, schema_diags = check_schema(spec)
    _, mod_schema_diags = qyg_modules.check_manifest_schema(ROOT)
    mod_diags = [
        Diagnostic(d.severity, d.location, None, None, "", d.message)
        for d in [*resolved.diagnostics, *mod_schema_diags]
    ]
    if (ROOT / "H7_BSP.ioc").is_file() and not resolved.has_errors:
        import qyg_bsp
        props = qyg_bsp._parse_ioc_props(ROOT / "H7_BSP.ioc")
        for msg in qyg_bsp.device_binding_errors(props, resolved.peripherals):
            mod_diags.append(Diagnostic("error", rel_posix(resolved.path, ROOT), None, None, "", msg))
    all_diags = [*diags, *schema_diags, *mod_diags]
    errors = [d for d in all_diags if d.severity == "error"]
    notes = [d for d in all_diags if d.severity != "error"]
    if errors:
        print_diagnostics(errors, sys.stderr)
        if notes:
            print_diagnostics(notes, sys.stderr)
        return 1
    if notes:
        print_diagnostics(notes, sys.stdout)
        print(f"qyg check: 通过 (0 errors, {len(notes)} notes; manifest={resolved.name})")
    else:
        print(f"qyg check: 通过 (0 errors; manifest={resolved.name})")
    return 0


def run_status(spec: dict, definitions: dict, build_arg: str | None) -> int:
    import qyg_modules

    selected_build: Path | None = None
    candidates: list[Path] = []
    build_mode: str
    if build_arg is not None:
        candidate = resolve_build_dir_arg(build_arg)
        if not (candidate / "CMakeCache.txt").is_file():
            sys.exit(f"qyg: 构建目录无效或缺少 CMakeCache.txt: {build_arg}")
        selected_build = candidate.resolve()
        build_mode = "selected"
    else:
        candidates = discover_build_dirs()
        if not candidates:
            build_mode = "unconfigured"
        elif len(candidates) == 1:
            selected_build = candidates[0].resolve()
            build_mode = "selected"
        else:
            build_mode = "ambiguous"

    cache = parse_cmake_cache(selected_build / "CMakeCache.txt") if selected_build else {}
    selected_name = qyg_modules.get_active_manifest_name(ROOT)
    override = cache.get("H7_MODULE_MANIFEST", "")
    # Match if(H7_MODULE_MANIFEST) in CMakeLists.txt, including CMake false constants.
    if override.upper() in {"0", "OFF", "NO", "FALSE", "N", "IGNORE", "NOTFOUND"} or override.upper().endswith(
        "-NOTFOUND"
    ):
        override = ""
    active_name = override or selected_name
    active_resolved = qyg_modules.resolve_manifest(ROOT, active_name)
    params_path = active_resolved.params_path
    data, _, locations, diags = validate_config(spec, sync=False, params_path=params_path)
    errors = [d for d in diags if d.severity == "error"]
    schema_status, _ = check_schema(spec)
    mod_schema_status, _ = qyg_modules.check_manifest_schema(ROOT)

    if not params_path.exists():
        yaml_state = "缺失"
    elif errors:
        yaml_state = f"存在错误 ({len(errors)} 个错误)"
    else:
        yaml_state = "有效"

    if not active_resolved.path.is_file():
        manifest_state = "缺失"
    elif active_resolved.has_errors:
        err_count = sum(1 for d in active_resolved.diagnostics if d.severity == "error")
        manifest_state = f"存在错误 ({err_count} 个错误)"
    else:
        manifest_state = "有效"

    schema_labels = {
        "synced": "已同步",
        "stale": "已过期（需运行 qyg sync）",
        "missing": "缺失（需运行 qyg sync）",
    }
    schema_state = schema_labels[schema_status]

    print(f"Project root: {ROOT.as_posix()}")
    if override:
        print(f"CMake override: H7_MODULE_MANIFEST={override} (qyg select: {selected_name})")
    print(f"YAML config:  {rel_posix(params_path, ROOT)} ({yaml_state})")
    print(f"Schema:       {rel_posix(SCHEMA, ROOT)} ({schema_state})")
    print(f"Manifest:     {rel_posix(active_resolved.path, ROOT)} ({manifest_state})")
    print(f"Manifest schema: {qyg_modules.MANIFEST_SCHEMA_REL.as_posix()} ({schema_labels[mod_schema_status]})")
    control = "invalid" if active_resolved.has_errors else active_resolved.control_source or "generated"
    print(f"Control task: {control}")
    if "RobotCmd" in active_resolved.active_apps:
        print(f"Input policy: {active_resolved.input_policy or qyg_modules.DEFAULT_INPUT_POLICY}")
    print(f"Apps:         {', '.join(active_resolved.manual_apps) or '(无)'}")
    print(f"Motors:       {len(active_resolved.motors)} 台")
    print(f"Drivers:      {', '.join(sorted(active_resolved.active_drivers)) or '(无)'}")
    auto_all = [*active_resolved.auto_apps, *active_resolved.auto_deps]
    print(f"Auto deps:    {', '.join(auto_all) or '(无)'}")

    gen_mod_info: dict[str, object] | None = None
    mod_gen_status = "missing"
    param_gen_status = "missing"
    outdated_params: list[str] = []
    elf_exists = False
    elf_older_than_mod_gen = False
    elf_older_than_param_gen = False
    build_manifest = active_name
    if build_mode == "unconfigured":
        print("Build dir:    未配置")
        print("Build manifest: 未配置")
        print("Build type:   未配置")
        print("Module gen:   未配置")
        print("Generated:    未配置")
        print("Firmware:     未配置")
    elif build_mode == "ambiguous":
        listed = ", ".join(rel_posix(p, ROOT) for p in candidates)
        print(f"Build dir:    存在多个候选，请使用 --build <目录> 指定: {listed}")
        print("Build manifest: 未指定")
        print("Build type:   未指定")
        print("Module gen:   未指定")
        print("Generated:    未指定")
        print("Firmware:     未指定")
    else:
        assert selected_build is not None
        gen_dir = selected_build / "generated"
        gen_mod_info = qyg_modules.parse_generated_cmake_fragment(gen_dir)
        configured_manifest = (
            str(gen_mod_info["manifest"])
            if gen_mod_info is not None and gen_mod_info["manifest"]
            else cache.get("H7_ACTIVE_MANIFEST")
        )
        build_manifest = configured_manifest or active_name
        build_type = cache.get("CMAKE_BUILD_TYPE") or "Debug"

        mod_gen_status, mod_gen_changed = qyg_modules.check_generated_module_artifacts(
            ROOT, active_resolved, gen_dir
        )
        if mod_gen_status == "invalid":
            mod_gen_state = "无法比对（清单无效）"
        elif mod_gen_status == "missing":
            mod_gen_state = "未生成（需执行配置/构建）"
        elif mod_gen_status == "synced":
            mod_gen_state = "已同步"
        else:
            mod_gen_state = f"已过期（{', '.join(mod_gen_changed)}；需重新构建）"

        param_mtimes: list[int] = []
        if not params_path.exists() or errors or data is None:
            param_gen_status = "invalid"
            gen_state = "无法比对（YAML 无效）"
        else:
            existing = 0
            outdated_params = []
            for name, definition in definitions.items():
                header_path = gen_dir / f"{name}_config_values.hpp"
                expected_content = generate(
                    name, definition, spec.get(name, {}), data.get(name, {}), locations,
                    output_dir=gen_dir, params_path=params_path
                )
                if header_path.is_file():
                    existing += 1
                    param_mtimes.append(header_path.stat().st_mtime_ns)
                    if header_path.read_text(encoding="utf-8") != expected_content:
                        outdated_params.append(name)
                else:
                    outdated_params.append(name)
            if existing == 0:
                param_gen_status = "missing"
                gen_state = "未生成（需执行构建）"
            elif not outdated_params:
                param_gen_status = "synced"
                gen_state = "已同步"
            else:
                param_gen_status = "stale"
                gen_state = f"已过期（{', '.join(outdated_params)}；需重新构建）"
        param_gen_mtime_ns = max(param_mtimes) if param_mtimes else None

        elf_path = selected_build / "H7_Framework.elf"
        elf_exists = elf_path.is_file()
        elf_mtime_ns = elf_path.stat().st_mtime_ns if elf_exists else None
        elf_older_than_mod_gen = (
            elf_exists
            and gen_mod_info is not None
            and elf_mtime_ns is not None
            and elf_mtime_ns < int(gen_mod_info["mtime_ns"])  # type: ignore[arg-type]
        )
        elf_older_than_param_gen = (
            elf_exists
            and param_gen_mtime_ns is not None
            and elf_mtime_ns is not None
            and elf_mtime_ns < param_gen_mtime_ns
        )

        if not elf_exists:
            firmware_state = "未构建"
        elif mod_gen_status != "synced":
            firmware_state = "已过期（清单已变更，需重新构建）"
        elif param_gen_status != "synced":
            firmware_state = "已过期（参数已变更，需重新构建）"
        elif (active_resolved.control_source and elf_mtime_ns is not None
              and (ROOT / active_resolved.control_source).stat().st_mtime_ns > elf_mtime_ns):
            firmware_state = "已过期（手写控制任务已修改，需重新构建）"
        elif (active_resolved.input_policy and "RobotCmd" in active_resolved.active_apps and elf_mtime_ns is not None
              and (ROOT / active_resolved.input_policy).stat().st_mtime_ns > elf_mtime_ns):
            firmware_state = "已过期（输入策略已修改，需重新构建）"
        elif elf_older_than_mod_gen or elf_older_than_param_gen:
            firmware_state = "已过期（生成文件已更新，需重新构建）"
        else:
            firmware_state = "最新"

        manifest_note = ""
        if build_manifest != active_name:
            manifest_note = f" (与当前选中清单 {active_name} 不同，下次构建将重新配置)"

        print(f"Build dir:    {rel_posix(selected_build, ROOT)}")
        print(f"Build manifest: {build_manifest}{manifest_note}")
        print(f"Build type:   {build_type}")
        print(f"Module gen:   {rel_posix(gen_dir, ROOT)} ({mod_gen_state})")
        print(f"Generated:    {rel_posix(gen_dir, ROOT)} ({gen_state})")
        print(f"Firmware:     {rel_posix(elf_path, ROOT)} ({firmware_state})")

    def enabled(name: str, defines: dict) -> bool:
        if name in qyg_modules.PARAM_SECTION_TO_MACRO and defines.get("H7_CUSTOM_" + name.upper()):
            return False
        macro = qyg_modules.PARAM_SECTION_TO_MACRO.get(name, "H7_APP_" + name.removeprefix("custom_").upper())
        return bool(defines.get(macro, 0))

    print("Modules:")
    error_paths = [d.path for d in errors]
    for name in spec:
        if not params_path.exists():
            param_state = "参数缺失"
        elif isinstance(data, dict) and name in data and not any(
            p == name or p.startswith(name + ".") or p.startswith(name + "[") for p in error_paths
        ):
            param_state = "参数已配置"
        elif any(p == name or p.startswith(name + ".") or p.startswith(name + "[") for p in error_paths):
            param_state = "参数存在错误"
        else:
            param_state = "参数缺失"

        if build_mode == "unconfigured":
            fw_state = "固件未配置"
        elif build_mode == "ambiguous":
            fw_state = "固件未指定"
        elif gen_mod_info is None:
            fw_state = "未生成（需执行配置/构建）"
        else:
            defines = gen_mod_info["defines"]
            assert isinstance(defines, dict)
            configured_on = enabled(name, defines)
            configured_manifest = str(gen_mod_info["manifest"] or build_manifest)
            desired_on = enabled(name, active_resolved.defines)
            if not elf_exists:
                fw_state = (
                    f"尚未构建（已配置启用 {configured_manifest}，需执行构建）"
                    if configured_on
                    else f"尚未构建（未启用 {configured_manifest}）"
                )
            elif elf_older_than_mod_gen:
                fw_state = (
                    f"待重新构建（已配置启用 {configured_manifest}，ELF 已过期）"
                    if configured_on
                    else f"待重新构建（未启用 {configured_manifest}，ELF 已过期）"
                )
            elif not active_resolved.has_errors and configured_on != desired_on:
                if not configured_on and desired_on:
                    reason = (
                        "清单已新增，需重新构建"
                        if configured_manifest == active_name
                        else f"已切至 {active_name}，需重新构建"
                    )
                    fw_state = f"固件未编入（{reason}）"
                else:
                    reason = (
                        "清单已移除，需重新构建"
                        if configured_manifest == active_name
                        else f"已切至 {active_name}，需重新构建"
                    )
                    fw_state = f"固件已编入（旧产物 {configured_manifest}；{reason}）"
            elif configured_on:
                if name in outdated_params or elf_older_than_param_gen or mod_gen_status != "synced":
                    fw_state = f"固件已编入（{configured_manifest}；配置已变更，需重新构建）"
                else:
                    fw_state = f"固件已编入 ({configured_manifest})"
            else:
                fw_state = f"固件未编入 ({configured_manifest})"
        print(f"  {name:<10} {param_state} | {fw_state}")
    return 0


def copy_app(builtin: str, name: str, manifest: str | None) -> Path:
    """Copy a supported application without changing the active selection or its message contracts."""
    import qyg_modules as modules

    modules._check_app_name(name, modules.app_registry(ROOT))
    source = ROOT / modules.APP_DIR / builtin
    target = ROOT / modules.CUSTOM_APP_DIR / name
    if target.resolve() != target or target.exists() or target.is_symlink():
        raise ValueError(f"应用目录已存在: {target}")
    params = resolve_params_path(manifest_arg=manifest)
    spec = contract()
    values, original, _, errors = validate_config(spec, params_path=params)
    if values is None or has_errors(errors):
        raise ValueError(f"复制前请先检查 {params} 的参数")
    section = "custom_" + name.lower()
    tuning = values[builtin.lower()]
    text = original + "\n" + yaml.safe_dump({section: tuning}, sort_keys=False, allow_unicode=True)
    # Keep public message types, role names and the Gimbal status ABI unchanged.
    helpers = {
        "Gimbal": [],
        "Chassis": ["SwerveKinematics.cpp", "ChassisDji.cpp", "ChassisDrive.hpp", "ChassisKinematics.hpp"],
        "Shoot": ["ShootFrictionDji.cpp", "ShootLoaderDji.cpp", "ShootDrive.hpp", "ShootDji.hpp"],
    }
    source_files = [f"{builtin}.cpp", f"{builtin}.hpp", f"{builtin}_Config.hpp", *helpers[builtin]]
    sources = [f for f in source_files if f.endswith(".cpp")]
    if modules.APP_MODULES[builtin].sources != tuple((modules.APP_DIR / builtin / f).as_posix() for f in sources):
        raise ValueError(f"内置 {builtin} 源文件列表已变化，无法按当前模板复制")
    renames = {f: f.replace(builtin, name) for f in source_files}
    if len(set(renames.values())) != len(source_files):
        raise ValueError("新应用名称与辅助文件冲突")
    replacements = {
        f"{builtin}_Init": f"{name}_Init", f"{builtin}_Update": f"{name}_Update",
        f"Make_{builtin}_Config": f"Make_{name}_Config", f"k{builtin}Config": f"k{name}Config",
        MODULES[builtin.lower()][1]: f"Struct_{name}_Config",
        f"{builtin}Context": f"{name}Context",
        "__GIMBAL_H" if builtin == "Gimbal" else f"{builtin.upper()}_H": f"QYG_{name.upper()}_HPP",
    }
    if builtin == "Gimbal":
        replacements.update(Gimbal_Default_Config=f"{name}_Default_Config",
                            Struct_Gimbal_Motor_Config=f"Struct_{name}_Motor_Config")
    if builtin == "Chassis":
        replacements["ChassisDefaults"] = f"{name}Defaults"
    token = re.compile(r"\b(" + "|".join(replacements) + r")\b")
    files = {}
    for filename, dest in renames.items():
        src = source / filename
        if src.resolve() != src:
            raise ValueError(f"不能从符号链接复制: {src}")
        content = token.sub(lambda match: replacements[match[0]], src.read_text(encoding="utf-8"))
        for header, renamed in renames.items():
            content = content.replace(f'"{header}"', f'"{renamed}"')
        files[dest] = content.replace(f'"{builtin.lower()}_config_values.hpp"', f'"{section}_config_values.hpp"')

    descriptor = yaml.safe_load((ROOT / modules.BUILTIN_APP_DIR / builtin / "module.yaml").read_text(encoding="utf-8"))
    files["module.yaml"] = yaml.safe_dump({
        "name": name, "sources": [renames[f] for f in sources],
        **{k: descriptor[k] for k in ("provides", "requires", "dji_tx_groups") if k in descriptor},
        "control": {"phase": "application", "period_ms": 1},
    }, sort_keys=False, allow_unicode=True)
    # Validate the snapshot and both schemas before replacing any existing configuration.
    target.mkdir(parents=True)
    created = []
    previous = {}
    changes = {}
    try:
        for filename, content in files.items():
            path = target / filename
            with path.open("x", encoding="utf-8") as stream:
                created.append(path)
                stream.write(content)
        problems = []
        if not modules.load_custom_app(ROOT, name, problems):
            raise ValueError(" / ".join(d.message for d in problems))
        spec = contract()
        check, _, _, diagnostics = read_params(text, spec, False, params_path=params)
        if has_errors(diagnostics) or check != {**values, section: tuning}:
            raise ValueError("复制后的参数无法通过校验，原参数未修改")
        changes = {
            SCHEMA: json.dumps(schema(spec), indent=2) + "\n",
            ROOT / modules.MANIFEST_SCHEMA_REL: modules.render_manifest_schema(ROOT),
            params: text,
        }
        if params.read_text(encoding="utf-8") != original:
            raise ValueError("参数已被外部修改，请刷新后再试")
        for path, content in changes.items():
            previous[path] = path.read_text(encoding="utf-8") if path.exists() else None
            write_changed(path, content)
    except Exception:
        for path, old in previous.items():
            if path.exists() and path.read_text(encoding="utf-8") == changes[path]:
                if old is None:
                    path.unlink()
                else:
                    write_changed(path, old)
        for path in created:
            if path.is_file() and path.read_text(encoding="utf-8") == files[path.name]:
                path.unlink()
        if not any(target.iterdir()):
            target.rmdir()
        raise
    return target


def main():
    import qyg_modules

    cli = argparse.ArgumentParser(prog="qyg")
    commands = cli.add_subparsers(required=True, dest="command")
    sync_cmd = commands.add_parser("sync", help="add missing defaults and update editor schemas")
    sync_cmd.add_argument("-p", "--params", metavar="PATH", help="override params YAML path")
    sync_cmd.add_argument("-m", "--manifest", metavar="NAME", help="override active manifest name")
    check_cmd = commands.add_parser("check", help="validate YAML parameters, schema, and active module manifest")
    check_cmd.add_argument("-p", "--params", metavar="PATH", help="override params YAML path")
    check_cmd.add_argument("-m", "--manifest", metavar="NAME", help="override active manifest name")
    status_cmd = commands.add_parser("status", help="show active YAML, module manifest, build dir, and generated status")
    status_cmd.add_argument("-B", "--build", metavar="PATH", help="CMake build directory to inspect")
    gen_cmd = commands.add_parser("gen", help="generate constexpr headers")
    gen_cmd.add_argument("output", type=Path)
    gen_cmd.add_argument("-p", "--params", metavar="PATH", help="override params YAML path")
    gen_cmd.add_argument("-m", "--manifest", metavar="NAME", help="override active manifest name")
    gen_mod_cmd = commands.add_parser("gen-modules", help="generate CMake/board/task/transport code from a module manifest")
    gen_mod_cmd.add_argument("output", type=Path)
    gen_mod_cmd.add_argument("-m", "--manifest", metavar="NAME", help="override active manifest name")
    select_cmd = commands.add_parser("select", help="select or show the active module manifest")
    select_cmd.add_argument("name", nargs="?", help="manifest name under Config/modules/<name>.yaml")
    add_cmd = commands.add_parser("add", help="add feature module(s) or motor driver(s) to a manifest")
    add_cmd.add_argument("items", nargs="+", help="module or driver names")
    add_cmd.add_argument("-m", "--manifest", metavar="NAME", help="target manifest (default: active)")
    rm_cmd = commands.add_parser("remove", help="remove feature module(s) or motor driver(s) from a manifest")
    rm_cmd.add_argument("items", nargs="+", help="module or driver names")
    rm_cmd.add_argument("-m", "--manifest", metavar="NAME", help="target manifest (default: active)")
    list_cmd = commands.add_parser("list", help="list manual modules, manual motor drivers, and auto dependencies")
    list_cmd.add_argument("-m", "--manifest", metavar="NAME", help="target manifest (default: active)")
    diff_cmd = commands.add_parser("diff", help="compare two manifests or two parameter YAML files")
    diff_cmd.add_argument("target_a", help="manifest name or YAML file path")
    diff_cmd.add_argument("target_b", help="manifest name or YAML file path")
    new_cmd = commands.add_parser("new", help="create a manifest or custom application")
    new_sub = new_cmd.add_subparsers(required=True, dest="new_command")
    new_app_cmd = new_sub.add_parser("app", help="create User_File/Application/Custom/<name> with module.yaml")
    new_app_cmd.add_argument("name", help="application name, e.g. Arm")
    app_source = new_app_cmd.add_mutually_exclusive_group()
    app_source.add_argument("--from", dest="copy_from", choices=qyg_modules.COPYABLE_APPS, help="copy implementation and tuning")
    new_app_cmd.add_argument("-m", "--manifest", help="source manifest for --from")
    app_source.add_argument("--template", choices=tuple(qyg_modules.APP_TEMPLATES), help="input or disabled mechanism template")
    new_policy = new_sub.add_parser("policy", help="copy the default input mapping without enabling it")
    new_policy.add_argument("name", help="input policy name, e.g. Driver")
    new_control = new_sub.add_parser("control", help="copy generated Control_Task for manual editing, without enabling it")
    new_control.add_argument("-m", "--manifest", help="source manifest (default: active)")
    new_man_cmd = new_sub.add_parser("manifest", help="create Config/modules/<name>.yaml")
    new_man_cmd.add_argument("name", help="new manifest name")
    new_man_cmd.add_argument("--from", dest="from_name", default="default", help="template manifest name (default: default)")
    new_man_cmd.add_argument("-p", "--params", dest="params_rel", metavar="PATH", help="optional params YAML path relative to repo root")
    new_man_cmd.add_argument("--select", action="store_true", help="switch active manifest to the newly created one")
    commands.add_parser("doctor", help="check Python, CMake, Ninja, and GNU Arm toolchain environment")
    board_cmd = commands.add_parser("board", help="check CubeMX IOC peripherals, DMA, and manifest bindings")
    board_sub = board_cmd.add_subparsers(required=True, dest="board_command")
    board_check = board_sub.add_parser("check", help="check CubeMX integration, defaultTask, USB init, FDCAN RAM, DMA, NVIC, and manifest bindings")
    board_scope = board_check.add_mutually_exclusive_group()
    board_scope.add_argument("-m", "--manifest", help="only check hardware bindings for this manifest")
    board_scope.add_argument("--active", action="store_true", help="check the currently selected manifest")
    bsp_cmd = commands.add_parser("bsp", help="inspect CubeMX IOC BSP peripherals, DMA streams, and NVIC priorities")
    bsp_sub = bsp_cmd.add_subparsers(required=True, dest="bsp_command")
    bsp_inspect = bsp_sub.add_parser("inspect", help="show parsed UART/SPI/OSPI/ADC/FDCAN, DMA streams, and NVIC table")
    bsp_inspect.add_argument("--json", action="store_true", dest="as_json", help="output JSON for IDE integrations")
    bsp_inspect.add_argument("-m", "--manifest", metavar="NAME", help="overlay UART bindings from specified manifest")
    args = cli.parse_args()

    if args.command == "doctor":
        from qyg_board import run_doctor

        sys.exit(run_doctor(ROOT))
    if args.command == "board":
        from qyg_board import run_board_check

        if args.active:
            args.manifest = qyg_modules.get_active_manifest_name(ROOT)
        sys.exit(run_board_check(ROOT, args.manifest))
    if args.command == "bsp":
        from qyg_bsp import run_bsp_inspect

        sys.exit(run_bsp_inspect(ROOT, as_json=args.as_json, manifest_name=args.manifest))
    if args.command == "select":
        if args.name is None:
            current = qyg_modules.get_active_manifest_name(ROOT)
            available = qyg_modules.list_manifest_names(ROOT)
            print(f"当前模块清单: {current}")
            print(f"可用清单: {', '.join(available) or '无'}")
            sys.exit(0)
        target = qyg_modules.set_active_manifest_name(ROOT, args.name)
        print(f"已切换当前模块清单为: {args.name} ({rel_posix(target, ROOT)})")
        resolved = qyg_modules.resolve_manifest(ROOT, args.name)
        for d in resolved.diagnostics:
            print(f"{d.location}: {d.severity}: {d.message}", file=sys.stderr)
        sys.exit(1 if resolved.has_errors else 0)
    if args.command in ("add", "remove"):
        sys.exit(qyg_modules.edit_manifest_items(ROOT, args.command, args.items, args.manifest))
    if args.command == "list":
        sys.exit(qyg_modules.print_manifest_list(ROOT, args.manifest))
    if args.command == "gen-modules":
        resolved = qyg_modules.generate_module_artifacts(ROOT, args.manifest, args.output)
        if resolved.diagnostics:
            stream = sys.stderr if resolved.has_errors else sys.stdout
            for d in resolved.diagnostics:
                print(f"{d.location}: {d.severity}: {d.message}", file=stream)
        sys.exit(1 if resolved.has_errors else 0)

    if args.command == "new":
        if args.new_command == "policy":
            path = qyg_modules.create_input_policy(ROOT, args.name)
            print(f"已创建策略，尚未启用。清单可添加 input_policy: {rel_posix(path, ROOT)}")
            sys.exit(0)
        if args.new_command == "control":
            path = qyg_modules.create_control_task(ROOT, args.manifest)
            print(f"已创建 {rel_posix(path, ROOT)}，尚未切换控制任务。")
            sys.exit(0)
        if args.new_command == "app":
            if args.copy_from:
                directory = copy_app(args.copy_from, args.name, args.manifest)
                print(f"已复制到 {rel_posix(directory, ROOT)}，参数已独立保存。请在 apps 中用 {args.name} 替换 {args.copy_from}。")
                sys.exit(0)
            if args.manifest:
                sys.exit("new app -m 仅适用于 --from")
            directory = qyg_modules.create_app(ROOT, args.name, args.template)
            hint = (f"请在 apps 中用 {args.name} 替换原实现，模板默认初始化失败。"
                    if args.template in qyg_modules.APP_ROLES.values() else f"可用 qyg add {args.name} 启用。")
            print(f"已创建应用 {rel_posix(directory, ROOT)}，尚未启用。{hint}")
            sys.exit(0)

        created = qyg_modules.create_manifest(
            ROOT,
            args.name,
            from_name=args.from_name,
            params_rel=args.params_rel,
            select=args.select,
        )
        print(f"已创建模块清单: {rel_posix(created, ROOT)}")
        if args.select:
            print(f"已切换当前模块清单为: {args.name}")
        resolved = qyg_modules.resolve_manifest(ROOT, args.name)
        if not resolved.params_path.is_file():
            print(f"提示: 参数文件 {resolved.params_rel} 尚未创建，可运行 qyg sync 生成默认参数")
        sys.exit(0)

    definitions = param_modules()
    spec = contract(definitions)
    if args.command == "diff":
        sys.exit(run_diff(spec, args.target_a, args.target_b))
    if args.command == "check":
        sys.exit(run_check(spec, params_arg=args.params, manifest_arg=args.manifest))
    if args.command == "status":
        sys.exit(run_status(spec, definitions, args.build))

    params_path = resolve_params_path(args.params, args.manifest)
    is_sync = args.command == "sync"
    data, text, locations, diags = validate_config(spec, sync=is_sync, params_path=params_path)
    if not is_sync and not has_errors(diags) and (args.manifest or not args.params):
        resolved = qyg_modules.resolve_manifest(ROOT, args.manifest)
        diags.extend(validate_motor_params(resolved, data, locations, params_path))
    if has_errors(diags):
        print_diagnostics([d for d in diags if d.severity == "error"], sys.stderr)
        sys.exit(1)
    assert data is not None

    if is_sync:
        if not Path.cwd().resolve().is_relative_to(ROOT):
            raise ValueError(f"run sync inside {ROOT}")
        check_data, _, _, check_diags = read_params(text, spec, False, params_path=params_path)
        if has_errors(check_diags) or check_data != data:
            raise ValueError("sync did not preserve parameter values")
        params_path.parent.mkdir(parents=True, exist_ok=True)
        write_changed(params_path, text)
        write_changed(SCHEMA, json.dumps(schema(spec), indent=2) + "\n")
        qyg_modules.sync_manifest_schema(ROOT)
        print("YAML and schema are in sync.")
    else:
        output_dir = args.output
        headers = {
            name: generate(
                name, definition, spec.get(name, {}), data.get(name, {}), locations,
                output_dir=output_dir, params_path=params_path
            )
            for name, definition in definitions.items()
        }
        output_dir.mkdir(parents=True, exist_ok=True)
        for name, header in headers.items():
            write_changed(output_dir / f"{name}_config_values.hpp", header)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, yaml.YAMLError) as error:
        sys.exit(f"qyg: {error}")
