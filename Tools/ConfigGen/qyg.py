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
        if not statement or re.match(r"FDCAN_HandleTypeDef\s*\*|static constexpr ", statement):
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


def contract():
    modules = {}
    for name, (path, struct, namespace) in MODULES.items():
        header = ROOT / f"User_File/Application/{path}_Config.hpp"
        source = re.sub(r"//.*", "", header.read_text(encoding="utf-8"))
        modules[name] = fields(source, struct) if struct else {}
        if namespace:
            modules[name].update(fields(source, namespace + "Defaults"))
    return modules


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


def read_params(
    text: str, spec: dict, sync: bool
) -> tuple[dict | None, str, dict[str, SourceLoc], list[Diagnostic]]:
    # Insert only missing keys at a block boundary. Keep user comments, ordering and numeric spelling.
    params_rel = rel_posix(PARAMS, ROOT)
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


def validate_modules(data: dict | None, locations: dict[str, SourceLoc]) -> list[Diagnostic]:
    if not isinstance(data, dict):
        return []
    params_rel = rel_posix(PARAMS, ROOT)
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
    spec: dict, sync: bool = False
) -> tuple[dict | None, str, dict[str, SourceLoc], list[Diagnostic]]:
    if sync and not PARAMS.exists():
        text = "# yaml-language-server: $schema=./robot_params.schema.json\n" + yaml.safe_dump(
            defaults(spec), sort_keys=False
        )
    elif not PARAMS.exists():
        params_rel = rel_posix(PARAMS, ROOT)
        return (
            None,
            "",
            {},
            [Diagnostic("error", params_rel, None, None, "", "配置文件不存在，请运行 qyg sync 生成")],
        )
    else:
        text = PARAMS.read_text(encoding="utf-8")
    data, text, locations, diagnostics = read_params(text, spec, sync)
    diagnostics.extend(validate_modules(data, locations))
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
    spec: dict,
    values: dict,
    locations: dict[str, SourceLoc],
    output_dir: Path | None = None,
) -> str:
    _, struct, namespace = MODULES[name]
    lines = ["// Generated from Config/robot_params.yaml. Do not edit.", "#pragma once", ""]
    use_line_map = output_dir is not None
    yaml_line_path = ""
    header_line_path = ""
    current_file: str | None = None
    next_yaml_line: int | None = None

    if use_line_map:
        base_dir = output_dir.resolve().parent
        yaml_line_path = c_escape(rel_posix(PARAMS, base_dir))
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
        lines.extend([f"inline constexpr {struct} Make_{name.title()}_Config()", "{", f"    {struct} cfg{{}};"])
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


def run_check(spec: dict) -> int:
    import qyg_modules

    _, _, _, diags = validate_config(spec, sync=False)
    _, schema_diags = check_schema(spec)
    resolved = qyg_modules.resolve_manifest(ROOT)
    mod_diags = [
        Diagnostic(d.severity, d.location, None, None, "", d.message)
        for d in resolved.diagnostics
    ]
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


def run_status(spec: dict, build_arg: str | None) -> int:
    import qyg_modules

    data, _, locations, diags = validate_config(spec, sync=False)
    errors = [d for d in diags if d.severity == "error"]
    schema_status, _ = check_schema(spec)
    active_name = qyg_modules.get_active_manifest_name(ROOT)
    active_resolved = qyg_modules.resolve_manifest(ROOT, active_name)

    if not PARAMS.exists():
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

    print(f"Project root: {ROOT.as_posix()}")
    print(f"YAML config:  {rel_posix(PARAMS, ROOT)} ({yaml_state})")
    print(f"Schema:       {rel_posix(SCHEMA, ROOT)} ({schema_state})")
    print(f"Manifest:     {rel_posix(active_resolved.path, ROOT)} ({manifest_state})")
    print(f"Manual mods:  {', '.join(active_resolved.manual_features) or '(无)'}")
    print(f"Drivers:      {', '.join(active_resolved.manual_drivers) or '(无)'}")
    auto_all = [*active_resolved.auto_features, *active_resolved.auto_deps]
    print(f"Auto deps:    {', '.join(auto_all) or '(无)'}")

    fw_resolved = None
    if build_mode == "unconfigured":
        print("Build dir:    未配置")
        print("Build manifest: 未配置")
        print("Build type:   未配置")
        print("Generated:    未配置")
    elif build_mode == "ambiguous":
        listed = ", ".join(rel_posix(p, ROOT) for p in candidates)
        print(f"Build dir:    存在多个候选，请使用 --build <目录> 指定: {listed}")
        print("Build manifest: 未指定")
        print("Build type:   未指定")
        print("Generated:    未指定")
    else:
        assert selected_build is not None
        cache = parse_cmake_cache(selected_build / "CMakeCache.txt")
        build_manifest = cache.get("H7_ACTIVE_MANIFEST") or active_name
        build_type = cache.get("CMAKE_BUILD_TYPE") or "Debug"
        fw_resolved = (
            active_resolved
            if build_manifest == active_name
            else qyg_modules.resolve_manifest(ROOT, build_manifest)
        )
        gen_dir = selected_build / "generated"
        if not PARAMS.exists() or errors or data is None:
            gen_state = "无法比对（YAML 无效）"
        else:
            existing = 0
            outdated = []
            for name in MODULES:
                header_path = gen_dir / f"{name}_config_values.hpp"
                expected_content = generate(name, spec[name], data[name], locations, output_dir=gen_dir)
                if header_path.is_file():
                    existing += 1
                    if header_path.read_text(encoding="utf-8") != expected_content:
                        outdated.append(name)
                else:
                    outdated.append(name)
            if existing == 0:
                gen_state = "未生成（需执行构建）"
            elif not outdated:
                gen_state = "已同步"
            else:
                gen_state = f"已过期（{', '.join(outdated)}；需重新构建）"

        manifest_note = ""
        if build_manifest != active_name:
            manifest_note = f" (与当前选中清单 {active_name} 不同，下次构建将重新配置)"

        print(f"Build dir:    {rel_posix(selected_build, ROOT)}")
        print(f"Build manifest: {build_manifest}{manifest_note}")
        print(f"Build type:   {build_type}")
        print(f"Generated:    {rel_posix(gen_dir, ROOT)} ({gen_state})")

    print("Modules:")
    error_paths = [d.path for d in errors]
    for name in MODULES:
        if not PARAMS.exists():
            param_state = "参数缺失"
        elif isinstance(data, dict) and name in data and not any(
            p == name or p.startswith(name + ".") or p.startswith(name + "[") for p in error_paths
        ):
            param_state = "参数已配置"
        elif any(p == name or p.startswith(name + ".") or p.startswith(name + "[") for p in error_paths):
            param_state = "参数存在错误"
        else:
            param_state = "参数缺失"

        feat_name = qyg_modules.PARAM_SECTION_TO_FEATURE[name]
        if build_mode == "unconfigured":
            fw_state = "固件未配置"
        elif build_mode == "ambiguous":
            fw_state = "固件未指定"
        else:
            assert fw_resolved is not None
            if feat_name in fw_resolved.active_features:
                fw_state = f"固件已编入 ({fw_resolved.name})"
            else:
                fw_state = f"固件未编入 ({fw_resolved.name})"
        print(f"  {name:<10} {param_state} | {fw_state}")
    return 0


def main():
    cli = argparse.ArgumentParser(prog="qyg")
    commands = cli.add_subparsers(required=True, dest="command")
    commands.add_parser("sync", help="add missing defaults and update the editor schema")
    commands.add_parser("check", help="validate YAML parameters, schema, and active module manifest")
    status_cmd = commands.add_parser("status", help="show active YAML, module manifest, build dir, and generated status")
    status_cmd.add_argument("-B", "--build", metavar="PATH", help="CMake build directory to inspect")
    commands.add_parser("gen", help="generate constexpr headers").add_argument("output", type=Path)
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
    commands.add_parser("doctor", help="check Python, CMake, Ninja, and GNU Arm toolchain environment")
    board_cmd = commands.add_parser("board", help="check CubeMX IOC peripherals, DMA, and manifest bindings")
    board_sub = board_cmd.add_subparsers(required=True, dest="board_command")
    board_sub.add_parser("check", help="check CubeMX integration, defaultTask, USB init, FDCAN RAM, DMA, and manifest bindings")
    args = cli.parse_args()

    if args.command == "doctor":
        from qyg_board import run_doctor

        sys.exit(run_doctor(ROOT))
    if args.command == "board":
        from qyg_board import run_board_check

        sys.exit(run_board_check(ROOT))
    if args.command == "select":
        import qyg_modules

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
        import qyg_modules

        sys.exit(qyg_modules.edit_manifest_items(ROOT, args.command, args.items, args.manifest))
    if args.command == "list":
        import qyg_modules

        sys.exit(qyg_modules.print_manifest_list(ROOT, args.manifest))
    if args.command == "gen-modules":
        import qyg_modules

        resolved = qyg_modules.generate_module_artifacts(ROOT, args.manifest, args.output)
        if resolved.diagnostics:
            stream = sys.stderr if resolved.has_errors else sys.stdout
            for d in resolved.diagnostics:
                print(f"{d.location}: {d.severity}: {d.message}", file=stream)
        sys.exit(1 if resolved.has_errors else 0)

    spec = contract()
    if args.command == "check":
        sys.exit(run_check(spec))
    if args.command == "status":
        sys.exit(run_status(spec, args.build))

    is_sync = args.command == "sync"
    data, text, locations, diags = validate_config(spec, sync=is_sync)
    if has_errors(diags):
        print_diagnostics([d for d in diags if d.severity == "error"], sys.stderr)
        sys.exit(1)
    assert data is not None

    if is_sync:
        if not Path.cwd().resolve().is_relative_to(ROOT):
            raise ValueError(f"run sync inside {ROOT}")
        check_data, _, _, check_diags = read_params(text, spec, False)
        if has_errors(check_diags) or check_data != data:
            raise ValueError("sync did not preserve parameter values")
        write_changed(PARAMS, text)
        write_changed(SCHEMA, json.dumps(schema(spec), indent=2) + "\n")
        print("YAML and schema are in sync.")
    else:
        output_dir = args.output
        headers = {
            name: generate(name, spec[name], data[name], locations, output_dir=output_dir)
            for name in MODULES
        }
        output_dir.mkdir(parents=True, exist_ok=True)
        for name, header in headers.items():
            write_changed(output_dir / f"{name}_config_values.hpp", header)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, yaml.YAMLError) as error:
        sys.exit(f"qyg: {error}")
