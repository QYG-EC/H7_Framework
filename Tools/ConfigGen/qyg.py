#!/usr/bin/env python3
"""Sync editable YAML defaults from Application headers, or emit constexpr builders."""
import argparse
from dataclasses import dataclass
import json
import math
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


@dataclass
class Field:
    member: str
    kind: str
    default: object
    conversion: str = ""
    constant: bool = False


def scalar(text, kind, path):
    if kind == "GimbalGyroAxis" and text in ("X", "Y", "Z"):
        return text
    if kind == "bool" and text in ("true", "false"):
        return text == "true"
    if kind in UINT_MAX and re.fullmatch(r"0|[1-9]\d*|0x[\da-fA-F]+", text):
        value = int(text, 0)
        if value <= UINT_MAX[kind]:
            return value
    if kind == "float" and re.fullmatch(r"[+-]?(?:\d+\.?\d*|\.\d+)(?:[Ee][+-]?\d+)?", text):
        value = float(text)
        if math.isfinite(value) and abs(value) <= 3.4028234663852886e38:
            return value
    raise ValueError(f"{path}: expected {kind}, got {text!r}")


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
        decl = re.fullmatch(r"(?:inline )?(?:constexpr )?(\w+)\s+(\w+)(?:\[(\d+)\])?\s*(?:=\s*(.+)|(\{.*\}))", statement, re.S)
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
        return {"type": "object", "additionalProperties": False, "required": list(spec),
                "properties": {k: schema(v) for k, v in spec.items()}}
    if isinstance(spec, list):
        item = schema(spec[0])
        del item["default"]
        return {"type": "array", "minItems": len(spec), "maxItems": len(spec),
                "items": item, "default": defaults(spec)}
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
    while not isinstance(node, yaml.ScalarNode) and not node.flow_style:
        node = node.value[-1][1] if isinstance(node, yaml.MappingNode) else node.value[-1]
    return node.end_mark.index


def read_params(text, spec, sync):
    # Insert only missing keys at a block boundary. Keep user comments, ordering and numeric spelling.
    additions = []

    def read(node, rule, path):
        if isinstance(rule, Field):
            if not isinstance(node, yaml.ScalarNode) or (node.style and rule.kind != "GimbalGyroAxis"):
                raise ValueError(f"{path}: expected unquoted {rule.kind}")
            return scalar(node.value, rule.kind, path)
        if isinstance(rule, list):
            if not isinstance(node, yaml.SequenceNode) or len(node.value) != len(rule):
                raise ValueError(f"{path}: expected exactly {len(rule)} items")
            return [read(n, rule[i], f"{path}[{i}]") for i, n in enumerate(node.value)]
        if not isinstance(node, yaml.MappingNode):
            raise ValueError(f"{path}: expected a mapping")
        values = {}
        for key, child in node.value:
            name = key.value
            full = f"{path}.{name}" if path else name
            if not isinstance(name, str) or name not in rule:
                raise ValueError(f"{full}: unknown field (line {key.start_mark.line + 1})")
            if name in values:
                raise ValueError(f"{full}: duplicate field (line {key.start_mark.line + 1})")
            values[name] = read(child, rule[name], full)
        # Insert beside the preceding declared field, keeping tuned values and their comments intact.
        if len(values) == len(rule):
            return values
        locations = {key.value: child for key, child in node.value}
        offset = node.start_mark.index - node.start_mark.column
        blocks = {}
        for name, child_rule in rule.items():
            if name in locations:
                offset = text.find("\n", last_value(locations[name])) + 1 or len(text)
                continue
            if not sync:
                raise ValueError(f"{path}: missing {name}. Run qyg sync")
            if node.flow_style:
                raise ValueError(f"{path}: expand inline mapping before sync")
            values[name] = defaults(child_rule)
            blocks.setdefault(offset, {})[name] = values[name]
        for offset, block in blocks.items():
            snippet = yaml.safe_dump(block, sort_keys=False)
            additions.append((offset, indent(snippet, " " * node.start_mark.column)))
        return values

    if any(isinstance(token, (yaml.tokens.AliasToken, yaml.tokens.AnchorToken, yaml.tokens.TagToken))
           for token in yaml.scan(text)):
        raise ValueError("use plain YAML values without anchors, aliases or tags")
    data = read(yaml.compose(text, Loader=yaml.SafeLoader), spec, "")
    for offset, block in reversed(sorted(additions, key=lambda change: change[0])):
        if offset and text[offset - 1] != "\n":
            block = "\n" + block
        text = text[:offset] + block + text[offset:]
    return data, text


def literal(spec, value):
    if spec.kind == "GimbalGyroAxis":
        return "GimbalGyroAxis::" + value
    if spec.conversion:
        return f"{spec.conversion}({value})"
    suffix = {"float": "f", "bool": "", "uint64_t": "ULL"}.get(spec.kind, "U")
    return str(value).lower() + suffix


def generate(name, spec, values):
    _, struct, namespace = MODULES[name]
    lines = ["// Generated from Config/robot_params.yaml. Do not edit.", "#pragma once", ""]
    if name == "keyboard" and not 0 < values["slow_scale"] <= values["normal_scale"] <= 1:
        raise ValueError("keyboard requires 0 < slow_scale <= normal_scale <= 1")
    if namespace:
        if not struct:
            lines.extend([f"namespace {namespace}Config", "{"])
        for key, item in spec.items():
            if isinstance(item, Field) and item.constant:
                lines.append(f"inline constexpr {item.kind} {item.member} = {literal(item, values[key])};")
        if not struct:
            lines.append("}")
        lines.append("")

    def emit(fields, data, prefix):
        for key, item in fields.items():
            value = data[key]
            if isinstance(item, dict):
                emit(item, value, prefix + key + ".")
            elif isinstance(item, list):
                for i, entry in enumerate(item):
                    lines.append(f"    {prefix}{entry.member}[{i}] = {{{literal(entry, value[i])}}};")
            elif not item.constant:
                lines.append(f"    {prefix}{item.member} = {{{literal(item, value)}}};")

    if struct:
        lines.extend([f"inline constexpr {struct} Make_{name.title()}_Config()", "{", f"    {struct} cfg{{}};"])
        emit(spec, values, "cfg.")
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


def main():
    cli = argparse.ArgumentParser(prog="qyg")
    commands = cli.add_subparsers(required=True, dest="command")
    commands.add_parser("sync", help="add missing defaults and update the editor schema")
    commands.add_parser("gen", help="generate constexpr headers").add_argument("output", type=Path)
    args = cli.parse_args()
    spec = contract()
    if args.command == "sync" and not PARAMS.exists():
        text = "# yaml-language-server: $schema=./robot_params.schema.json\n" + yaml.safe_dump(defaults(spec), sort_keys=False)
    else:
        text = PARAMS.read_text(encoding="utf-8")
    data, text = read_params(text, spec, args.command == "sync")
    headers = {name: generate(name, spec[name], data[name]) for name in MODULES}
    if args.command == "sync":
        if not Path.cwd().resolve().is_relative_to(ROOT):
            raise ValueError(f"run sync inside {ROOT}")
        if read_params(text, spec, False)[0] != data:
            raise ValueError("sync did not preserve parameter values")
        write_changed(PARAMS, text)
        write_changed(SCHEMA, json.dumps(schema(spec), indent=2) + "\n")
        print("YAML and schema are in sync.")
    else:
        args.output.mkdir(parents=True, exist_ok=True)
        for name, header in headers.items():
            write_changed(args.output / f"{name}_config_values.hpp", header)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, yaml.YAMLError) as error:
        sys.exit(f"qyg: {error}")
