"""Static analyzers for URDF/Xacro, SDF, ros_gz_bridge, Cartographer Lua, Nav2 YAML, and Launch.py.

Zero ROS 2 installation required. Pure Python 3.10+ stdlib with optional PyYAML support.
"""

from __future__ import annotations

import ast
from collections import defaultdict, deque
from dataclasses import dataclass, field
import math
import operator
from pathlib import Path
import re
from typing import Any
import xml.etree.ElementTree as ET

try:
    import yaml as _pyyaml  # type: ignore[import-untyped]
except ImportError:  # pragma: no cover - tested via _safe_load_yaml_fallback
    _pyyaml = None

SEVERITY_ERROR = "ERROR"
SEVERITY_WARN = "WARN"
SEVERITY_INFO = "INFO"

_EXCLUDED_DIRS = frozenset(
    {
        ".git",
        ".hg",
        ".svn",
        "__pycache__",
        ".pytest_cache",
        "build",
        "install",
        "log",
        ".venv",
        "venv",
        "node_modules",
        "demo_output",
    }
)

_CANONICAL_ROS_TYPES: dict[str, str] = {
    "rosgraph_msgs/msg/clock": "rosgraph_msgs/msg/Clock",
    "geometry_msgs/msg/twist": "geometry_msgs/msg/Twist",
    "geometry_msgs/msg/twiststamped": "geometry_msgs/msg/TwistStamped",
    "geometry_msgs/msg/pose": "geometry_msgs/msg/Pose",
    "geometry_msgs/msg/posestamped": "geometry_msgs/msg/PoseStamped",
    "geometry_msgs/msg/transformstamped": "geometry_msgs/msg/TransformStamped",
    "nav_msgs/msg/odometry": "nav_msgs/msg/Odometry",
    "nav_msgs/msg/occupancygrid": "nav_msgs/msg/OccupancyGrid",
    "nav_msgs/msg/path": "nav_msgs/msg/Path",
    "sensor_msgs/msg/laserscan": "sensor_msgs/msg/LaserScan",
    "sensor_msgs/msg/imu": "sensor_msgs/msg/Imu",
    "sensor_msgs/msg/image": "sensor_msgs/msg/Image",
    "sensor_msgs/msg/camerainfo": "sensor_msgs/msg/CameraInfo",
    "sensor_msgs/msg/jointstate": "sensor_msgs/msg/JointState",
    "sensor_msgs/msg/pointcloud2": "sensor_msgs/msg/PointCloud2",
    "tf2_msgs/msg/tfmessage": "tf2_msgs/msg/TFMessage",
    "std_msgs/msg/string": "std_msgs/msg/String",
    "std_msgs/msg/bool": "std_msgs/msg/Bool",
    "std_msgs/msg/float64": "std_msgs/msg/Float64",
}

_CANONICAL_GZ_TYPES: dict[str, str] = {
    "gz.msgs.clock": "gz.msgs.Clock",
    "gz.msgs.twist": "gz.msgs.Twist",
    "gz.msgs.odometry": "gz.msgs.Odometry",
    "gz.msgs.model": "gz.msgs.Model",
    "gz.msgs.pose_v": "gz.msgs.Pose_V",
    "gz.msgs.pose": "gz.msgs.Pose",
    "gz.msgs.laserscan": "gz.msgs.LaserScan",
    "gz.msgs.imu": "gz.msgs.IMU",
    "gz.msgs.image": "gz.msgs.Image",
    "gz.msgs.camerainfo": "gz.msgs.CameraInfo",
    "gz.msgs.pointcloudpacked": "gz.msgs.PointCloudPacked",
    "gz.msgs.stringmsg": "gz.msgs.StringMsg",
    "gz.msgs.boolean": "gz.msgs.Boolean",
    "ignition.msgs.clock": "ignition.msgs.Clock",
    "ignition.msgs.imu": "ignition.msgs.IMU",
    "ignition.msgs.laserscan": "ignition.msgs.LaserScan",
}

_VALID_DIRECTIONS = frozenset({"GZ_TO_ROS", "ROS_TO_GZ", "BIDIRECTIONAL"})

_WORLD_LEVEL_GZ_PLUGINS = frozenset(
    {
        "gz::sim::systems::Physics",
        "gz::sim::systems::UserCommands",
        "gz::sim::systems::SceneBroadcaster",
        "gz::sim::systems::Sensors",
        "gz::sim::systems::Imu",
        "ignition::gazebo::systems::Physics",
        "ignition::gazebo::systems::UserCommands",
        "ignition::gazebo::systems::SceneBroadcaster",
        "ignition::gazebo::systems::Sensors",
        "ignition::gazebo::systems::Imu",
    }
)

_NAV2_NODE_KEYS = frozenset(
    {
        "amcl",
        "bt_navigator",
        "controller_server",
        "local_costmap",
        "global_costmap",
        "behavior_server",
        "velocity_smoother",
        "collision_monitor",
        "planner_server",
        "smoother_server",
        "waypoint_follower",
    }
)

_NAV2_STAMPED_NODES = frozenset(
    {"controller_server", "behavior_server", "velocity_smoother", "collision_monitor"}
)

_SAFE_BINOPS: dict[type[ast.operator], Any] = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
    ast.FloorDiv: operator.floordiv,
    ast.Mod: operator.mod,
    ast.Pow: operator.pow,
}

_SAFE_UNARYOPS: dict[type[ast.unaryop], Any] = {
    ast.UAdd: operator.pos,
    ast.USub: operator.neg,
}

_SAFE_FUNCS: dict[str, Any] = {
    "abs": abs,
    "min": min,
    "max": max,
    "round": round,
    "float": float,
    "int": int,
    "radians": math.radians,
    "degrees": math.degrees,
    "sin": math.sin,
    "cos": math.cos,
    "tan": math.tan,
    "sqrt": math.sqrt,
}

_XML_ENTITY_RE = re.compile(r"<!\s*ENTITY\b", re.IGNORECASE)
_XACRO_NS = "http://www.ros.org/wiki/xacro"
_XACRO_EXPR_RE = re.compile(r"\$\{([^{}]+)\}")
_XACRO_ARG_RE = re.compile(r"\$\(arg\s+([A-Za-z_][A-Za-z0-9_]*)\)")
_XACRO_FIND_RE = re.compile(r"\$\(find\s+([A-Za-z0-9_\-]+)\)")


@dataclass(frozen=True)
class Finding:
    """Single lint diagnostic."""

    rule_id: str
    severity: str
    category: str
    file: str
    line: int
    message: str
    fix_hint: str
    bug_ref: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "rule_id": self.rule_id,
            "severity": self.severity,
            "category": self.category,
            "file": self.file,
            "line": self.line,
            "message": self.message,
            "fix_hint": self.fix_hint,
            "bug_ref": self.bug_ref,
        }


@dataclass(frozen=True)
class TFEdge:
    """Directed TF joint edge parent -> child."""

    parent: str
    child: str
    joint_name: str
    joint_type: str
    xyz: tuple[float, float, float] | None
    file: str
    line: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "parent": self.parent,
            "child": self.child,
            "joint_name": self.joint_name,
            "joint_type": self.joint_type,
            "xyz": list(self.xyz) if self.xyz is not None else None,
            "file": self.file,
            "line": self.line,
        }


@dataclass
class TFGraph:
    """Aggregated TF2 kinematic tree metadata for visualization and cycle/orphan analysis."""

    links: list[str] = field(default_factory=list)
    edges: list[TFEdge] = field(default_factory=list)
    roots: list[str] = field(default_factory=list)
    cycles: list[list[str]] = field(default_factory=list)
    orphans: list[str] = field(default_factory=list)
    primary_root: str | None = None
    link_has_inertial: dict[str, bool] = field(default_factory=dict)
    error_links: set[str] = field(default_factory=set)

    def to_dict(self) -> dict[str, Any]:
        return {
            "links": self.links,
            "edges": [e.to_dict() for e in self.edges],
            "roots": self.roots,
            "cycles": self.cycles,
            "orphans": self.orphans,
            "primary_root": self.primary_root,
            "link_has_inertial": self.link_has_inertial,
            "error_links": sorted(self.error_links),
        }


@dataclass
class ScanReport:
    """Complete workspace lint report."""

    workspace: str
    distro: str
    scanned_files: dict[str, list[str]]
    findings: list[Finding]
    tf_graph: TFGraph
    wheel_metrics: dict[str, list[dict[str, Any]]] = field(default_factory=dict)
    sdf_worlds: list[str] = field(default_factory=list)

    @property
    def error_count(self) -> int:
        return sum(1 for f in self.findings if f.severity == SEVERITY_ERROR)

    @property
    def warn_count(self) -> int:
        return sum(1 for f in self.findings if f.severity == SEVERITY_WARN)

    @property
    def info_count(self) -> int:
        return sum(1 for f in self.findings if f.severity == SEVERITY_INFO)

    @property
    def passed(self) -> bool:
        return self.error_count == 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "workspace": self.workspace,
            "distro": self.distro,
            "passed": self.passed,
            "summary": {
                "errors": self.error_count,
                "warnings": self.warn_count,
                "infos": self.info_count,
                "total": len(self.findings),
                "tf_links": len(self.tf_graph.links),
                "tf_joints": len(self.tf_graph.edges),
                "tf_cycles": len(self.tf_graph.cycles),
                "tf_orphans": len(self.tf_graph.orphans),
            },
            "scanned_files": self.scanned_files,
            "sdf_worlds": self.sdf_worlds,
            "wheel_metrics": self.wheel_metrics,
            "tf_graph": self.tf_graph.to_dict(),
            "findings": [f.to_dict() for f in self.findings],
        }


def _rel_path(workspace: Path, path: Path) -> str:
    try:
        return path.resolve().relative_to(workspace.resolve()).as_posix()
    except ValueError:
        return path.as_posix()


def _read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="replace")


def _find_line(lines: list[str], pattern: str, start: int = 1) -> int:
    for idx in range(max(0, start - 1), len(lines)):
        if pattern in lines[idx]:
            return idx + 1
    return 0


def _find_regex_line(lines: list[str], regex: re.Pattern[str], start: int = 1) -> int:
    for idx in range(max(0, start - 1), len(lines)):
        if regex.search(lines[idx]):
            return idx + 1
    return 0


def _strip_ns(tag: str) -> str:
    if "}" in tag:
        return tag.split("}", 1)[1]
    return tag


def _is_xacro_tag(tag: str, local: str) -> bool:
    return tag == f"{{{_XACRO_NS}}}{local}" or tag == f"xacro:{local}"


def _parse_float(value: str | None) -> float | None:
    if value is None:
        return None
    text = value.strip()
    if not text:
        return None
    try:
        num = float(text)
    except ValueError:
        return None
    if math.isnan(num) or math.isinf(num):
        return None
    return num


def _parse_xyz(raw: str | None) -> tuple[float, float, float] | None:
    if not raw:
        return None
    parts = raw.strip().split()
    if len(parts) != 3:
        return None
    vals = [_parse_float(p) for p in parts]
    if any(v is None for v in vals):
        return None
    return (float(vals[0]), float(vals[1]), float(vals[2]))  # type: ignore[arg-type]


# ---------------------------------------------------------------------------
# Pure-Python safe YAML loader (fallback when PyYAML is not installed)
# ---------------------------------------------------------------------------

def _strip_yaml_comment(line: str) -> str:
    in_single = False
    in_double = False
    escaped = False
    for i, ch in enumerate(line):
        if escaped:
            escaped = False
            continue
        if ch == "\\" and in_double:
            escaped = True
            continue
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "#" and not in_single and not in_double:
            if i == 0 or line[i - 1].isspace():
                return line[:i].rstrip()
    return line.rstrip()


def _parse_yaml_scalar(raw: str) -> Any:
    text = raw.strip()
    if not text or text in ("~", "null", "Null", "NULL"):
        return None
    if len(text) >= 2 and text[0] == text[-1] and text[0] in ("'", '"'):
        return text[1:-1]
    lower = text.lower()
    if lower == "true":
        return True
    if lower == "false":
        return False
    if text.startswith("[") and text.endswith("]"):
        inner = text[1:-1].strip()
        if not inner:
            return []
        return [_parse_yaml_scalar(item) for item in _split_yaml_flow(inner)]
    if text.startswith("{") and text.endswith("}"):
        inner = text[1:-1].strip()
        if not inner:
            return {}
        out: dict[str, Any] = {}
        for item in _split_yaml_flow(inner):
            if ":" in item:
                k, v = item.split(":", 1)
                out[str(_parse_yaml_scalar(k))] = _parse_yaml_scalar(v)
        return out
    try:
        if re.fullmatch(r"[+-]?\d+", text):
            return int(text)
        return float(text)
    except ValueError:
        return text


def _split_yaml_flow(inner: str) -> list[str]:
    parts: list[str] = []
    buf: list[str] = []
    in_single = False
    in_double = False
    depth = 0
    for ch in inner:
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif not in_single and not in_double:
            if ch in "[{":
                depth += 1
            elif ch in "]}":
                depth -= 1
            elif ch == "," and depth == 0:
                parts.append("".join(buf))
                buf = []
                continue
        buf.append(ch)
    if buf:
        parts.append("".join(buf))
    return parts


def _split_yaml_kv(text: str) -> tuple[str, str] | None:
    in_single = False
    in_double = False
    for i, ch in enumerate(text):
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == ":" and not in_single and not in_double:
            if i + 1 == len(text) or text[i + 1].isspace():
                key = text[:i].strip()
                if len(key) >= 2 and key[0] == key[-1] and key[0] in ("'", '"'):
                    key = key[1:-1]
                return key, text[i + 1 :].strip()
    return None


def _safe_load_yaml_fallback(text: str) -> Any:
    """Minimal indentation-aware YAML subset loader for ROS 2 config files."""
    tokens: list[tuple[int, str]] = []
    for raw_line in text.splitlines():
        cleaned = _strip_yaml_comment(raw_line)
        stripped = cleaned.strip()
        if not stripped or stripped in ("---", "..."):
            continue
        indent = len(cleaned) - len(cleaned.lstrip(" "))
        tokens.append((indent, stripped))

    if not tokens:
        return None

    def parse_block(idx: int, min_indent: int) -> tuple[Any, int]:
        if idx >= len(tokens):
            return None, idx
        cur_indent, cur_text = tokens[idx]
        if cur_text == "-" or cur_text.startswith("- "):
            return parse_seq(idx, cur_indent)
        return parse_map(idx, cur_indent)

    def parse_seq(idx: int, seq_indent: int) -> tuple[list[Any], int]:
        items: list[Any] = []
        while idx < len(tokens):
            indent, text = tokens[idx]
            if indent < seq_indent or not (text == "-" or text.startswith("- ")):
                break
            if indent > seq_indent:
                break
            after = text[1:].strip()
            idx += 1
            if not after:
                if idx < len(tokens) and tokens[idx][0] > seq_indent:
                    val, idx = parse_block(idx, tokens[idx][0])
                    items.append(val)
                else:
                    items.append(None)
                continue
            kv = _split_yaml_kv(after)
            if kv is not None:
                key, val_str = kv
                entry: dict[str, Any] = {}
                item_indent = seq_indent + 2
                if val_str:
                    entry[key] = _parse_yaml_scalar(val_str)
                elif idx < len(tokens) and tokens[idx][0] > seq_indent:
                    sub_val, idx = parse_block(idx, tokens[idx][0])
                    entry[key] = sub_val
                else:
                    entry[key] = None
                while idx < len(tokens) and tokens[idx][0] > seq_indent:
                    m_indent, m_text = tokens[idx]
                    if m_text == "-" or m_text.startswith("- "):
                        break
                    item_indent = m_indent
                    m_kv = _split_yaml_kv(m_text)
                    if m_kv is None:
                        break
                    mk, mv = m_kv
                    idx += 1
                    if mv:
                        entry[mk] = _parse_yaml_scalar(mv)
                    elif idx < len(tokens) and tokens[idx][0] > item_indent:
                        sub_val, idx = parse_block(idx, tokens[idx][0])
                        entry[mk] = sub_val
                    else:
                        entry[mk] = None
                items.append(entry)
            else:
                items.append(_parse_yaml_scalar(after))
        return items, idx

    def parse_map(idx: int, map_indent: int) -> tuple[dict[str, Any], int]:
        mapping: dict[str, Any] = {}
        while idx < len(tokens):
            indent, text = tokens[idx]
            if indent < map_indent:
                break
            if indent > map_indent:
                break
            if text == "-" or text.startswith("- "):
                break
            kv = _split_yaml_kv(text)
            if kv is None:
                raise ValueError(f"Unsupported YAML line: {text!r}")
            key, val_str = kv
            idx += 1
            if val_str:
                mapping[key] = _parse_yaml_scalar(val_str)
            elif idx < len(tokens):
                next_indent, next_text = tokens[idx]
                if next_indent > map_indent or (
                    next_indent == map_indent
                    and (next_text == "-" or next_text.startswith("- "))
                ):
                    sub_val, idx = parse_block(idx, next_indent)
                    mapping[key] = sub_val
                else:
                    mapping[key] = None
            else:
                mapping[key] = None
        return mapping, idx

    result, _ = parse_block(0, tokens[0][0])
    return result


def load_yaml_text(text: str) -> Any:
    """Load YAML via PyYAML when available, otherwise via safe pure-Python fallback."""
    if _pyyaml is not None:
        return _pyyaml.safe_load(text)
    return _safe_load_yaml_fallback(text)


# ---------------------------------------------------------------------------
# Safe Xacro expression evaluation and lightweight expansion
# ---------------------------------------------------------------------------

def _safe_eval_expr(expr: str, env: dict[str, Any]) -> Any:
    """Evaluate a restricted Xacro expression without calling Python eval()."""
    text = expr.strip()
    if not text:
        return ""

    # Replace $(arg foo) inside expressions if present
    text = _XACRO_ARG_RE.sub(lambda m: str(env.get(f"arg:{m.group(1)}", "")), text)

    try:
        tree = ast.parse(text, mode="eval")
    except SyntaxError:
        return text

    def _eval(node: ast.AST) -> Any:
        if isinstance(node, ast.Expression):
            return _eval(node.body)
        if isinstance(node, ast.Constant):
            return node.value
        if isinstance(node, ast.Name):
            if node.id in env:
                return env[node.id]
            if node.id == "pi":
                return math.pi
            if node.id in ("true", "True"):
                return True
            if node.id in ("false", "False"):
                return False
            raise KeyError(node.id)
        if isinstance(node, ast.UnaryOp) and type(node.op) in _SAFE_UNARYOPS:
            return _SAFE_UNARYOPS[type(node.op)](_eval(node.operand))
        if isinstance(node, ast.BinOp) and type(node.op) in _SAFE_BINOPS:
            left = _eval(node.left)
            right = _eval(node.right)
            if isinstance(node.op, ast.Pow) and isinstance(right, (int, float)) and abs(right) > 10:
                raise ValueError("Exponent too large")
            return _SAFE_BINOPS[type(node.op)](left, right)
        if isinstance(node, ast.Compare) and len(node.ops) == 1 and len(node.comparators) == 1:
            left = _eval(node.left)
            right = _eval(node.comparators[0])
            op = node.ops[0]
            if isinstance(op, ast.Eq):
                return left == right
            if isinstance(op, ast.NotEq):
                return left != right
            if isinstance(op, ast.Lt):
                return left < right
            if isinstance(op, ast.LtE):
                return left <= right
            if isinstance(op, ast.Gt):
                return left > right
            if isinstance(op, ast.GtE):
                return left >= right
        if isinstance(node, ast.BoolOp):
            vals = [_eval(v) for v in node.values]
            if isinstance(node.op, ast.And):
                return all(vals)
            if isinstance(node.op, ast.Or):
                return any(vals)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            fn = _SAFE_FUNCS.get(node.func.id)
            if fn is not None:
                return fn(*[_eval(a) for a in node.args])
        raise ValueError(f"Unsupported expression node: {type(node).__name__}")

    try:
        return _eval(tree)
    except Exception:
        return text


def _substitute_xacro(value: str, env: dict[str, Any], args: dict[str, str]) -> str:
    """Substitute $(arg ...) and ${...} placeholders in a string."""
    if "$" not in value:
        return value

    def _replace_arg(match: re.Match[str]) -> str:
        return str(args.get(match.group(1), ""))

    out = _XACRO_ARG_RE.sub(_replace_arg, value)

    # Iterative substitution for nested/chained ${...}
    eval_env: dict[str, Any] = dict(env)
    for k, v in args.items():
        eval_env[f"arg:{k}"] = v

    for _ in range(4):
        if "${" not in out:
            break
        # Full single expression preserves numeric type formatting cleanly
        full = _XACRO_EXPR_RE.fullmatch(out.strip())
        if full:
            val = _safe_eval_expr(full.group(1), eval_env)
            if isinstance(val, bool):
                return "true" if val else "false"
            if isinstance(val, float):
                return f"{val:.12g}"
            new_out = str(val)
        else:
            def _replace_expr(match: re.Match[str]) -> str:
                val = _safe_eval_expr(match.group(1), eval_env)
                if isinstance(val, bool):
                    return "true" if val else "false"
                if isinstance(val, float):
                    return f"{val:.12g}"
                return str(val)

            new_out = _XACRO_EXPR_RE.sub(_replace_expr, out)
        if new_out == out:
            break
        out = new_out
    return out


def _coerce_env_value(raw: str) -> Any:
    num = _parse_float(raw)
    if num is not None:
        return num
    low = raw.strip().lower()
    if low == "true":
        return True
    if low == "false":
        return False
    return raw


def _parse_macro_params(spec: str) -> list[tuple[str, str]]:
    params: list[tuple[str, str]] = []
    for token in spec.split():
        if ":=" in token:
            name, default = token.split(":=", 1)
            default = default.strip()
            if len(default) >= 2 and default[0] == default[-1] and default[0] in ("'", '"'):
                default = default[1:-1]
            params.append((name.strip(), default))
        else:
            params.append((token.strip(), ""))
    return params


def _discover_ros_packages(workspace: Path) -> dict[str, Path]:
    pkgs: dict[str, Path] = {}
    for pkg_xml in workspace.rglob("package.xml"):
        if any(part in _EXCLUDED_DIRS for part in pkg_xml.parts):
            continue
        raw = _read_text(pkg_xml)
        if _XML_ENTITY_RE.search(raw):
            continue
        try:
            root = ET.fromstring(raw)
        except ET.ParseError:
            continue
        name_el = root.find("name")
        if name_el is not None and name_el.text:
            pkgs[name_el.text.strip()] = pkg_xml.parent.resolve()
        pkgs.setdefault(pkg_xml.parent.name, pkg_xml.parent.resolve())
    return pkgs


def _resolve_xacro_include(
    filename_raw: str, current_file: Path, packages: dict[str, Path]
) -> Path | None:
    def _sub_find(match: re.Match[str]) -> str:
        pkg = match.group(1)
        return str(packages.get(pkg, Path(pkg)))

    resolved_str = _XACRO_FIND_RE.sub(_sub_find, filename_raw)
    cand = Path(resolved_str)
    if cand.is_file():
        return cand.resolve()
    rel = current_file.parent / resolved_str
    if rel.is_file():
        return rel.resolve()
    return None


def _expand_xacro_element(
    elem: ET.Element,
    current_file: Path,
    packages: dict[str, Path],
    props: dict[str, Any],
    args: dict[str, str],
    macros: dict[str, ET.Element],
    included_files: set[Path],
    depth: int = 0,
) -> list[ET.Element]:
    if depth > 10:
        return []

    tag = elem.tag
    local = _strip_ns(tag)

    # Xacro declarations
    if _is_xacro_tag(tag, "arg"):
        name = elem.attrib.get("name", "").strip()
        default = elem.attrib.get("default", "")
        if name and name not in args:
            args[name] = _substitute_xacro(default, props, args)
        return []

    if _is_xacro_tag(tag, "property"):
        name = elem.attrib.get("name", "").strip()
        if name:
            if "value" in elem.attrib:
                val_str = _substitute_xacro(elem.attrib["value"], props, args)
                props[name] = _coerce_env_value(val_str)
            elif elem.text and elem.text.strip():
                props[name] = _coerce_env_value(_substitute_xacro(elem.text.strip(), props, args))
        return []

    if _is_xacro_tag(tag, "macro"):
        name = elem.attrib.get("name", "").strip()
        if name:
            macros[name] = elem
        return []

    if _is_xacro_tag(tag, "include"):
        raw_fn = _substitute_xacro(elem.attrib.get("filename", ""), props, args)
        inc_path = _resolve_xacro_include(raw_fn, current_file, packages)
        if inc_path is None:
            return []
        included_files.add(inc_path)
        raw_xml = _read_text(inc_path)
        if _XML_ENTITY_RE.search(raw_xml):
            return []
        try:
            inc_root = ET.fromstring(raw_xml)
        except ET.ParseError:
            return []
        out: list[ET.Element] = []
        for child in list(inc_root):
            out.extend(
                _expand_xacro_element(
                    child, inc_path, packages, props, args, macros, included_files, depth + 1
                )
            )
        return out

    if _is_xacro_tag(tag, "if") or _is_xacro_tag(tag, "unless"):
        raw_val = _substitute_xacro(elem.attrib.get("value", ""), props, args)
        eval_val = raw_val.strip().lower()
        cond = eval_val in ("1", "true", "yes")
        if _is_xacro_tag(tag, "unless"):
            cond = not cond
        if not cond:
            return []
        out = []
        for child in list(elem):
            out.extend(
                _expand_xacro_element(
                    child, current_file, packages, props, args, macros, included_files, depth + 1
                )
            )
        return out

    # Macro invocation: <xacro:my_macro .../>
    if tag.startswith(f"{{{_XACRO_NS}}}") or tag.startswith("xacro:"):
        macro_name = local
        macro_def = macros.get(macro_name)
        if macro_def is None:
            return []
        local_props = dict(props)
        param_spec = macro_def.attrib.get("params", "")
        for pname, pdefault in _parse_macro_params(param_spec):
            if pname in elem.attrib:
                pval = _substitute_xacro(elem.attrib[pname], props, args)
                local_props[pname] = _coerce_env_value(pval)
            else:
                pval = _substitute_xacro(pdefault, local_props, args)
                local_props[pname] = _coerce_env_value(pval)
        out = []
        for child in list(macro_def):
            out.extend(
                _expand_xacro_element(
                    child,
                    current_file,
                    packages,
                    local_props,
                    args,
                    macros,
                    included_files,
                    depth + 1,
                )
            )
        return out

    # Regular XML element — clone with substituted attributes and expanded children
    new_elem = ET.Element(local)
    for k, v in elem.attrib.items():
        new_elem.attrib[k] = _substitute_xacro(v, props, args)
    if elem.text:
        new_elem.text = _substitute_xacro(elem.text, props, args)
    for child in list(elem):
        expanded = _expand_xacro_element(
            child, current_file, packages, props, args, macros, included_files, depth + 1
        )
        for sub in expanded:
            new_elem.append(sub)
    if elem.tail:
        new_elem.tail = elem.tail
    return [new_elem]


def _expand_xacro_document(
    root: ET.Element,
    current_file: Path,
    packages: dict[str, Path],
    included_files: set[Path],
) -> tuple[ET.Element, dict[str, Any]]:
    props: dict[str, Any] = {"pi": math.pi}
    args: dict[str, str] = {}
    macros: dict[str, ET.Element] = {}
    out_root = ET.Element(_strip_ns(root.tag), dict(root.attrib))
    for child in list(root):
        expanded = _expand_xacro_element(
            child, current_file, packages, props, args, macros, included_files, 0
        )
        for sub in expanded:
            out_root.append(sub)
    return out_root, props


# ---------------------------------------------------------------------------
# TF Graph & URDF/Xacro Analyzer
# ---------------------------------------------------------------------------

def _detect_cycles(links: list[str], edges: list[TFEdge]) -> list[list[str]]:
    adj: dict[str, list[str]] = defaultdict(list)
    for edge in edges:
        if edge.parent and edge.child:
            adj[edge.parent].append(edge.child)

    state: dict[str, int] = {}  # 0=unvisited, 1=visiting, 2=done
    stack: list[str] = []
    cycles: list[list[str]] = []
    seen_sigs: set[tuple[str, ...]] = set()

    def dfs(node: str) -> None:
        state[node] = 1
        stack.append(node)
        for nxt in adj.get(node, ()):
            st = state.get(nxt, 0)
            if st == 1:
                idx = stack.index(nxt)
                cyc = stack[idx:] + [nxt]
                core = tuple(cyc[:-1])
                if core:
                    min_idx = min(range(len(core)), key=lambda i: core[i])
                    sig = core[min_idx:] + core[:min_idx]
                    if sig not in seen_sigs:
                        seen_sigs.add(sig)
                        cycles.append(cyc)
            elif st == 0:
                dfs(nxt)
        stack.pop()
        state[node] = 2

    all_nodes = list(dict.fromkeys(links + [e.parent for e in edges] + [e.child for e in edges]))
    for node in all_nodes:
        if state.get(node, 0) == 0:
            dfs(node)
    return cycles


def _find_orphans(
    links: list[str], edges: list[TFEdge], roots: list[str], cycles: list[list[str]]
) -> tuple[str | None, list[str]]:
    if not links:
        return None, []
    defined = set(links)
    undirected: dict[str, set[str]] = defaultdict(set)
    for edge in edges:
        if edge.parent in defined and edge.child in defined:
            undirected[edge.parent].add(edge.child)
            undirected[edge.child].add(edge.parent)

    visited: set[str] = set()
    components: list[list[str]] = []
    for link in links:
        if link in visited:
            continue
        comp: list[str] = []
        q: deque[str] = deque([link])
        visited.add(link)
        while q:
            cur = q.popleft()
            comp.append(cur)
            for nb in sorted(undirected.get(cur, ())):
                if nb not in visited:
                    visited.add(nb)
                    q.append(nb)
        components.append(comp)

    if len(components) <= 1:
        primary_root = roots[0] if roots else (links[0] if links else None)
        return primary_root, []

    # Primary component: largest component; break ties by preferring one containing a root link
    root_set = set(roots)
    components.sort(key=lambda c: (len(c), any(n in root_set for n in c)), reverse=True)
    primary_comp = set(components[0])
    primary_roots = [r for r in roots if r in primary_comp]
    primary_root = primary_roots[0] if primary_roots else components[0][0]

    cycle_nodes = {n for cyc in cycles for n in cyc}
    orphans: list[str] = []
    for comp in components[1:]:
        for link in comp:
            if link not in cycle_nodes or len(comp) == 1:
                orphans.append(link)
    return primary_root, orphans


def _analyze_robot_tree(
    robot_root: ET.Element,
    rel_file: str,
    raw_lines: list[str],
    props: dict[str, Any],
    findings: list[Finding],
    tf_graph: TFGraph,
    wheel_metrics: dict[str, list[dict[str, Any]]],
    gazebo_world_plugins: list[tuple[str, str, int]],
) -> None:
    # 1. Explicit xacro wheel_separation property
    if "wheel_separation" in props:
        ws = _parse_float(str(props["wheel_separation"]))
        if ws is not None and ws > 0:
            line = _find_regex_line(raw_lines, re.compile(r'name\s*=\s*["\']wheel_separation["\']'))
            wheel_metrics.setdefault("wheel_separation", []).append(
                {"source": "xacro:property", "value": round(ws, 6), "file": rel_file, "line": line}
            )
    if "wheel_radius" in props:
        wr = _parse_float(str(props["wheel_radius"]))
        if wr is not None and wr > 0:
            line = _find_regex_line(raw_lines, re.compile(r'name\s*=\s*["\']wheel_radius["\']'))
            wheel_metrics.setdefault("wheel_radius", []).append(
                {"source": "xacro:property", "value": round(wr, 6), "file": rel_file, "line": line}
            )

    # 2. Collect links
    link_elements: dict[str, ET.Element] = {}
    link_has_inertial: dict[str, bool] = {}
    link_has_geom: dict[str, bool] = {}
    link_order: list[str] = []

    for link_el in robot_root.findall("link"):
        name = link_el.attrib.get("name", "").strip()
        if not name:
            continue
        if name in link_elements:
            findings.append(
                Finding(
                    rule_id="URDF-DUP-LINK",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=_find_line(raw_lines, f'name="{name}"'),
                    message=f"存在重复定义的 link：{name}",
                    fix_hint="删除或重命名重复的 <link> 定义。",
                    bug_ref="Bug #2",
                )
            )
            tf_graph.error_links.add(name)
            continue
        link_elements[name] = link_el
        link_order.append(name)
        has_inertial = link_el.find("inertial") is not None
        has_geom = link_el.find("visual") is not None or link_el.find("collision") is not None
        link_has_inertial[name] = has_inertial
        link_has_geom[name] = has_geom

    # 3. Collect joints and check broken refs / self-loops / multi-parent
    edges: list[TFEdge] = []
    seen_joints: set[str] = set()
    parent_count: dict[str, list[str]] = defaultdict(list)
    child_count: dict[str, int] = defaultdict(int)
    wheel_y_left: list[tuple[float, str, int]] = []
    wheel_y_right: list[tuple[float, str, int]] = []

    for joint_el in robot_root.findall("joint"):
        jname = joint_el.attrib.get("name", "").strip() or "<unnamed_joint>"
        jtype = joint_el.attrib.get("type", "unknown").strip()
        jline = _find_regex_line(
            raw_lines, re.compile(rf'<joint[^>]*name\s*=\s*["\']{re.escape(jname)}["\']')
        )
        if jname in seen_joints:
            findings.append(
                Finding(
                    rule_id="URDF-DUP-JOINT",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=jline,
                    message=f"存在重复定义的 joint：{jname}",
                    fix_hint="确保每个 <joint name='...'> 名称全局唯一。",
                    bug_ref="Bug #2",
                )
            )
        seen_joints.add(jname)

        parent_el = joint_el.find("parent")
        child_el = joint_el.find("child")
        parent = parent_el.attrib.get("link", "").strip() if parent_el is not None else ""
        child = child_el.attrib.get("link", "").strip() if child_el is not None else ""

        origin_el = joint_el.find("origin")
        xyz = _parse_xyz(origin_el.attrib.get("xyz")) if origin_el is not None else None

        if not parent or parent not in link_elements:
            findings.append(
                Finding(
                    rule_id="URDF-JOINT-REF",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=jline,
                    message=f"Joint '{jname}' 引用了不存在的 parent link：'{parent}'",
                    fix_hint="检查拼写或补全对应的 <link name='...'/> 定义。",
                    bug_ref="Bug #2",
                )
            )
        if not child or child not in link_elements:
            findings.append(
                Finding(
                    rule_id="URDF-JOINT-REF",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=jline,
                    message=f"Joint '{jname}' 引用了不存在的 child link：'{child}'",
                    fix_hint="检查拼写或补全对应的 <link name='...'/> 定义。",
                    bug_ref="Bug #2",
                )
            )
        if parent and child and parent == child:
            findings.append(
                Finding(
                    rule_id="URDF-JOINT-REF",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=jline,
                    message=f"Joint '{jname}' 形成自环（parent == child == '{parent}'）",
                    fix_hint="将 child link 修改为不同的子坐标系名称。",
                    bug_ref="Bug #2",
                )
            )
            tf_graph.error_links.add(parent)

        edges.append(
            TFEdge(
                parent=parent,
                child=child,
                joint_name=jname,
                joint_type=jtype,
                xyz=xyz,
                file=rel_file,
                line=jline,
            )
        )
        if parent and child:
            parent_count[child].append(jname)
            child_count[parent] += 1

        # Track left/right wheel joint Y positions for geometric wheel_separation check
        jlower = jname.lower()
        if "wheel" in jlower and "caster" not in jlower and xyz is not None:
            if "left" in jlower or jlower.startswith("l_"):
                wheel_y_left.append((xyz[1], jname, jline))
            elif "right" in jlower or jlower.startswith("r_"):
                wheel_y_right.append((xyz[1], jname, jline))

    if wheel_y_left and wheel_y_right:
        sep = abs(wheel_y_left[0][0] - wheel_y_right[0][0])
        if sep > 0:
            wheel_metrics.setdefault("wheel_separation", []).append(
                {
                    "source": f"urdf_joints({wheel_y_left[0][1]},{wheel_y_right[0][1]})",
                    "value": round(sep, 6),
                    "file": rel_file,
                    "line": wheel_y_left[0][2] or wheel_y_right[0][2],
                }
            )

    for child_link, jnames in parent_count.items():
        if len(jnames) > 1:
            findings.append(
                Finding(
                    rule_id="URDF-JOINT-REF",
                    severity=SEVERITY_ERROR,
                    category="tf",
                    file=rel_file,
                    line=_find_line(raw_lines, f'name="{child_link}"'),
                    message=f"Link '{child_link}' 有多个父关节：{', '.join(jnames)}（违反 TF 树单父约束）",
                    fix_hint="TF2 要求每个 child frame 只能有一个 parent frame。",
                    bug_ref="Bug #2",
                )
            )
            tf_graph.error_links.add(child_link)

    # 4. Roots, cycles, orphans
    roots = [link for link in link_order if len(parent_count.get(link, ())) == 0]
    cycles = _detect_cycles(link_order, edges)
    primary_root, orphans = _find_orphans(link_order, edges, roots, cycles)

    for cyc in cycles:
        cyc_str = " -> ".join(cyc)
        findings.append(
            Finding(
                rule_id="TF-CYCLE",
                severity=SEVERITY_ERROR,
                category="tf",
                file=rel_file,
                line=_find_line(raw_lines, cyc[0]),
                message=f"检测到 TF 树环路：{cyc_str}",
                fix_hint="断开环路中的反向 joint，确保运动学结构为有向无环树 (DAG/Tree)。",
                bug_ref="Bug #2",
            )
        )
        tf_graph.error_links.update(cyc)

    if len(link_order) > 1:
        for orphan in orphans:
            findings.append(
                Finding(
                    rule_id="TF-ORPHAN",
                    severity=SEVERITY_ERROR,
                    category="tf",
                    file=rel_file,
                    line=_find_regex_line(
                        raw_lines,
                        re.compile(rf'<link[^>]*name\s*=\s*["\']{re.escape(orphan)}["\']'),
                    ),
                    message=f"检测到孤立/未接入主 TF 树的 link：'{orphan}'",
                    fix_hint=f"添加一个 <joint> 将 '{orphan}' 连接到主树（根节点：'{primary_root}'）。",
                    bug_ref="Bug #2",
                )
            )
            tf_graph.error_links.add(orphan)

    # 5. KDL root-link inertia trap & per-link inertial validation
    root_set = set(roots)
    for name in link_order:
        link_el = link_elements[name]
        lline = _find_regex_line(
            raw_lines, re.compile(rf'<link[^>]*name\s*=\s*["\']{re.escape(name)}["\']')
        )
        inertial_el = link_el.find("inertial")
        if name in root_set and inertial_el is not None:
            findings.append(
                Finding(
                    rule_id="URDF-KDL-ROOT-INERTIA",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=lline,
                    message=f"根连杆 '{name}' 包含 <inertial>（KDL 不支持带惯量的 root link）",
                    fix_hint="新增空 <link name='base_footprint'/> 作为根连杆，再用 fixed joint 连接至 base_link。",
                    bug_ref="Bug #2",
                )
            )
            tf_graph.error_links.add(name)

        if inertial_el is None:
            if name not in root_set and link_has_geom[name]:
                findings.append(
                    Finding(
                        rule_id="URDF-INERTIAL",
                        severity=SEVERITY_ERROR,
                        category="urdf",
                        file=rel_file,
                        line=lline,
                        message=f"Link '{name}' 包含 <visual>/<collision> 但缺少 <inertial>",
                        fix_hint="补全合理的 <inertial>（正质量 <mass> 与正对角惯量 <inertia>），否则 Gazebo/物理仿真异常。",
                        bug_ref="Bug #2",
                    )
                )
                tf_graph.error_links.add(name)
            continue

        mass_el = inertial_el.find("mass")
        mass_val = _parse_float(mass_el.attrib.get("value")) if mass_el is not None else None
        if mass_val is None or mass_val <= 0:
            findings.append(
                Finding(
                    rule_id="URDF-INERTIAL",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=lline,
                    message=f"Link '{name}' 的质量无效或非正数（mass={mass_el.attrib.get('value') if mass_el is not None else 'missing'}）",
                    fix_hint="将 <mass value='...'/> 设置为大于 0 的物理质量（kg）。",
                    bug_ref="Bug #2",
                )
            )
            tf_graph.error_links.add(name)

        inertia_el = inertial_el.find("inertia")
        if inertia_el is None:
            findings.append(
                Finding(
                    rule_id="URDF-INERTIAL",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=lline,
                    message=f"Link '{name}' 的 <inertial> 缺少 <inertia> 元素",
                    fix_hint="添加包含正值 ixx/iyy/izz 的 <inertia> 标签。",
                    bug_ref="Bug #2",
                )
            )
            tf_graph.error_links.add(name)
        else:
            diag: dict[str, float | None] = {
                k: _parse_float(inertia_el.attrib.get(k)) for k in ("ixx", "iyy", "izz")
            }
            bad_diag = [k for k, v in diag.items() if v is None or v <= 0]
            if bad_diag:
                raw_vals = ", ".join(
                    f"{k}={inertia_el.attrib.get(k, 'missing')}" for k in bad_diag
                )
                findings.append(
                    Finding(
                        rule_id="URDF-INERTIAL",
                        severity=SEVERITY_ERROR,
                        category="urdf",
                        file=rel_file,
                        line=lline,
                        message=f"Link '{name}' 存在非正惯量主对角项：{raw_vals}",
                        fix_hint="确保 ixx、iyy、izz 均为大于 0 的数值（可使用规则几何体惯量公式）。",
                        bug_ref="Bug #2",
                    )
                )
                tf_graph.error_links.add(name)
            else:
                ixx, iyy, izz = float(diag["ixx"]), float(diag["iyy"]), float(diag["izz"])  # type: ignore[arg-type]
                if ixx + iyy < izz * (1 - 1e-6) or ixx + izz < iyy * (1 - 1e-6) or iyy + izz < ixx * (1 - 1e-6):
                    findings.append(
                        Finding(
                            rule_id="URDF-INERTIAL-TRIANGLE",
                            severity=SEVERITY_WARN,
                            category="urdf",
                            file=rel_file,
                            line=lline,
                            message=f"Link '{name}' 的惯量张量不满足三角不等式（ixx={ixx:g}, iyy={iyy:g}, izz={izz:g}）",
                            fix_hint="核对惯量公式或 CAD 导出单位（kg·m²），防止物理引擎发散。",
                            bug_ref="Bug #2",
                        )
                    )

    # 6. Extract Gazebo plugin parameters inside URDF/Xacro
    for plugin in robot_root.iter("plugin"):
        pname = plugin.attrib.get("name", "").strip()
        if pname in _WORLD_LEVEL_GZ_PLUGINS:
            gazebo_world_plugins.append((pname, rel_file, _find_line(raw_lines, pname)))
        if "diff-drive" in plugin.attrib.get("filename", "").lower() or "diffdrive" in pname.lower():
            ws_el = plugin.find("wheel_separation")
            if ws_el is not None and ws_el.text:
                ws = _parse_float(ws_el.text)
                if ws is not None and ws > 0:
                    wheel_metrics.setdefault("wheel_separation", []).append(
                        {
                            "source": "gazebo_diff_drive",
                            "value": round(ws, 6),
                            "file": rel_file,
                            "line": _find_line(raw_lines, "wheel_separation"),
                        }
                    )
            wr_el = plugin.find("wheel_radius")
            if wr_el is not None and wr_el.text:
                wr = _parse_float(wr_el.text)
                if wr is not None and wr > 0:
                    wheel_metrics.setdefault("wheel_radius", []).append(
                        {
                            "source": "gazebo_diff_drive",
                            "value": round(wr, 6),
                            "file": rel_file,
                            "line": _find_line(raw_lines, "wheel_radius"),
                        }
                    )

    # Merge into aggregated TFGraph (keep the largest robot tree as primary visualization)
    if len(link_order) >= len(tf_graph.links):
        tf_graph.links = link_order
        tf_graph.edges = edges
        tf_graph.roots = roots
        tf_graph.cycles = cycles
        tf_graph.orphans = orphans
        tf_graph.primary_root = primary_root
        tf_graph.link_has_inertial = link_has_inertial


def _scan_urdf_xacro_files(
    files: list[Path],
    workspace: Path,
    findings: list[Finding],
    tf_graph: TFGraph,
    wheel_metrics: dict[str, list[dict[str, Any]]],
    gazebo_world_plugins: list[tuple[str, str, int]],
) -> None:
    packages = _discover_ros_packages(workspace)
    parsed_docs: list[tuple[Path, str, list[str], ET.Element, ET.Element, dict[str, Any]]] = []
    included_files: set[Path] = set()

    for path in files:
        rel_file = _rel_path(workspace, path)
        raw = _read_text(path)
        raw_lines = raw.splitlines()
        if _XML_ENTITY_RE.search(raw):
            findings.append(
                Finding(
                    rule_id="URDF-XML-ERROR",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=_find_regex_line(raw_lines, _XML_ENTITY_RE),
                    message="检测到禁用 XML <!ENTITY> 声明（安全防护）",
                    fix_hint="移除外部/自定义 DTD ENTITY 声明。",
                )
            )
            continue
        try:
            root = ET.fromstring(raw)
        except ET.ParseError as exc:
            line = exc.position[0] if hasattr(exc, "position") and exc.position else 0
            findings.append(
                Finding(
                    rule_id="URDF-XML-ERROR",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=rel_file,
                    line=line,
                    message=f"XML 解析失败：{exc}",
                    fix_hint="修复标签闭合、属性引号或非法字符。",
                    bug_ref="Bug #2",
                )
            )
            continue
        if _strip_ns(root.tag) != "robot":
            continue
        expanded, props = _expand_xacro_document(root, path.resolve(), packages, included_files)
        parsed_docs.append((path.resolve(), rel_file, raw_lines, root, expanded, props))

    # Analyze top-level robot documents (skip pure macro libraries included by another root file)
    for resolved_path, rel_file, raw_lines, _orig_root, expanded, props in parsed_docs:
        has_links_or_joints = expanded.find("link") is not None or expanded.find("joint") is not None
        if resolved_path in included_files and not has_links_or_joints:
            continue
        if resolved_path in included_files:
            # Included file that also contains raw links: skip to avoid duplicate reporting
            continue
        if not has_links_or_joints:
            continue
        _analyze_robot_tree(
            expanded,
            rel_file,
            raw_lines,
            props,
            findings,
            tf_graph,
            wheel_metrics,
            gazebo_world_plugins,
        )


def _scan_sdf_files(
    files: list[Path],
    workspace: Path,
    findings: list[Finding],
    sdf_worlds: list[str],
    gazebo_world_plugins: list[tuple[str, str, int]],
) -> None:
    for path in files:
        rel_file = _rel_path(workspace, path)
        raw = _read_text(path)
        raw_lines = raw.splitlines()
        if _XML_ENTITY_RE.search(raw):
            findings.append(
                Finding(
                    rule_id="SDF-XML-ERROR",
                    severity=SEVERITY_ERROR,
                    category="bridge",
                    file=rel_file,
                    line=_find_regex_line(raw_lines, _XML_ENTITY_RE),
                    message="检测到禁用 XML <!ENTITY> 声明（安全防护）",
                    fix_hint="移除自定义 DTD ENTITY 声明。",
                )
            )
            continue
        try:
            root = ET.fromstring(raw)
        except ET.ParseError as exc:
            line = exc.position[0] if hasattr(exc, "position") and exc.position else 0
            findings.append(
                Finding(
                    rule_id="SDF-XML-ERROR",
                    severity=SEVERITY_ERROR,
                    category="bridge",
                    file=rel_file,
                    line=line,
                    message=f"SDF XML 解析失败：{exc}",
                    fix_hint="修复 SDF 标签闭合或语法错误。",
                )
            )
            continue
        for world_el in root.findall("world"):
            wname = world_el.attrib.get("name", "").strip()
            if wname:
                sdf_worlds.append(wname)
            seen_world_plugins: set[str] = set()
            for plugin in world_el.findall("plugin"):
                pname = plugin.attrib.get("name", "").strip()
                if not pname:
                    continue
                if pname in seen_world_plugins:
                    findings.append(
                        Finding(
                            rule_id="SDF-DUP-PLUGIN",
                            severity=SEVERITY_ERROR,
                            category="bridge",
                            file=rel_file,
                            line=_find_line(raw_lines, pname),
                            message=f"SDF world '{wname}' 中重复声明了系统插件：{pname}",
                            fix_hint="删除重复的 <plugin> 声明，每类世界级系统插件仅保留一次。",
                        )
                    )
                seen_world_plugins.add(pname)
                if pname in _WORLD_LEVEL_GZ_PLUGINS:
                    gazebo_world_plugins.append((pname, rel_file, _find_line(raw_lines, pname)))

    # Cross-check duplicate world-level plugin between SDF and URDF <gazebo>
    by_plugin: dict[str, list[tuple[str, int]]] = defaultdict(list)
    for pname, rel_file, line in gazebo_world_plugins:
        by_plugin[pname].append((rel_file, line))
    for pname, locations in by_plugin.items():
        unique_files = sorted({loc[0] for loc in locations})
        if len(unique_files) > 1:
            findings.append(
                Finding(
                    rule_id="SDF-DUP-PLUGIN",
                    severity=SEVERITY_ERROR,
                    category="bridge",
                    file=unique_files[0],
                    line=locations[0][1],
                    message=f"世界级 Gazebo 插件 '{pname}' 在多个文件中重复声明：{', '.join(unique_files)}",
                    fix_hint="将世界级系统插件（Physics/Sensors/Imu 等）仅保留在世界 .sdf 中。",
                )
            )


# ---------------------------------------------------------------------------
# ros_gz_bridge YAML Analyzer
# ---------------------------------------------------------------------------

def _is_bridge_yaml(data: Any, path: Path) -> bool:
    if isinstance(data, list) and data:
        if all(isinstance(item, dict) for item in data):
            bridge_keys = {"ros_topic_name", "gz_topic_name", "ros_type_name", "gz_type_name"}
            if any(bridge_keys.intersection(item.keys()) for item in data):
                return True
    return "gz_bridge" in path.name.lower() and isinstance(data, list)


def _scan_bridge_yaml(
    data: list[Any],
    rel_file: str,
    raw_lines: list[str],
    sdf_worlds: list[str],
    findings: list[Finding],
) -> None:
    seen_ros_topics: dict[str, int] = {}
    code_lines = [_strip_yaml_comment(ln) for ln in raw_lines]
    has_imu = False
    has_clock = False
    world_hint = (
        f"检测到世界名 '{sdf_worlds[0]}'，建议改为 /model/${{ROBOT_NAME}}/... 模板。"
        if sdf_worlds
        else "建议使用相对话题或 /model/${ROBOT_NAME}/... 模板。"
    )

    for item in data:
        if not isinstance(item, dict):
            continue
        ros_topic = str(item.get("ros_topic_name", "") or "").strip()
        gz_topic = str(item.get("gz_topic_name", "") or "").strip()
        ros_type = str(item.get("ros_type_name", "") or "").strip()
        gz_type = str(item.get("gz_type_name", "") or "").strip()
        direction = str(item.get("direction", "") or "").strip()

        ros_line_re = (
            re.compile(rf"ros_topic_name\s*:\s*[\"']?{re.escape(ros_topic)}[\"']?\s*$")
            if ros_topic
            else None
        )
        line = (
            _find_regex_line(code_lines, ros_line_re)
            if ros_line_re is not None
            else _find_line(code_lines, gz_topic)
        )

        if ros_topic:
            if ros_topic in seen_ros_topics:
                dup_line = (
                    _find_regex_line(code_lines, ros_line_re, start=seen_ros_topics[ros_topic] + 1)
                    if ros_line_re is not None
                    else line
                ) or line
                findings.append(
                    Finding(
                        rule_id="GZ-DUP-TOPIC",
                        severity=SEVERITY_ERROR,
                        category="bridge",
                        file=rel_file,
                        line=dup_line,
                        message=f"ros_gz_bridge 存在重复的 ros_topic_name：'{ros_topic}'（首次出现在第 {seen_ros_topics[ros_topic]} 行）",
                        fix_hint=f"删除重复的 '{ros_topic}' 桥接条目，避免双发布者时钟/数据冲突。",
                        bug_ref="Bug #4",
                    )
                )
            else:
                seen_ros_topics[ros_topic] = line or 1

        if ros_topic.rstrip("/") == "/clock" or gz_topic.rstrip("/") == "/clock":
            has_clock = True
        if "imu" in ros_topic.lower() or ros_type.lower() == "sensor_msgs/msg/imu" or gz_type.lower() == "gz.msgs.imu":
            has_imu = True

        # Message type casing errors
        if ros_type:
            canon_ros = _CANONICAL_ROS_TYPES.get(ros_type.lower())
            if canon_ros and ros_type != canon_ros:
                findings.append(
                    Finding(
                        rule_id="GZ-TYPE-CASE",
                        severity=SEVERITY_ERROR,
                        category="bridge",
                        file=rel_file,
                        line=_find_line(code_lines, ros_type) or line,
                        message=f"ROS 消息类型大小写错误：'{ros_type}'（应为 '{canon_ros}'）",
                        fix_hint=f"将 ros_type_name 修改为严格大小写匹配：'{canon_ros}'。",
                        bug_ref="Bug #4",
                    )
                )
        if gz_type:
            canon_gz = _CANONICAL_GZ_TYPES.get(gz_type.lower())
            if canon_gz and gz_type != canon_gz:
                findings.append(
                    Finding(
                        rule_id="GZ-TYPE-CASE",
                        severity=SEVERITY_ERROR,
                        category="bridge",
                        file=rel_file,
                        line=_find_line(code_lines, gz_type) or line,
                        message=f"Gazebo 消息类型大小写错误：'{gz_type}'（应为 '{canon_gz}'）",
                        fix_hint=f"将 gz_type_name 修改为严格大小写匹配：'{canon_gz}'。",
                        bug_ref="Bug #4",
                    )
                )
        if direction and direction not in _VALID_DIRECTIONS:
            findings.append(
                Finding(
                    rule_id="GZ-TYPE-CASE",
                    severity=SEVERITY_ERROR,
                    category="bridge",
                    file=rel_file,
                    line=_find_line(code_lines, direction) or line,
                    message=f"ros_gz_bridge direction 值无效或大小写错误：'{direction}'",
                    fix_hint="direction 必须为 GZ_TO_ROS、ROS_TO_GZ 或 BIDIRECTIONAL。",
                    bug_ref="Bug #4",
                )
            )

        # Hardcoded /world/empty/ prefix
        for field_name, topic_val in (("gz_topic_name", gz_topic), ("ros_topic_name", ros_topic)):
            if re.search(r"/world/empty(?:/|$)", topic_val):
                findings.append(
                    Finding(
                        rule_id="GZ-WORLD-EMPTY",
                        severity=SEVERITY_ERROR,
                        category="bridge",
                        file=rel_file,
                        line=_find_line(code_lines, topic_val) or line,
                        message=f"{field_name} 硬编码了 '/world/empty/' 前缀：'{topic_val}'",
                        fix_hint=f"移除硬编码 '/world/empty/'。{world_hint}",
                        bug_ref="Bug #4",
                    )
                )

    if not has_imu:
        findings.append(
            Finding(
                rule_id="GZ-MISSING-IMU",
                severity=SEVERITY_WARN,
                category="bridge",
                file=rel_file,
                line=1,
                message="ros_gz_bridge 缺少 /imu 话题桥接（可能导致 SLAM/EKF 无法融合陀螺仪）",
                fix_hint="添加 /imu <-> gz.msgs.IMU / sensor_msgs/msg/Imu (GZ_TO_ROS) 桥接条目。",
                bug_ref="Bug #4",
            )
        )
    if not has_clock and data:
        findings.append(
            Finding(
                rule_id="GZ-MISSING-CLOCK",
                severity=SEVERITY_WARN,
                category="bridge",
                file=rel_file,
                line=1,
                message="ros_gz_bridge 缺少 /clock 桥接（use_sim_time=true 时仿真节点会挂起）",
                fix_hint="添加 /clock <-> gz.msgs.Clock / rosgraph_msgs/msg/Clock (GZ_TO_ROS) 桥接条目。",
                bug_ref="Bug #4",
            )
        )


# ---------------------------------------------------------------------------
# Nav2 YAML & Hardware Profile Analyzer
# ---------------------------------------------------------------------------

def _is_nav2_yaml(data: Any, path: Path) -> bool:
    if not isinstance(data, dict):
        return False
    hits = _NAV2_NODE_KEYS.intersection(data.keys())
    return len(hits) >= 2 or ("nav2" in path.name.lower() and len(hits) >= 1)


def _extract_ros_params(node_block: Any) -> dict[str, Any] | None:
    if not isinstance(node_block, dict):
        return None
    if "ros__parameters" in node_block and isinstance(node_block["ros__parameters"], dict):
        return node_block["ros__parameters"]
    # Handle double-nested Nav2 costmaps: local_costmap.local_costmap.ros__parameters
    for val in node_block.values():
        if isinstance(val, dict) and "ros__parameters" in val and isinstance(val["ros__parameters"], dict):
            return val["ros__parameters"]
    return None


def _resolve_nav2_distro(path: Path, default_distro: str) -> str:
    low = path.name.lower()
    if "humble" in low:
        return "humble"
    if "jazzy" in low:
        return "jazzy"
    return default_distro.lower()


def _scan_nav2_yaml(
    data: dict[str, Any],
    path: Path,
    rel_file: str,
    raw_lines: list[str],
    default_distro: str,
    findings: list[Finding],
) -> None:
    distro = _resolve_nav2_distro(path, default_distro)
    base_frames: list[tuple[str, str, int]] = []
    stamped_values: list[tuple[str, bool, int]] = []
    radii: list[tuple[str, float, int]] = []

    for node_name, node_block in data.items():
        params = _extract_ros_params(node_block)
        if params is None:
            continue
        node_line = _find_regex_line(raw_lines, re.compile(rf"^{re.escape(str(node_name))}\s*:"))

        # Check enable_stamped_cmd_vel (Humble vs Jazzy)
        if node_name in _NAV2_STAMPED_NODES:
            if "enable_stamped_cmd_vel" not in params:
                if distro == "jazzy":
                    findings.append(
                        Finding(
                            rule_id="NAV2-STAMPED-CMD-VEL",
                            severity=SEVERITY_ERROR,
                            category="nav2",
                            file=rel_file,
                            line=node_line or 1,
                            message=f"Jazzy Nav2 节点 '{node_name}' 未显式配置 enable_stamped_cmd_vel（Jazzy 默认 true，易与 unstamped Twist 冲突）",
                            fix_hint="在 ros__parameters 中显式设置 enable_stamped_cmd_vel: false（或全栈统一为 true 并改用 TwistStamped）。",
                            bug_ref="Bug #6",
                        )
                    )
            else:
                val = bool(params["enable_stamped_cmd_vel"])
                sline = _find_line(raw_lines, "enable_stamped_cmd_vel", start=max(1, node_line))
                stamped_values.append((node_name, val, sline or node_line))
                if distro == "humble":
                    findings.append(
                        Finding(
                            rule_id="NAV2-HUMBLE-STAMPED-PARAM",
                            severity=SEVERITY_INFO,
                            category="nav2",
                            file=rel_file,
                            line=sline or node_line,
                            message=f"Humble Nav2 节点 '{node_name}' 包含 Jazzy 参数 enable_stamped_cmd_vel",
                            fix_hint="ROS 2 Humble 原生使用 unstamped Twist，通常无需设置此参数。",
                            bug_ref="Bug #6",
                        )
                    )

        # Collect base frames across sections
        for frame_key in ("robot_base_frame", "base_frame_id"):
            if frame_key in params and isinstance(params[frame_key], str):
                fval = params[frame_key].strip().lstrip("/")
                if fval:
                    fline = _find_regex_line(
                        raw_lines,
                        re.compile(rf"{frame_key}\s*:.*{re.escape(fval)}"),
                        start=max(1, node_line),
                    )
                    base_frames.append((f"{node_name}.{frame_key}", fval, fline or node_line))

        # Check robot_radius & inflation_radius
        if "robot_radius" in params:
            rval = _parse_float(str(params["robot_radius"]))
            rline = _find_regex_line(
                raw_lines, re.compile(r"robot_radius\s*:"), start=max(1, node_line)
            )
            if rval is None or rval <= 0:
                findings.append(
                    Finding(
                        rule_id="NAV2-ROBOT-RADIUS",
                        severity=SEVERITY_ERROR,
                        category="nav2",
                        file=rel_file,
                        line=rline or node_line,
                        message=f"Nav2 '{node_name}' 的 robot_radius 无效（{params['robot_radius']}）",
                        fix_hint="将 robot_radius 设置为实际机器人外接圆半径（米），如 OriginBot 为 0.14。",
                        bug_ref="Bug #6",
                    )
                )
            else:
                radii.append((node_name, rval, rline or node_line))
                if rval < 0.04:
                    findings.append(
                        Finding(
                            rule_id="NAV2-ROBOT-RADIUS",
                            severity=SEVERITY_ERROR,
                            category="nav2",
                            file=rel_file,
                            line=rline or node_line,
                            message=f"Nav2 '{node_name}' 的 robot_radius={rval:g} m 过小（疑似单位 cm/m 写错）",
                            fix_hint="确认单位为米 (m)，常见室内小车半径在 0.10–0.40 m 之间。",
                            bug_ref="Bug #6",
                        )
                    )
                elif rval > 1.0:
                    findings.append(
                        Finding(
                            rule_id="NAV2-ROBOT-RADIUS",
                            severity=SEVERITY_ERROR,
                            category="nav2",
                            file=rel_file,
                            line=rline or node_line,
                            message=f"Nav2 '{node_name}' 的 robot_radius={rval:g} m 异常过大（将导致走廊/门口无解）",
                            fix_hint="核对机器人实际尺寸，小型移动机器人应为 ~0.12–0.35 m。",
                            bug_ref="Bug #6",
                        )
                    )
                elif rval < 0.06 or rval > 0.6:
                    findings.append(
                        Finding(
                            rule_id="NAV2-ROBOT-RADIUS",
                            severity=SEVERITY_WARN,
                            category="nav2",
                            file=rel_file,
                            line=rline or node_line,
                            message=f"Nav2 '{node_name}' 的 robot_radius={rval:g} m 超出常规范围 [0.06, 0.60] m",
                            fix_hint="请人工复核是否与实车底盘外包络一致。",
                            bug_ref="Bug #6",
                        )
                    )

                # Check inflation_radius <= robot_radius
                inf_layer = params.get("inflation_layer")
                if isinstance(inf_layer, dict) and "inflation_radius" in inf_layer:
                    inf_val = _parse_float(str(inf_layer["inflation_radius"]))
                    if inf_val is not None and inf_val <= rval:
                        iline = _find_regex_line(
                            raw_lines, re.compile(r"inflation_radius\s*:"), start=max(1, node_line)
                        )
                        findings.append(
                            Finding(
                                rule_id="NAV2-INFLATION-VS-RADIUS",
                                severity=SEVERITY_WARN,
                                category="nav2",
                                file=rel_file,
                                line=iline or rline or node_line,
                                message=f"Nav2 '{node_name}' 的 inflation_radius={inf_val:g} m <= robot_radius={rval:g} m",
                                fix_hint="将 inflation_radius 设为大于 robot_radius（推荐约 2x 半径）。",
                                bug_ref="Bug #6",
                            )
                        )

    # Cross-section stamped consistency
    if len({v for _, v, _ in stamped_values}) > 1:
        detail = ", ".join(f"{n}={str(v).lower()}" for n, v, _ in stamped_values)
        findings.append(
            Finding(
                rule_id="NAV2-STAMPED-CMD-VEL",
                severity=SEVERITY_ERROR,
                category="nav2",
                file=rel_file,
                line=stamped_values[0][2],
                message=f"Nav2 各节点 enable_stamped_cmd_vel 配置不一致：{detail}",
                fix_hint="将 controller_server / behavior_server / velocity_smoother / collision_monitor 全部统一为同一布尔值。",
                bug_ref="Bug #6",
            )
        )

    # Mixed base_footprint vs base_link
    distinct_frames = sorted({f for _, f, _ in base_frames})
    if len(distinct_frames) > 1:
        detail = ", ".join(f"{src}={f}" for src, f, _ in base_frames)
        findings.append(
            Finding(
                rule_id="NAV2-MIXED-FRAME",
                severity=SEVERITY_ERROR,
                category="nav2",
                file=rel_file,
                line=base_frames[0][2],
                message=f"Nav2 混用了多个 base frame（{', '.join(distinct_frames)}）：{detail}",
                fix_hint="全文件统一使用 base_footprint（或统一 base_link），与 URDF 根连杆及 SLAM 保持一致。",
                bug_ref="Bug #6",
            )
        )

    # Costmap robot_radius mismatch
    if len(radii) >= 2 and (max(r for _, r, _ in radii) - min(r for _, r, _ in radii)) > 0.005:
        detail = ", ".join(f"{n}={r:g}m" for n, r, _ in radii)
        findings.append(
            Finding(
                rule_id="NAV2-ROBOT-RADIUS",
                severity=SEVERITY_ERROR,
                category="nav2",
                file=rel_file,
                line=radii[0][2],
                message=f"local_costmap 与 global_costmap 的 robot_radius 不一致：{detail}",
                fix_hint="统一局部与全局代价地图的 robot_radius 数值。",
                bug_ref="Bug #6",
            )
        )


def _collect_yaml_wheel_metrics(
    data: Any,
    rel_file: str,
    raw_lines: list[str],
    wheel_metrics: dict[str, list[dict[str, Any]]],
    prefix: str = "",
) -> None:
    if isinstance(data, dict):
        for k, v in data.items():
            key_str = str(k)
            cur = f"{prefix}.{key_str}" if prefix else key_str
            if key_str in ("wheel_separation", "wheel_radius"):
                num = _parse_float(str(v))
                if num is not None and num > 0:
                    line = _find_regex_line(
                        raw_lines, re.compile(rf"\b{re.escape(key_str)}\s*:")
                    )
                    wheel_metrics.setdefault(key_str, []).append(
                        {"source": f"yaml:{cur}", "value": round(num, 6), "file": rel_file, "line": line}
                    )
            else:
                _collect_yaml_wheel_metrics(v, rel_file, raw_lines, wheel_metrics, cur)
    elif isinstance(data, list):
        for idx, item in enumerate(data):
            _collect_yaml_wheel_metrics(item, rel_file, raw_lines, wheel_metrics, f"{prefix}[{idx}]")


def _check_wheel_metrics(
    wheel_metrics: dict[str, list[dict[str, Any]]],
    findings: list[Finding],
    wheel_tol: float,
) -> None:
    sep_entries = wheel_metrics.get("wheel_separation", [])
    if len(sep_entries) >= 2:
        vals = [e["value"] for e in sep_entries]
        if max(vals) - min(vals) > wheel_tol:
            detail = "；".join(f"{e['source']}={e['value']:g}m ({e['file']})" for e in sep_entries)
            findings.append(
                Finding(
                    rule_id="WHEEL-SEP-MISMATCH",
                    severity=SEVERITY_ERROR,
                    category="urdf",
                    file=sep_entries[0]["file"],
                    line=sep_entries[0]["line"],
                    message=f"跨文件 wheel_separation 不一致（差值 {max(vals) - min(vals):.4f} m > 容差 {wheel_tol:g} m）：{detail}",
                    fix_hint="以 URDF 左右轮 joint Y 间距 |y_left - y_right| 为单一事实源，同步 Gazebo DiffDrive 与 YAML 配置。",
                    bug_ref="Bug #5",
                )
            )

    rad_entries = wheel_metrics.get("wheel_radius", [])
    if len(rad_entries) >= 2:
        vals = [e["value"] for e in rad_entries]
        if max(vals) - min(vals) > wheel_tol:
            detail = "；".join(f"{e['source']}={e['value']:g}m ({e['file']})" for e in rad_entries)
            findings.append(
                Finding(
                    rule_id="WHEEL-RADIUS-MISMATCH",
                    severity=SEVERITY_WARN,
                    category="urdf",
                    file=rad_entries[0]["file"],
                    line=rad_entries[0]["line"],
                    message=f"跨文件 wheel_radius 不一致（差值 {max(vals) - min(vals):.4f} m > 容差 {wheel_tol:g} m）：{detail}",
                    fix_hint="保持 URDF 轮子圆柱半径、Gazebo DiffDrive 与里程计/控制配置一致。",
                    bug_ref="Bug #5",
                )
            )


# ---------------------------------------------------------------------------
# Cartographer Lua Analyzer
# ---------------------------------------------------------------------------

def _strip_lua_comments_and_strings(text: str) -> tuple[str, str]:
    """Return (code_without_comments_and_strings, code_without_comments).

    Preserves newlines so line numbers stay accurate.
    """
    no_comments_and_str: list[str] = []
    no_comments: list[str] = []
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        # Long bracket comment --[[ ... ]]
        if text.startswith("--[[", i):
            end = text.find("]]", i + 4)
            chunk = text[i:] if end == -1 else text[i : end + 2]
            newlines = "\n" * chunk.count("\n")
            no_comments_and_str.append(newlines)
            no_comments.append(newlines)
            i = n if end == -1 else end + 2
            continue
        # Line comment -- ...
        if text.startswith("--", i):
            end = text.find("\n", i + 2)
            i = n if end == -1 else end
            continue
        # Long bracket string [[ ... ]]
        if text.startswith("[[", i):
            end = text.find("]]", i + 2)
            chunk = text[i:] if end == -1 else text[i : end + 2]
            no_comments.append(chunk)
            no_comments_and_str.append('""' + ("\n" * chunk.count("\n")))
            i = n if end == -1 else end + 2
            continue
        # Quoted string
        if ch in ("'", '"'):
            quote = ch
            j = i + 1
            while j < n:
                if text[j] == "\\":
                    j += 2
                    continue
                if text[j] == quote:
                    j += 1
                    break
                j += 1
            chunk = text[i:j]
            no_comments.append(chunk)
            no_comments_and_str.append(quote + quote + ("\n" * chunk.count("\n")))
            i = j
            continue
        no_comments_and_str.append(ch)
        no_comments.append(ch)
        i += 1
    return "".join(no_comments_and_str), "".join(no_comments)


def _scan_cartographer_lua(path: Path, rel_file: str, findings: list[Finding]) -> None:
    raw = _read_text(path)
    stripped, no_comments = _strip_lua_comments_and_strings(raw)

    # 1. Bracket/brace/paren balance
    pairs = {"{": "}", "(": ")", "[": "]"}
    closing = {v: k for k, v in pairs.items()}
    stack: list[tuple[str, int]] = []
    line_no = 1
    for ch in stripped:
        if ch == "\n":
            line_no += 1
        elif ch in pairs:
            stack.append((ch, line_no))
        elif ch in closing:
            if not stack or stack[-1][0] != closing[ch]:
                findings.append(
                    Finding(
                        rule_id="CARTO-LUA-SYNTAX",
                        severity=SEVERITY_ERROR,
                        category="cartographer",
                        file=rel_file,
                        line=line_no,
                        message=f"Lua 括号/花括号不匹配：多余或错位的 '{ch}'",
                        fix_hint="检查 options = { ... } 及函数调用的配对符号。",
                        bug_ref="Bug #3",
                    )
                )
                break
            stack.pop()
    else:
        if stack:
            opener, open_line = stack[-1]
            findings.append(
                Finding(
                    rule_id="CARTO-LUA-SYNTAX",
                    severity=SEVERITY_ERROR,
                    category="cartographer",
                    file=rel_file,
                    line=open_line,
                    message=f"Lua 括号/花括号未闭合：缺少与 '{opener}'（第 {open_line} 行）配对的 '{pairs[opener]}'",
                    fix_hint="补齐缺失的闭合符号。",
                    bug_ref="Bug #3",
                )
            )

    # 2. Check missing return options
    defines_options = bool(re.search(r"\boptions\s*=\s*\{", stripped))
    has_return_options = bool(re.search(r"\breturn\s+options\b", stripped))
    if defines_options and not has_return_options:
        findings.append(
            Finding(
                rule_id="CARTO-LUA-SYNTAX",
                severity=SEVERITY_ERROR,
                category="cartographer",
                file=rel_file,
                line=len(raw.splitlines()) or 1,
                message="Cartographer 配置定义了 options 表但缺少 `return options`",
                fix_hint="在 .lua 文件末尾添加 `return options`。",
                bug_ref="Bug #3",
            )
        )

    # 3. use_odometry = false when odom_frame is configured (or filename implies odom)
    odom_frame_m = re.search(r'\bodom_frame\s*=\s*["\']([^"\']+)["\']', no_comments)
    use_odom_m = re.search(r"\buse_odometry\s*=\s*(true|false)\b", no_comments)
    code_lines = no_comments.splitlines()
    if use_odom_m and use_odom_m.group(1) == "false":
        odom_frame = odom_frame_m.group(1).strip() if odom_frame_m else ""
        filename_implies_odom = "odom" in path.name.lower()
        if odom_frame or filename_implies_odom:
            oline = _find_regex_line(code_lines, re.compile(r"\buse_odometry\s*=\s*false\b"))
            reason = f"odom_frame = '{odom_frame}'" if odom_frame else f"文件名 '{path.name}' 暗示启用里程计"
            findings.append(
                Finding(
                    rule_id="CARTO-ODOM-FALSE",
                    severity=SEVERITY_ERROR,
                    category="cartographer",
                    file=rel_file,
                    line=oline,
                    message=f"Cartographer 配置了 {reason}，却设置了 use_odometry = false",
                    fix_hint="将 use_odometry 改为 true（或若确实纯雷达建图，应重命名文件并确认 TF 策略）。",
                    bug_ref="Bug #3",
                )
            )

    # 4. use_imu_data = false when tracking_frame uses imu
    use_imu_m = re.search(r"\buse_imu_data\s*=\s*(true|false)\b", no_comments)
    track_m = re.search(r'\btracking_frame\s*=\s*["\']([^"\']+)["\']', no_comments)
    if use_imu_m and use_imu_m.group(1) == "false":
        track_frame = track_m.group(1) if track_m else ""
        if "imu" in track_frame.lower() or "odom" in path.name.lower():
            iline = _find_regex_line(code_lines, re.compile(r"\buse_imu_data\s*=\s*false\b"))
            findings.append(
                Finding(
                    rule_id="CARTO-IMU-FALSE",
                    severity=SEVERITY_WARN,
                    category="cartographer",
                    file=rel_file,
                    line=iline,
                    message="TRAJECTORY_BUILDER_2D.use_imu_data = false（易导致旋转建图重影/漂移）",
                    fix_hint="如机器人/仿真发布 /imu，请设置 use_imu_data = true 并检查 tracking_frame。",
                    bug_ref="Bug #3",
                )
            )


# ---------------------------------------------------------------------------
# ROS 2 Python Launch AST Analyzer
# ---------------------------------------------------------------------------

def _call_name(node: ast.Call) -> str:
    if isinstance(node.func, ast.Name):
        return node.func.id
    if isinstance(node.func, ast.Attribute):
        return node.func.attr
    return ""


def _const_str(node: ast.AST | None) -> str | None:
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    return None


def _kwarg(call: ast.Call, name: str) -> ast.AST | None:
    for kw in call.keywords:
        if kw.arg == name:
            return kw.value
    return None


def _node_references_use_sim_time(expr: ast.AST | None) -> bool:
    if expr is None:
        return False
    for sub in ast.walk(expr):
        if isinstance(sub, ast.Constant) and sub.value == "use_sim_time":
            return True
        if isinstance(sub, ast.Name) and sub.id == "use_sim_time":
            return True
    return False


def _node_uses_launch_config_sim_time(tree: ast.AST) -> bool:
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            cname = _call_name(node)
            if cname in ("DeclareLaunchArgument", "LaunchConfiguration"):
                if node.args and _const_str(node.args[0]) == "use_sim_time":
                    return True
                name_kw = _kwarg(node, "name")
                if _const_str(name_kw) == "use_sim_time":
                    return True
    return False


def _is_one_shot_node(call: ast.Call) -> bool:
    pkg = _const_str(_kwarg(call, "package")) or ""
    exe = _const_str(_kwarg(call, "executable")) or ""
    return (pkg == "ros_gz_sim" and exe == "create") or exe in ("static_transform_publisher",)


def _is_clock_source_include(call: ast.Call) -> bool:
    for sub in ast.walk(call):
        if isinstance(sub, ast.Constant) and isinstance(sub.value, str):
            low = sub.value.lower()
            if "gz_sim.launch.py" in low or "gazebo.launch.py" in low:
                return True
    return False


def _cond_signature(call: ast.Call) -> str:
    cond = _kwarg(call, "condition")
    if cond is None:
        return ""
    try:
        return ast.unparse(cond)
    except Exception:
        return type(cond).__name__


def _scan_launch_py(path: Path, rel_file: str, findings: list[Finding]) -> None:
    raw = _read_text(path)
    try:
        tree = ast.parse(raw, filename=rel_file)
    except SyntaxError as exc:
        findings.append(
            Finding(
                rule_id="LAUNCH-SYNTAX-ERROR",
                severity=SEVERITY_ERROR,
                category="launch",
                file=rel_file,
                line=exc.lineno or 1,
                message=f"Launch Python 语法错误：{exc.msg}",
                fix_hint="修复 Python 语法错误后再执行 ros2 launch。",
            )
        )
        return

    declares_sim_time = _node_uses_launch_config_sim_time(tree)
    has_jsp = False
    rsp_occurrences: list[tuple[tuple[tuple[int, str], ...], str, int]] = []
    if_counter = 0

    def walk_node(node: ast.AST, branch_path: tuple[tuple[int, str], ...]) -> None:
        nonlocal if_counter, has_jsp

        if isinstance(node, ast.If):
            if_counter += 1
            cid = if_counter
            walk_node(node.test, branch_path)
            for stmt in node.body:
                walk_node(stmt, branch_path + ((cid, "then"),))
            if node.orelse:
                # Flatten elif chains with distinct branch IDs
                if len(node.orelse) == 1 and isinstance(node.orelse[0], ast.If):
                    elif_node = node.orelse[0]
                    walk_node(elif_node.test, branch_path + ((cid, "elif_test"),))
                    for stmt in elif_node.body:
                        walk_node(stmt, branch_path + ((cid, "elif"),))
                    for stmt in elif_node.orelse:
                        walk_node(stmt, branch_path + ((cid, "else"),))
                else:
                    for stmt in node.orelse:
                        walk_node(stmt, branch_path + ((cid, "else"),))
            return

        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            if_counter += 1
            fn_branch = branch_path + ((if_counter, f"fn:{node.name}"),)
            for stmt in node.body:
                walk_node(stmt, fn_branch)
            return

        if isinstance(node, ast.Call):
            cname = _call_name(node)
            if cname == "Node":
                pkg = _const_str(_kwarg(node, "package")) or ""
                exe = _const_str(_kwarg(node, "executable")) or ""
                if exe in ("joint_state_publisher", "joint_state_publisher_gui") or pkg in (
                    "joint_state_publisher",
                    "joint_state_publisher_gui",
                ):
                    has_jsp = True
                if exe == "robot_state_publisher" or (pkg == "robot_state_publisher" and not exe):
                    rsp_occurrences.append((branch_path, _cond_signature(node), node.lineno))

                if declares_sim_time and not _is_one_shot_node(node):
                    params_kw = _kwarg(node, "parameters")
                    if not _node_references_use_sim_time(params_kw):
                        findings.append(
                            Finding(
                                rule_id="LAUNCH-USE-SIM-TIME",
                                severity=SEVERITY_WARN,
                                category="launch",
                                file=rel_file,
                                line=node.lineno,
                                message=f"节点 '{exe or pkg or '<unknown>'}' 未转发 use_sim_time 参数",
                                fix_hint="在 parameters=[{'use_sim_time': use_sim_time}] 中透传仿真时钟参数。",
                            )
                        )

            elif cname == "IncludeLaunchDescription":
                args_kw = _kwarg(node, "launch_arguments")
                if args_kw is not None:
                    # Catch Python set instead of dict in launch_arguments
                    is_set_literal = isinstance(args_kw, ast.Set)
                    is_set_items = (
                        isinstance(args_kw, ast.Call)
                        and isinstance(args_kw.func, ast.Attribute)
                        and args_kw.func.attr == "items"
                        and isinstance(args_kw.func.value, ast.Set)
                    )
                    if is_set_literal or is_set_items:
                        findings.append(
                            Finding(
                                rule_id="LAUNCH-ARGS-SET",
                                severity=SEVERITY_ERROR,
                                category="launch",
                                file=rel_file,
                                line=args_kw.lineno,
                                message="launch_arguments 使用了 Python set（{a, b}）而非 dict.items()（{a: b}.items()）",
                                fix_hint="将集合字面量改为字典并调用 .items()，例如 launch_arguments={'use_sim_time': use_sim_time}.items()。",
                            )
                        )
                    elif isinstance(args_kw, ast.Dict):
                        findings.append(
                            Finding(
                                rule_id="LAUNCH-ARGS-SET",
                                severity=SEVERITY_ERROR,
                                category="launch",
                                file=rel_file,
                                line=args_kw.lineno,
                                message="launch_arguments 直接传入了 dict 而未调用 .items()（ROS 2 启动时会按 key 解包崩溃）",
                                fix_hint="在字典末尾加上 .items()，例如 launch_arguments={...}.items()。",
                            )
                        )
                    elif declares_sim_time and not _is_clock_source_include(node):
                        if not _node_references_use_sim_time(args_kw):
                            findings.append(
                                Finding(
                                    rule_id="LAUNCH-USE-SIM-TIME",
                                    severity=SEVERITY_WARN,
                                    category="launch",
                                    file=rel_file,
                                    line=node.lineno,
                                    message="IncludeLaunchDescription 未在 launch_arguments 中转发 use_sim_time",
                                    fix_hint="若子 launch 需要同步时钟，请在 launch_arguments 中添加 'use_sim_time': use_sim_time。",
                                )
                            )
                elif declares_sim_time and not _is_clock_source_include(node):
                    findings.append(
                        Finding(
                            rule_id="LAUNCH-USE-SIM-TIME",
                            severity=SEVERITY_WARN,
                            category="launch",
                            file=rel_file,
                            line=node.lineno,
                            message="IncludeLaunchDescription 缺少 launch_arguments（未转发 use_sim_time）",
                            fix_hint="添加 launch_arguments={'use_sim_time': use_sim_time}.items()。",
                        )
                    )

        for child in ast.iter_child_nodes(node):
            walk_node(child, branch_path)

    walk_node(tree, ())

    # Detect duplicate robot_state_publisher nodes that are NOT mutually exclusive
    def _branches_mutex(
        b1: tuple[tuple[int, str], ...], b2: tuple[tuple[int, str], ...]
    ) -> bool:
        d1 = dict(b1)
        d2 = dict(b2)
        for cid in set(d1).intersection(d2):
            if d1[cid] != d2[cid] and "test" not in d1[cid] and "test" not in d2[cid]:
                return True
        return False

    reported_dup_lines: set[int] = set()
    for i in range(len(rsp_occurrences)):
        b1, c1, l1 = rsp_occurrences[i]
        for j in range(i + 1, len(rsp_occurrences)):
            b2, c2, l2 = rsp_occurrences[j]
            if _branches_mutex(b1, b2):
                continue
            if c1 != c2 and (c1 or c2):
                # Different explicit launch conditions (e.g. IfCondition vs UnlessCondition)
                continue
            if l2 in reported_dup_lines:
                continue
            reported_dup_lines.add(l2)
            extra = (
                "（且同文件缺少 joint_state_publisher，疑似复制粘贴笔误！）"
                if not has_jsp
                else ""
            )
            findings.append(
                Finding(
                    rule_id="LAUNCH-DUP-RSP",
                    severity=SEVERITY_ERROR,
                    category="launch",
                    file=rel_file,
                    line=l2,
                    message=f"同一启动分支内重复启动了 robot_state_publisher（首次在第 {l1} 行）{extra}",
                    fix_hint="将第二个节点改为 joint_state_publisher / joint_state_publisher_gui 或移除重复节点。",
                    bug_ref="Bug #1",
                )
            )


# ---------------------------------------------------------------------------
# Workspace Orchestrator
# ---------------------------------------------------------------------------

def _collect_workspace_files(workspace: Path) -> dict[str, list[Path]]:
    buckets: dict[str, list[Path]] = {
        "urdf_xacro": [],
        "sdf": [],
        "yaml": [],
        "lua": [],
        "launch": [],
    }
    for path in sorted(workspace.rglob("*")):
        if not path.is_file():
            continue
        if any(part in _EXCLUDED_DIRS for part in path.relative_to(workspace).parts):
            continue
        name_low = path.name.lower()
        if name_low.endswith((".urdf", ".urdf.xacro", ".xacro")):
            buckets["urdf_xacro"].append(path)
        elif name_low.endswith(".sdf"):
            buckets["sdf"].append(path)
        elif name_low.endswith((".yaml", ".yml")):
            buckets["yaml"].append(path)
        elif name_low.endswith(".lua"):
            buckets["lua"].append(path)
        elif name_low.endswith(".launch.py") or name_low.endswith("_launch.py"):
            buckets["launch"].append(path)
    return buckets


def scan_workspace(
    workspace: str | Path,
    *,
    distro: str = "jazzy",
    wheel_tol: float = 0.002,
) -> ScanReport:
    """Scan a ROS 2 workspace (or fixture directory) statically without ROS 2 installed."""
    ws_path = Path(workspace).resolve()
    if not ws_path.is_dir():
        raise FileNotFoundError(f"Workspace directory not found: {ws_path}")

    norm_distro = distro.strip().lower()
    if norm_distro not in ("jazzy", "humble"):
        raise ValueError(f"Unsupported ROS 2 distro '{distro}'. Expected 'jazzy' or 'humble'.")

    buckets = _collect_workspace_files(ws_path)
    findings: list[Finding] = []
    tf_graph = TFGraph()
    wheel_metrics: dict[str, list[dict[str, Any]]] = {}
    sdf_worlds: list[str] = []
    gazebo_world_plugins: list[tuple[str, str, int]] = []

    # 1. URDF / Xacro
    _scan_urdf_xacro_files(
        buckets["urdf_xacro"], ws_path, findings, tf_graph, wheel_metrics, gazebo_world_plugins
    )

    # 2. SDF (also extracts world names for bridge hints & cross-checks duplicate plugins)
    _scan_sdf_files(buckets["sdf"], ws_path, findings, sdf_worlds, gazebo_world_plugins)

    # 3. YAML (ros_gz_bridge, Nav2, hardware profiles / wheel_separation)
    bridge_files: list[str] = []
    nav2_files: list[str] = []
    other_yaml_files: list[str] = []
    for ypath in buckets["yaml"]:
        rel_file = _rel_path(ws_path, ypath)
        raw = _read_text(ypath)
        raw_lines = raw.splitlines()
        # Skip docker-compose or non-ROS CI files cleanly
        if ypath.name.lower().startswith("docker-compose"):
            other_yaml_files.append(rel_file)
            continue
        try:
            data = load_yaml_text(raw)
        except Exception as exc:
            findings.append(
                Finding(
                    rule_id="YAML-PARSE-ERROR",
                    severity=SEVERITY_ERROR,
                    category="config",
                    file=rel_file,
                    line=1,
                    message=f"YAML 解析失败：{exc}",
                    fix_hint="检查缩进（仅使用空格）、冒号空格与引号配对。",
                )
            )
            other_yaml_files.append(rel_file)
            continue

        if _is_bridge_yaml(data, ypath):
            bridge_files.append(rel_file)
            _scan_bridge_yaml(data, rel_file, raw_lines, sdf_worlds, findings)
        elif _is_nav2_yaml(data, ypath):
            nav2_files.append(rel_file)
            _scan_nav2_yaml(data, ypath, rel_file, raw_lines, norm_distro, findings)
            _collect_yaml_wheel_metrics(data, rel_file, raw_lines, wheel_metrics)
        else:
            other_yaml_files.append(rel_file)
            _collect_yaml_wheel_metrics(data, rel_file, raw_lines, wheel_metrics)

    # 4. Cross-file wheel_separation & wheel_radius consistency
    _check_wheel_metrics(wheel_metrics, findings, wheel_tol)

    # 5. Cartographer Lua
    for lpath in buckets["lua"]:
        _scan_cartographer_lua(lpath, _rel_path(ws_path, lpath), findings)

    # 6. ROS 2 Launch Python AST
    for ppath in buckets["launch"]:
        _scan_launch_py(ppath, _rel_path(ws_path, ppath), findings)

    # Stable severity-first sorting
    sev_rank = {SEVERITY_ERROR: 0, SEVERITY_WARN: 1, SEVERITY_INFO: 2}
    findings.sort(key=lambda f: (sev_rank.get(f.severity, 9), f.file, f.line, f.rule_id))

    scanned_files = {
        "urdf_xacro": [_rel_path(ws_path, p) for p in buckets["urdf_xacro"]],
        "sdf": [_rel_path(ws_path, p) for p in buckets["sdf"]],
        "bridge_yaml": bridge_files,
        "nav2_yaml": nav2_files,
        "other_yaml": other_yaml_files,
        "lua": [_rel_path(ws_path, p) for p in buckets["lua"]],
        "launch_py": [_rel_path(ws_path, p) for p in buckets["launch"]],
    }

    return ScanReport(
        workspace=ws_path.as_posix(),
        distro=norm_distro,
        scanned_files=scanned_files,
        findings=findings,
        tf_graph=tf_graph,
        wheel_metrics=wheel_metrics,
        sdf_worlds=sdf_worlds,
    )
