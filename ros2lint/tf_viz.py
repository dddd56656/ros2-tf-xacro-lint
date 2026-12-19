"""Zero-CDN XML-valid inline SVG TF2 frame tree & standalone XSS-safe HTML audit report."""

from __future__ import annotations

from collections import defaultdict
import html
import re
from typing import Any

from .rules import SEVERITY_ERROR, SEVERITY_INFO, SEVERITY_WARN, ScanReport, TFEdge, TFGraph

_CTRL_CHARS_RE = re.compile(r"[\x00-\x08\x0b\x0c\x0e-\x1f\x7f]")


def _esc(value: Any) -> str:
    """Strict XML/HTML escaping after stripping illegal XML 1.0 control characters."""
    cleaned = _CTRL_CHARS_RE.sub("", str(value))
    return html.escape(cleaned, quote=True)


def _node_role_style(name: str, graph: TFGraph) -> tuple[str, str, str]:
    """Return (fill, stroke, text_color) for a TF link pill."""
    low = name.lower()
    if name in graph.orphans:
        return ("#3f1d24", "#f87171", "#fecaca")
    if name in graph.error_links:
        return ("#3b1c1f", "#fb7185", "#ffe4e6")
    if name == graph.primary_root or name in graph.roots:
        return ("#06372d", "#34d399", "#d1fae5")
    if any(tok in low for tok in ("laser", "lidar", "imu", "camera", "optical", "sonar")):
        return ("#1e2749", "#818cf8", "#e0e7ff")
    if any(tok in low for tok in ("wheel", "caster")):
        return ("#2e1f47", "#c084fc", "#f3e8ff")
    return ("#172538", "#38bdf8", "#e0f2fe")


def _build_layout(graph: TFGraph) -> tuple[dict[str, tuple[float, float]], list[tuple[str, str, TFEdge]], list[TFEdge], float, float]:
    """Compute layered tree positions (x, y) for every link in the TF graph.

    Returns (positions, tree_edges, extra_edges, width, height).
    """
    node_w = 176.0
    node_h = 44.0
    h_gap = 28.0
    v_gap = 78.0
    pad_x = 42.0
    pad_y = 66.0

    defined = set(graph.links)
    orphan_set = set(graph.orphans)

    adj: dict[str, list[TFEdge]] = defaultdict(list)
    for edge in graph.edges:
        if edge.parent in defined and edge.child in defined:
            adj[edge.parent].append(edge)

    # Identify cycle edges so DFS layout never loops infinitely
    cycle_pairs: set[tuple[str, str]] = set()
    for cyc in graph.cycles:
        for i in range(len(cyc) - 1):
            cycle_pairs.add((cyc[i], cyc[i + 1]))

    # Tree roots for connected non-orphan components (include roots of pure cycles)
    non_orphan_nodes = [n for n in graph.links if n not in orphan_set]
    start_roots = [r for r in graph.roots if r in defined and r not in orphan_set]
    if not start_roots and non_orphan_nodes:
        start_roots = [non_orphan_nodes[0]]

    visited: set[str] = set()
    children_map: dict[str, list[str]] = defaultdict(list)
    tree_edges: list[tuple[str, str, TFEdge]] = []
    extra_edges: list[TFEdge] = []
    forest_roots: list[str] = []

    def build_tree(node: str) -> None:
        visited.add(node)
        for edge in adj.get(node, ()):
            ch = edge.child
            if ch in orphan_set:
                extra_edges.append(edge)
                continue
            if ch not in visited:
                children_map[node].append(ch)
                tree_edges.append((node, ch, edge))
                build_tree(ch)
            else:
                extra_edges.append(edge)

    for root in start_roots:
        if root not in visited:
            forest_roots.append(root)
            build_tree(root)

    # Any remaining non-orphan node (e.g., pure cycle with no in-degree 0 root)
    for node in non_orphan_nodes:
        if node not in visited:
            forest_roots.append(node)
            build_tree(node)

    # Compute subtree widths bottom-up
    widths: dict[str, float] = {}

    def calc_width(node: str) -> float:
        kids = children_map.get(node, [])
        if not kids:
            widths[node] = node_w
            return node_w
        total = sum(calc_width(k) for k in kids) + h_gap * (len(kids) - 1)
        widths[node] = max(node_w, total)
        return widths[node]

    for root in forest_roots:
        calc_width(root)

    positions: dict[str, tuple[float, float]] = {}

    def place(node: str, x_left: float, depth: int) -> None:
        w = widths[node]
        cx = x_left + w / 2.0
        cy = pad_y + depth * (node_h + v_gap) + node_h / 2.0
        positions[node] = (cx, cy)
        cursor = x_left
        kids = children_map.get(node, [])
        if kids:
            kids_total = sum(widths[k] for k in kids) + h_gap * (len(kids) - 1)
            cursor = x_left + (w - kids_total) / 2.0
            for k in kids:
                place(k, cursor, depth + 1)
                cursor += widths[k] + h_gap

    cursor_x = pad_x
    for root in forest_roots:
        place(root, cursor_x, 0)
        cursor_x += widths[root] + 56.0

    tree_max_x = max((x + node_w / 2.0 for x, _ in positions.values()), default=pad_x + node_w)
    tree_max_y = max((y + node_h / 2.0 for _, y in positions.values()), default=pad_y + node_h)

    # Place orphan / disconnected links cleanly in a dedicated right-hand column
    orphan_nodes = [n for n in graph.links if n in orphan_set]
    if orphan_nodes:
        ox = tree_max_x + 92.0
        oy = pad_y + node_h / 2.0
        for idx, onode in enumerate(orphan_nodes):
            positions[onode] = (ox + node_w / 2.0, oy + idx * (node_h + 44.0))
        orphan_max_y = oy + (len(orphan_nodes) - 1) * (node_h + 44.0) + node_h / 2.0
        total_w = max(760.0, ox + node_w + pad_x)
        total_h = max(220.0, max(tree_max_y, orphan_max_y) + 52.0)
    else:
        total_w = max(680.0, tree_max_x + pad_x)
        total_h = max(220.0, tree_max_y + 52.0)

    # Attach dangling edges referencing missing links to extra_edges for clarity
    for edge in graph.edges:
        if edge.parent not in defined or edge.child not in defined:
            if edge not in extra_edges:
                extra_edges.append(edge)

    return positions, tree_edges, extra_edges, total_w, total_h


def render_tf_tree_svg(tf_graph: TFGraph, *, title: str = "TF2 Frame Tree") -> str:
    """Render an inline, zero-CDN, XML-valid SVG diagram of the TF2 kinematic tree."""
    node_w = 176.0
    node_h = 44.0
    positions, tree_edges, extra_edges, width, height = _build_layout(tf_graph)

    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.1f} {height:.1f}" '
        f'width="100%" role="img" aria-label="{_esc(title)}" class="tf-svg">',
        f"  <title>{_esc(title)}</title>",
        "  <defs>",
        '    <marker id="arrow-ok" viewBox="0 0 10 10" refX="9" refY="5" '
        'markerWidth="7" markerHeight="7" orient="auto-start-reverse">',
        '      <path d="M 0 1.5 L 10 5 L 0 8.5 z" fill="#64748b"/>',
        "    </marker>",
        '    <marker id="arrow-cycle" viewBox="0 0 10 10" refX="9" refY="5" '
        'markerWidth="7" markerHeight="7" orient="auto-start-reverse">',
        '      <path d="M 0 1.5 L 10 5 L 0 8.5 z" fill="#f87171"/>',
        "    </marker>",
        "  </defs>",
        f'  <rect x="0" y="0" width="{width:.1f}" height="{height:.1f}" rx="12" fill="#0f172a"/>',
        f'  <text x="20" y="30" fill="#f1f5f9" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" '
        f'font-size="14" font-weight="700">{_esc(title)}</text>',
        f'  <text x="{width - 20:.1f}" y="30" text-anchor="end" fill="#94a3b8" '
        f'font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11">'
        f'links={len(tf_graph.links)} · joints={len(tf_graph.edges)} · '
        f'cycles={len(tf_graph.cycles)} · orphans={len(tf_graph.orphans)}</text>',
    ]

    if not tf_graph.links:
        lines.append(
            f'  <text x="{width / 2:.1f}" y="{height / 2:.1f}" text-anchor="middle" '
            f'fill="#64748b" font-family="system-ui,sans-serif" font-size="13">'
            f"未在工作空间中发现 URDF/Xacro TF 树</text>"
        )
        lines.append("</svg>")
        return "\n".join(lines)

    # Orphan zone box
    orphan_nodes = [n for n in tf_graph.links if n in tf_graph.orphans]
    if orphan_nodes:
        xs = [positions[n][0] for n in orphan_nodes]
        ys = [positions[n][1] for n in orphan_nodes]
        zx = min(xs) - node_w / 2.0 - 16.0
        zy = min(ys) - node_h / 2.0 - 28.0
        zw = node_w + 32.0
        zh = (max(ys) - min(ys)) + node_h + 44.0
        lines.append(
            f'  <rect x="{zx:.1f}" y="{zy:.1f}" width="{zw:.1f}" height="{zh:.1f}" '
            f'rx="10" fill="#2a1215" fill-opacity="0.65" stroke="#f87171" '
            f'stroke-dasharray="6 4" stroke-width="1.5"/>'
        )
        lines.append(
            f'  <text x="{zx + zw / 2.0:.1f}" y="{zy + 17:.1f}" text-anchor="middle" '
            f'fill="#fca5a5" font-family="ui-monospace,Consolas,monospace" font-size="10" font-weight="700">'
            f"ORPHAN / DISCONNECTED</text>"
        )

    # Regular tree edges
    for parent, child, edge in tree_edges:
        x1, y1 = positions[parent]
        x2, y2 = positions[child]
        sy = y1 + node_h / 2.0
        ey = y2 - node_h / 2.0
        mid_y = (sy + ey) / 2.0
        xyz_txt = (
            f" xyz=({edge.xyz[0]:g}, {edge.xyz[1]:g}, {edge.xyz[2]:g})"
            if edge.xyz is not None
            else ""
        )
        lines.append(
            f"  <g>"
            f"<title>{_esc(edge.joint_name)} [{_esc(edge.joint_type)}]: "
            f"{_esc(parent)} -&gt; {_esc(child)}{_esc(xyz_txt)}</title>"
            f'<path d="M {x1:.1f} {sy:.1f} C {x1:.1f} {mid_y:.1f}, {x2:.1f} {mid_y:.1f}, {x2:.1f} {ey - 2:.1f}" '
            f'fill="none" stroke="#64748b" stroke-width="1.8" marker-end="url(#arrow-ok)"/>'
            f'<text x="{(x1 + x2) / 2.0:.1f}" y="{mid_y - 4:.1f}" text-anchor="middle" '
            f'fill="#94a3b8" font-family="ui-monospace,Consolas,monospace" font-size="9.5">'
            f"{_esc(edge.joint_type)}</text>"
            f"</g>"
        )

    # Cycle / extra / back edges
    for edge in extra_edges:
        if edge.parent not in positions or edge.child not in positions:
            continue
        x1, y1 = positions[edge.parent]
        x2, y2 = positions[edge.child]
        if edge.parent == edge.child:
            # Self-loop arc
            d = (
                f"M {x1 + node_w / 2.0:.1f} {y1 - 8:.1f} "
                f"C {x1 + node_w / 2.0 + 48:.1f} {y1 - 32:.1f}, "
                f"{x1 + node_w / 2.0 + 48:.1f} {y1 + 32:.1f}, "
                f"{x1 + node_w / 2.0 + 2:.1f} {y1 + 8:.1f}"
            )
            lx, ly = x1 + node_w / 2.0 + 36.0, y1
        else:
            cx = max(x1, x2) + node_w / 2.0 + 44.0
            d = (
                f"M {x1 + node_w / 2.0:.1f} {y1:.1f} "
                f"C {cx:.1f} {y1:.1f}, {cx:.1f} {y2:.1f}, {x2 + node_w / 2.0 + 2:.1f} {y2:.1f}"
            )
            lx, ly = cx - 6.0, (y1 + y2) / 2.0
        lines.append(
            f"  <g>"
            f"<title>CYCLE / EXTRA EDGE: {_esc(edge.joint_name)} ({_esc(edge.parent)} -&gt; {_esc(edge.child)})</title>"
            f'<path d="{d}" fill="none" stroke="#f87171" stroke-width="2" '
            f'stroke-dasharray="6 4" marker-end="url(#arrow-cycle)"/>'
            f'<text x="{lx:.1f}" y="{ly - 4:.1f}" text-anchor="middle" fill="#fca5a5" '
            f'font-family="ui-monospace,Consolas,monospace" font-size="9.5" font-weight="700">CYCLE</text>'
            f"</g>"
        )

    # Nodes
    for link in tf_graph.links:
        cx, cy = positions[link]
        x = cx - node_w / 2.0
        y = cy - node_h / 2.0
        fill, stroke, text_col = _node_role_style(link, tf_graph)
        dash = ' stroke-dasharray="5 3"' if link in tf_graph.orphans else ""
        label = link if len(link) <= 22 else link[:20] + ".."
        has_in = tf_graph.link_has_inertial.get(link, False)
        sub_bits: list[str] = []
        if link == tf_graph.primary_root:
            sub_bits.append("ROOT")
        elif link in tf_graph.orphans:
            sub_bits.append("ORPHAN")
        elif link in tf_graph.error_links:
            sub_bits.append("ERR")
        sub_bits.append("inertial" if has_in else "frame-only")
        sub_txt = " · ".join(sub_bits)

        lines.append(
            f"  <g>"
            f"<title>{_esc(link)} ({_esc(sub_txt)})</title>"
            f'<rect x="{x:.1f}" y="{y:.1f}" width="{node_w:.1f}" height="{node_h:.1f}" '
            f'rx="8" fill="{fill}" stroke="{stroke}" stroke-width="1.8"{dash}/>'
            f'<text x="{cx:.1f}" y="{cy - 3:.1f}" text-anchor="middle" fill="{text_col}" '
            f'font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" '
            f'font-size="11.5" font-weight="700">{_esc(label)}</text>'
            f'<text x="{cx:.1f}" y="{cy + 13:.1f}" text-anchor="middle" fill="#94a3b8" '
            f'font-family="ui-monospace,Consolas,monospace" font-size="9.5">{_esc(sub_txt)}</text>'
            f"</g>"
        )

    lines.append("</svg>")
    return "\n".join(lines)


def render_severity_bar_svg(report: ScanReport) -> str:
    """Render an inline XML-valid SVG summarizing findings by category & severity."""
    categories = ("urdf", "tf", "bridge", "cartographer", "nav2", "launch", "config")
    cat_labels = {
        "urdf": "URDF/Xacro",
        "tf": "TF2 Tree",
        "bridge": "GZ Bridge/SDF",
        "cartographer": "Cartographer Lua",
        "nav2": "Nav2 YAML",
        "launch": "Launch AST",
        "config": "Config YAML",
    }
    counts: dict[str, dict[str, int]] = {
        c: {SEVERITY_ERROR: 0, SEVERITY_WARN: 0, SEVERITY_INFO: 0} for c in categories
    }
    for f in report.findings:
        bucket = counts.setdefault(
            f.category, {SEVERITY_ERROR: 0, SEVERITY_WARN: 0, SEVERITY_INFO: 0}
        )
        bucket[f.severity] = bucket.get(f.severity, 0) + 1

    active_cats = [c for c in categories if sum(counts[c].values()) > 0]
    if not active_cats:
        active_cats = list(categories[:6])

    max_total = max((sum(counts[c].values()) for c in active_cats), default=1)
    max_total = max(1, max_total)

    row_h = 30.0
    width = 620.0
    height = 56.0 + len(active_cats) * row_h + 26.0
    bar_x = 152.0
    bar_max_w = 390.0

    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.1f} {height:.1f}" '
        f'width="100%" role="img" aria-label="Findings by category">',
        "  <title>Findings by category and severity</title>",
        f'  <rect x="0" y="0" width="{width:.1f}" height="{height:.1f}" rx="12" fill="#0f172a"/>',
        '  <text x="18" y="28" fill="#f1f5f9" font-family="ui-monospace,Consolas,monospace" '
        'font-size="13" font-weight="700">Findings Breakdown by Subsystem</text>',
        '  <text x="602" y="28" text-anchor="end" fill="#94a3b8" '
        'font-family="ui-monospace,Consolas,monospace" font-size="10.5">'
        'ERROR (red) · WARN (amber) · INFO (blue)</text>',
    ]

    for idx, cat in enumerate(active_cats):
        y = 50.0 + idx * row_h
        c_err = counts[cat][SEVERITY_ERROR]
        c_warn = counts[cat][SEVERITY_WARN]
        c_info = counts[cat][SEVERITY_INFO]
        total = c_err + c_warn + c_info
        lines.append(
            f'  <text x="18" y="{y + 16:.1f}" fill="#cbd5e1" '
            f'font-family="ui-monospace,Consolas,monospace" font-size="11.5">'
            f'{_esc(cat_labels.get(cat, cat))}</text>'
        )
        lines.append(
            f'  <rect x="{bar_x:.1f}" y="{y + 4:.1f}" width="{bar_max_w:.1f}" height="16" '
            f'rx="4" fill="#1e293b"/>'
        )
        cur_x = bar_x
        for val, color in ((c_err, "#ef4444"), (c_warn, "#f59e0b"), (c_info, "#38bdf8")):
            if val <= 0:
                continue
            seg_w = max(8.0, (val / max_total) * bar_max_w)
            if cur_x + seg_w > bar_x + bar_max_w:
                seg_w = bar_x + bar_max_w - cur_x
            lines.append(
                f'  <rect x="{cur_x:.1f}" y="{y + 4:.1f}" width="{seg_w:.1f}" height="16" '
                f'rx="3" fill="{color}"/>'
            )
            cur_x += seg_w
        lines.append(
            f'  <text x="{bar_x + bar_max_w + 12:.1f}" y="{y + 16:.1f}" fill="#94a3b8" '
            f'font-family="ui-monospace,Consolas,monospace" font-size="11">{total}</text>'
        )

    lines.append("</svg>")
    return "\n".join(lines)


def _render_findings_rows(report: ScanReport, scope: str) -> str:
    if not report.findings:
        return (
            f'<tr class="finding-row" data-scope="{_esc(scope)}" data-sev="OK" data-cat="all">'
            f'<td colspan="6" class="empty-cell">0 个问题 — 全部静态体检规则通过 (PASS)</td></tr>'
        )
    rows: list[str] = []
    for f in report.findings:
        sev_cls = f.severity.lower()
        loc = f"{f.file}:{f.line}" if f.line > 0 else f.file
        bug_badge = (
            f'<span class="bug-badge">{_esc(f.bug_ref)}</span>'
            if f.bug_ref
            else '<span class="muted">-</span>'
        )
        rows.append(
            f'<tr class="finding-row" data-scope="{_esc(scope)}" '
            f'data-sev="{_esc(f.severity)}" data-cat="{_esc(f.category)}">'
            f'<td><span class="sev sev-{_esc(sev_cls)}">{_esc(f.severity)}</span></td>'
            f'<td><code class="rule">{_esc(f.rule_id)}</code></td>'
            f"<td>{bug_badge}</td>"
            f'<td><code class="loc">{_esc(loc)}</code></td>'
            f"<td>{_esc(f.message)}</td>"
            f'<td class="hint">{_esc(f.fix_hint)}</td>'
            f"</tr>"
        )
    return "\n".join(rows)


def _render_wheel_table(report: ScanReport) -> str:
    sep_items = report.wheel_metrics.get("wheel_separation", [])
    rad_items = report.wheel_metrics.get("wheel_radius", [])
    all_items = [("wheel_separation", e) for e in sep_items] + [
        ("wheel_radius", e) for e in rad_items
    ]
    if not all_items:
        return ""
    rows = []
    for metric, entry in all_items:
        loc = f"{entry.get('file', '')}:{entry.get('line', 0)}"
        rows.append(
            f"<tr><td><code>{_esc(metric)}</code></td>"
            f"<td><code>{_esc(entry.get('source', ''))}</code></td>"
            f"<td><strong>{_esc(entry.get('value', ''))} m</strong></td>"
            f"<td><code>{_esc(loc)}</code></td></tr>"
        )
    return (
        '<section class="card"><h2>Cross-File Geometry Consistency</h2>'
        '<div class="table-wrap"><table><thead><tr>'
        "<th>Metric</th><th>Source</th><th>Value</th><th>Location</th>"
        f"</tr></thead><tbody>{''.join(rows)}</tbody></table></div></section>"
    )


def render_html_report(
    report: ScanReport,
    *,
    comparison_report: ScanReport | None = None,
    title: str = "ros2-tf-xacro-lint 静态体检报告",
) -> str:
    """Render a standalone, zero-CDN, XSS-safe HTML audit report with inline SVG TF2 trees."""
    primary_svg = render_tf_tree_svg(
        report.tf_graph,
        title="TF2 Frame Tree"
        if comparison_report is None
        else "Buggy Course-Pattern Fixture — TF2 Tree (FAIL)",
    )
    breakdown_svg = render_severity_bar_svg(report)
    verdict_cls = "pass" if report.passed else "fail"
    verdict_txt = "PASS · 0 Errors" if report.passed else f"FAIL · {report.error_count} Errors"

    comparison_html = ""
    if comparison_report is not None:
        clean_svg = render_tf_tree_svg(
            comparison_report.tf_graph,
            title="Clean patrol_bot-Style Fixture — TF2 Tree (PASS)",
        )
        c_verdict = (
            "PASS · 0 Errors"
            if comparison_report.passed
            else f"FAIL · {comparison_report.error_count} Errors"
        )
        c_cls = "pass" if comparison_report.passed else "fail"
        comparison_html = f"""
  <section class="card">
    <div class="section-head">
      <h2>对照验证：修复后 patrol_bot 风格基线 (Clean Fixture)</h2>
      <span class="verdict {c_cls}">{_esc(c_verdict)}</span>
    </div>
    <div class="kpi-grid">
      <div class="kpi"><div class="kpi-label">Errors</div><div class="kpi-val ok">{comparison_report.error_count}</div></div>
      <div class="kpi"><div class="kpi-label">Warnings</div><div class="kpi-val">{comparison_report.warn_count}</div></div>
      <div class="kpi"><div class="kpi-label">TF Links</div><div class="kpi-val">{len(comparison_report.tf_graph.links)}</div></div>
      <div class="kpi"><div class="kpi-label">TF Joints</div><div class="kpi-val">{len(comparison_report.tf_graph.edges)}</div></div>
      <div class="kpi"><div class="kpi-label">Cycles</div><div class="kpi-val ok">{len(comparison_report.tf_graph.cycles)}</div></div>
      <div class="kpi"><div class="kpi-label">Orphans</div><div class="kpi-val ok">{len(comparison_report.tf_graph.orphans)}</div></div>
    </div>
    <div class="svg-box">{clean_svg}</div>
    {_render_wheel_table(comparison_report)}
    <div class="table-wrap" style="margin-top:12px;">
      <table>
        <thead><tr><th>Severity</th><th>Rule</th><th>Bug</th><th>Location</th><th>Message</th><th>Fix Hint</th></tr></thead>
        <tbody>{_render_findings_rows(comparison_report, "clean")}</tbody>
      </table>
    </div>
  </section>"""

    return f"""<!DOCTYPE html>
<html lang="zh-CN" data-theme="dark">
<head>
  <meta charset="utf-8"/>
  <meta name="viewport" content="width=device-width, initial-scale=1"/>
  <title>{_esc(title)}</title>
  <style>
    :root {{
      --bg: #0b1120;
      --surface: #111827;
      --surface-2: #0f172a;
      --border: #1e293b;
      --text: #e2e8f0;
      --muted: #94a3b8;
      --accent: #38bdf8;
      --err: #ef4444;
      --warn: #f59e0b;
      --ok: #10b981;
    }}
    html[data-theme="light"] {{
      --bg: #f8fafc;
      --surface: #ffffff;
      --surface-2: #f1f5f9;
      --border: #e2e8f0;
      --text: #0f172a;
      --muted: #475569;
    }}
    * {{ box-sizing: border-box; }}
    body {{
      margin: 0; padding: 24px; background: var(--bg); color: var(--text);
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
      line-height: 1.5;
    }}
    .container {{ max-width: 1220px; margin: 0 auto; }}
    header {{
      display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center;
      gap: 12px; margin-bottom: 20px; padding-bottom: 16px; border-bottom: 1px solid var(--border);
    }}
    h1 {{ margin: 0; font-size: 1.45rem; letter-spacing: -0.01em; }}
    h2 {{ margin: 0 0 12px 0; font-size: 1.08rem; }}
    .sub {{ color: var(--muted); font-size: 0.85rem; margin-top: 4px; font-family: ui-monospace, Consolas, monospace; }}
    .actions {{ display: flex; gap: 10px; align-items: center; }}
    .verdict {{
      padding: 6px 14px; border-radius: 999px; font-weight: 700; font-size: 0.82rem;
      font-family: ui-monospace, Consolas, monospace; letter-spacing: 0.03em;
    }}
    .verdict.pass {{ background: rgba(16, 185, 129, 0.16); color: #34d399; border: 1px solid rgba(52, 211, 153, 0.45); }}
    .verdict.fail {{ background: rgba(239, 68, 68, 0.16); color: #f87171; border: 1px solid rgba(248, 113, 113, 0.45); }}
    button {{
      cursor: pointer; border: 1px solid var(--border); background: var(--surface);
      color: var(--text); border-radius: 8px; padding: 6px 12px; font-size: 0.82rem;
    }}
    button.active {{ background: #0284c7; border-color: #38bdf8; color: #ffffff; }}
    .card {{
      background: var(--surface); border: 1px solid var(--border); border-radius: 14px;
      padding: 18px; margin-bottom: 18px;
    }}
    .section-head {{ display: flex; justify-content: space-between; align-items: center; gap: 10px; margin-bottom: 12px; }}
    .kpi-grid {{
      display: grid; grid-template-columns: repeat(auto-fit, minmax(120px, 1fr));
      gap: 10px; margin-bottom: 14px;
    }}
    .kpi {{
      background: var(--surface-2); border: 1px solid var(--border); border-radius: 10px; padding: 10px 12px;
    }}
    .kpi-label {{ color: var(--muted); font-size: 0.74rem; text-transform: uppercase; letter-spacing: 0.04em; }}
    .kpi-val {{ font-size: 1.35rem; font-weight: 700; font-family: ui-monospace, Consolas, monospace; margin-top: 2px; }}
    .kpi-val.err {{ color: #f87171; }}
    .kpi-val.warn {{ color: #fbbf24; }}
    .kpi-val.ok {{ color: #34d399; }}
    .svg-box {{ overflow-x: auto; border-radius: 12px; border: 1px solid var(--border); background: #0f172a; margin-bottom: 12px; }}
    .filters {{ display: flex; flex-wrap: wrap; gap: 8px; margin-bottom: 12px; }}
    .table-wrap {{ overflow-x: auto; }}
    table {{ width: 100%; border-collapse: collapse; font-size: 0.84rem; }}
    th, td {{ text-align: left; padding: 9px 10px; border-bottom: 1px solid var(--border); vertical-align: top; }}
    th {{ color: var(--muted); font-size: 0.75rem; text-transform: uppercase; letter-spacing: 0.04em; background: var(--surface-2); }}
    .sev {{
      display: inline-block; padding: 2px 8px; border-radius: 6px; font-weight: 700;
      font-size: 0.74rem; font-family: ui-monospace, Consolas, monospace;
    }}
    .sev-error {{ background: rgba(239, 68, 68, 0.18); color: #f87171; }}
    .sev-warn {{ background: rgba(245, 158, 11, 0.18); color: #fbbf24; }}
    .sev-info {{ background: rgba(56, 189, 248, 0.18); color: #38bdf8; }}
    .bug-badge {{
      display: inline-block; padding: 2px 7px; border-radius: 6px; font-size: 0.72rem;
      background: rgba(129, 140, 248, 0.18); color: #a5b4fc; font-family: ui-monospace, Consolas, monospace;
    }}
    code.rule {{ color: #7dd3fc; font-size: 0.78rem; }}
    code.loc {{ color: var(--muted); font-size: 0.78rem; word-break: break-all; }}
    .hint {{ color: var(--muted); font-size: 0.8rem; }}
    .muted {{ color: var(--muted); }}
    .empty-cell {{ text-align: center; color: #34d399; font-weight: 600; padding: 18px; }}
    footer {{ text-align: center; color: var(--muted); font-size: 0.78rem; margin-top: 22px; }}
  </style>
</head>
<body>
<div class="container">
  <header>
    <div>
      <h1>{_esc(title)}</h1>
      <div class="sub">workspace: {_esc(report.workspace)} · distro: {_esc(report.distro)} · zero-ROS-2 static linter</div>
    </div>
    <div class="actions">
      <span class="verdict {verdict_cls}">{_esc(verdict_txt)}</span>
      <button type="button" id="themeBtn">Light / Dark</button>
    </div>
  </header>

  <section class="card">
    <div class="kpi-grid">
      <div class="kpi"><div class="kpi-label">Errors</div><div class="kpi-val {'err' if report.error_count else 'ok'}">{report.error_count}</div></div>
      <div class="kpi"><div class="kpi-label">Warnings</div><div class="kpi-val {'warn' if report.warn_count else 'ok'}">{report.warn_count}</div></div>
      <div class="kpi"><div class="kpi-label">Infos</div><div class="kpi-val">{report.info_count}</div></div>
      <div class="kpi"><div class="kpi-label">TF Links</div><div class="kpi-val">{len(report.tf_graph.links)}</div></div>
      <div class="kpi"><div class="kpi-label">TF Joints</div><div class="kpi-val">{len(report.tf_graph.edges)}</div></div>
      <div class="kpi"><div class="kpi-label">Cycles / Orphans</div><div class="kpi-val {'err' if (report.tf_graph.cycles or report.tf_graph.orphans) else 'ok'}">{len(report.tf_graph.cycles)} / {len(report.tf_graph.orphans)}</div></div>
    </div>
    <div class="svg-box">{primary_svg}</div>
    <div class="svg-box">{breakdown_svg}</div>
  </section>

  {_render_wheel_table(report)}

  <section class="card">
    <h2>Findings Detail ({len(report.findings)})</h2>
    <div class="filters" id="sevFilters">
      <button type="button" class="active" data-filter="ALL">ALL ({len(report.findings)})</button>
      <button type="button" data-filter="ERROR">ERROR ({report.error_count})</button>
      <button type="button" data-filter="WARN">WARN ({report.warn_count})</button>
      <button type="button" data-filter="INFO">INFO ({report.info_count})</button>
    </div>
    <div class="table-wrap">
      <table>
        <thead><tr><th>Severity</th><th>Rule</th><th>Bug</th><th>Location</th><th>Message</th><th>Fix Hint</th></tr></thead>
        <tbody>{_render_findings_rows(report, "primary")}</tbody>
      </table>
    </div>
  </section>

  {comparison_html}

  <footer>ros2-tf-xacro-lint · Pure Python 3.10+ stdlib · Zero-CDN Offline Report · MIT © 2026 苏炜炜</footer>
</div>
<script>
(function () {{
  var themeBtn = document.getElementById("themeBtn");
  if (themeBtn) {{
    themeBtn.addEventListener("click", function () {{
      var root = document.documentElement;
      root.setAttribute("data-theme", root.getAttribute("data-theme") === "dark" ? "light" : "dark");
    }});
  }}
  var buttons = document.querySelectorAll("#sevFilters button");
  buttons.forEach(function (btn) {{
    btn.addEventListener("click", function () {{
      buttons.forEach(function (b) {{ b.classList.remove("active"); }});
      btn.classList.add("active");
      var f = btn.getAttribute("data-filter");
      document.querySelectorAll('tr.finding-row[data-scope="primary"]').forEach(function (row) {{
        var sev = row.getAttribute("data-sev");
        row.style.display = (f === "ALL" || sev === f) ? "" : "none";
      }});
    }});
  }});
}})();
</script>
</body>
</html>
"""
