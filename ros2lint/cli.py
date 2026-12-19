"""Command-line interface for ros2-tf-xacro-lint."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import tempfile
from typing import Sequence

from .fixtures import write_buggy_fixture, write_clean_fixture
from .rules import ScanReport, scan_workspace
from .tf_viz import render_html_report, render_tf_tree_svg


def _configure_utf8_stdout() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        try:
            sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


def _print_report_summary(report: ScanReport, label: str = "") -> None:
    header = f"[{label}] " if label else ""
    status = "PASS" if report.passed else "FAIL"
    print(
        f"{header}{status} | distro={report.distro} | "
        f"errors={report.error_count} warnings={report.warn_count} infos={report.info_count} | "
        f"tf_links={len(report.tf_graph.links)} joints={len(report.tf_graph.edges)} "
        f"cycles={len(report.tf_graph.cycles)} orphans={len(report.tf_graph.orphans)}"
    )
    for f in report.findings:
        loc = f"{f.file}:{f.line}" if f.line > 0 else f.file
        bug = f" [{f.bug_ref}]" if f.bug_ref else ""
        print(f"  - {f.severity:<5} {f.rule_id}{bug} ({loc}): {f.message}")


def _write_scan_outputs(report: ScanReport, out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    html_text = render_html_report(report)
    svg_text = render_tf_tree_svg(report.tf_graph)
    (out_dir / "report.html").write_text(html_text, encoding="utf-8")
    (out_dir / "tf_tree.svg").write_text(svg_text, encoding="utf-8")
    (out_dir / "report.json").write_text(
        json.dumps(report.to_dict(), ensure_ascii=False, indent=2), encoding="utf-8"
    )


def _cmd_scan(args: argparse.Namespace) -> int:
    ws_dir = Path(args.ros2_ws_dir)
    if not ws_dir.is_dir():
        print(f"ERROR: workspace directory does not exist: {ws_dir}", file=sys.stderr)
        return 2

    report = scan_workspace(ws_dir, distro=args.distro, wheel_tol=args.wheel_tol)
    if args.out:
        _write_scan_outputs(report, Path(args.out))

    if args.json:
        print(json.dumps(report.to_dict(), ensure_ascii=False, indent=2))
    else:
        _print_report_summary(report, label="SCAN")
        if args.out:
            out_path = Path(args.out).resolve()
            print(f"Artifacts written to: {out_path}")

    return 0 if report.passed else 1


def _cmd_demo(args: argparse.Namespace) -> int:
    out_dir = Path(args.out) if args.out else Path("demo_output")
    out_dir.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="ros2lint_demo_") as tmp:
        tmp_root = Path(tmp)
        buggy_dir = write_buggy_fixture(tmp_root / "buggy_ws")
        clean_dir = write_clean_fixture(tmp_root / "clean_ws")

        buggy_report = scan_workspace(buggy_dir, distro=args.distro)
        clean_report = scan_workspace(clean_dir, distro=args.distro)

    buggy_exit = 0 if buggy_report.passed else 1
    clean_exit = 0 if clean_report.passed else 1

    # Write standalone comparison HTML + SVGs + JSON summary
    html_text = render_html_report(
        buggy_report,
        comparison_report=clean_report,
        title="ros2-tf-xacro-lint Demo：6 类课程真实 Bug 对比体检",
    )
    (out_dir / "report.html").write_text(html_text, encoding="utf-8")
    (out_dir / "buggy_tf_tree.svg").write_text(
        render_tf_tree_svg(buggy_report.tf_graph, title="Buggy Fixture TF2 Tree"),
        encoding="utf-8",
    )
    (out_dir / "clean_tf_tree.svg").write_text(
        render_tf_tree_svg(clean_report.tf_graph, title="Clean patrol_bot TF2 Tree"),
        encoding="utf-8",
    )
    summary_payload = {
        "buggy_fixture": {
            "exit_code": buggy_exit,
            "errors": buggy_report.error_count,
            "warnings": buggy_report.warn_count,
            "rules_triggered": sorted({f.rule_id for f in buggy_report.findings}),
            "bug_refs_triggered": sorted({f.bug_ref for f in buggy_report.findings if f.bug_ref}),
        },
        "clean_fixture": {
            "exit_code": clean_exit,
            "errors": clean_report.error_count,
            "warnings": clean_report.warn_count,
            "rules_triggered": sorted({f.rule_id for f in clean_report.findings}),
        },
    }
    (out_dir / "demo_summary.json").write_text(
        json.dumps(summary_payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    _print_report_summary(buggy_report, label=f"BUGGY exit={buggy_exit}")
    print()
    _print_report_summary(clean_report, label=f"CLEAN exit={clean_exit}")
    print(f"\nDemo artifacts written to: {out_dir.resolve()}")

    if buggy_exit == 1 and clean_exit == 0:
        return 0
    print(
        f"ERROR: Demo invariant violated (expected buggy_exit=1, clean_exit=0; "
        f"got buggy_exit={buggy_exit}, clean_exit={clean_exit}).",
        file=sys.stderr,
    )
    return 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="ros2lint",
        description="零 ROS 2 环境 URDF / SDF / Bridge / Cartographer / Nav2 / Launch 静态体检与 TF 树可视化器",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    scan_p = sub.add_parser("scan", help="静态扫描 ROS 2 工作空间")
    scan_p.add_argument("ros2_ws_dir", help="待扫描的 ROS 2 工作空间根目录")
    scan_p.add_argument(
        "--distro",
        choices=("jazzy", "humble"),
        default="jazzy",
        help="目标 ROS 2 发行版（默认 jazzy）",
    )
    scan_p.add_argument("--out", default="", help="输出 report.html / tf_tree.svg / report.json 的目录")
    scan_p.add_argument("--json", action="store_true", help="以 JSON 格式输出结果")
    scan_p.add_argument(
        "--wheel-tol",
        type=float,
        default=0.002,
        help="wheel_separation / wheel_radius 跨文件容差（米，默认 0.002）",
    )
    scan_p.set_defaults(func=_cmd_scan)

    demo_p = sub.add_parser("demo", help="运行内置 buggy vs clean 对照演示并生成 SVG TF 树 HTML")
    demo_p.add_argument(
        "--distro",
        choices=("jazzy", "humble"),
        default="jazzy",
        help="目标 ROS 2 发行版（默认 jazzy）",
    )
    demo_p.add_argument("--out", default="", help="输出目录（默认 demo_output）")
    demo_p.set_defaults(func=_cmd_demo)

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    _configure_utf8_stdout()
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
