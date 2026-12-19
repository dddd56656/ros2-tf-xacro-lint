"""ros2-tf-xacro-lint: Zero-ROS-2 static linter & SVG TF2 tree visualizer."""

from .rules import Finding, ScanReport, TFEdge, TFGraph, scan_workspace
from .tf_viz import render_html_report, render_severity_bar_svg, render_tf_tree_svg

__version__ = "0.1.0"
__all__ = [
    "Finding",
    "ScanReport",
    "TFEdge",
    "TFGraph",
    "__version__",
    "render_html_report",
    "render_severity_bar_svg",
    "render_tf_tree_svg",
    "scan_workspace",
]
