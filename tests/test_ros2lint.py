"""Comprehensive unit & integration tests for ros2-tf-xacro-lint (unittest & pytest compatible)."""

from __future__ import annotations

import json
from pathlib import Path
import re
import tempfile
import unittest
import xml.etree.ElementTree as ET

from ros2lint.cli import main as cli_main
from ros2lint.fixtures import write_buggy_fixture, write_clean_fixture
from ros2lint.rules import (
    SEVERITY_ERROR,
    SEVERITY_INFO,
    SEVERITY_WARN,
    TFEdge,
    TFGraph,
    _safe_load_yaml_fallback,
    scan_workspace,
)
from ros2lint.tf_viz import render_html_report, render_severity_bar_svg, render_tf_tree_svg


def _write_ws(root: Path, files: dict[str, str]) -> Path:
    for rel, content in files.items():
        dst = root / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_text(content, encoding="utf-8")
    return root


def _rule_ids(report) -> set[str]:
    return {f.rule_id for f in report.findings}


class TestUrdfAndTfRules(unittest.TestCase):
    def test_kdl_root_inertia_positive_and_negative(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bad = _write_ws(
                Path(tmp) / "bad",
                {
                    "robot.urdf": """<robot name="r">
                      <link name="base_link"><inertial><mass value="1.0"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
                    </robot>"""
                },
            )
            r_bad = scan_workspace(bad)
            self.assertIn("URDF-KDL-ROOT-INERTIA", _rule_ids(r_bad))

            good = _write_ws(
                Path(tmp) / "good",
                {
                    "robot.urdf": """<robot name="r">
                      <link name="base_footprint"/>
                      <joint name="j" type="fixed"><parent link="base_footprint"/><child link="base_link"/></joint>
                      <link name="base_link"><inertial><mass value="1.0"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
                    </robot>"""
                },
            )
            r_good = scan_workspace(good)
            self.assertNotIn("URDF-KDL-ROOT-INERTIA", _rule_ids(r_good))
            self.assertEqual(r_good.error_count, 0)

    def test_inertial_missing_negative_mass_and_non_positive_diag(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _write_ws(
                Path(tmp),
                {
                    "robot.urdf": """<robot name="r">
                      <link name="base_footprint"/>
                      <joint name="j1" type="fixed"><parent link="base_footprint"/><child link="vis_only"/></joint>
                      <link name="vis_only"><visual><geometry><box size="1 1 1"/></geometry></visual></link>
                      <joint name="j2" type="fixed"><parent link="base_footprint"/><child link="neg_mass"/></joint>
                      <link name="neg_mass"><inertial><mass value="-0.2"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
                      <joint name="j3" type="fixed"><parent link="base_footprint"/><child link="zero_diag"/></joint>
                      <link name="zero_diag"><inertial><mass value="0.2"/><inertia ixx="0" ixy="0" ixz="0" iyy="1" iyz="0" izz="-1"/></inertial></link>
                      <joint name="j4" type="fixed"><parent link="base_footprint"/><child link="optical_frame"/></joint>
                      <link name="optical_frame"/>
                    </robot>"""
                },
            )
            report = scan_workspace(ws)
            in_findings = [f for f in report.findings if f.rule_id == "URDF-INERTIAL"]
            self.assertEqual(len(in_findings), 3)
            # Pure optical frame without visual/collision must NOT trigger
            self.assertFalse(any("optical_frame" in f.message for f in in_findings))

    def test_joint_ref_self_loop_dup_and_multi_parent(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _write_ws(
                Path(tmp),
                {
                    "robot.urdf": """<robot name="r">
                      <link name="base"/>
                      <link name="child"/>
                      <link name="child"/>
                      <joint name="bad_ref" type="fixed"><parent link="base"/><child link="missing_link"/></joint>
                      <joint name="self_j" type="fixed"><parent link="base"/><child link="base"/></joint>
                      <joint name="p1" type="fixed"><parent link="base"/><child link="child"/></joint>
                      <joint name="p2" type="fixed"><parent link="base"/><child link="child"/></joint>
                    </robot>"""
                },
            )
            report = scan_workspace(ws)
            rids = _rule_ids(report)
            self.assertIn("URDF-DUP-LINK", rids)
            self.assertIn("URDF-JOINT-REF", rids)
            self.assertTrue(any("missing_link" in f.message for f in report.findings))
            self.assertTrue(any("自环" in f.message for f in report.findings))
            self.assertTrue(any("多个父关节" in f.message for f in report.findings))

    def test_tf_cycle_and_orphan_detection(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _write_ws(
                Path(tmp),
                {
                    "robot.urdf": """<robot name="r">
                      <link name="base_footprint"/>
                      <link name="base_link"/>
                      <joint name="base_j" type="fixed"><parent link="base_footprint"/><child link="base_link"/></joint>
                      <link name="n1"/><link name="n2"/><link name="n3"/>
                      <joint name="c1" type="fixed"><parent link="n1"/><child link="n2"/></joint>
                      <joint name="c2" type="fixed"><parent link="n2"/><child link="n3"/></joint>
                      <joint name="c3" type="fixed"><parent link="n3"/><child link="n1"/></joint>
                      <link name="lonely_sensor"/>
                    </robot>"""
                },
            )
            report = scan_workspace(ws)
            self.assertIn("TF-CYCLE", _rule_ids(report))
            self.assertIn("TF-ORPHAN", _rule_ids(report))
            self.assertEqual(len(report.tf_graph.cycles), 1)
            self.assertIn("lonely_sensor", report.tf_graph.orphans)

    def test_xacro_include_macro_and_wheel_separation_mismatch(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _write_ws(
                Path(tmp),
                {
                    "pkg/package.xml": "<package><name>my_bot</name></package>",
                    "pkg/urdf/wheels.xacro": """<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
                      <xacro:macro name="wheel" params="side y_sign">
                        <link name="${side}_wheel_link">
                          <inertial><mass value="0.1"/><inertia ixx="1e-4" ixy="0" ixz="0" iyy="1e-4" iyz="0" izz="1e-4"/></inertial>
                        </link>
                        <joint name="${side}_wheel_joint" type="continuous">
                          <origin xyz="0 ${y_sign * half_sep} 0" rpy="0 0 0"/>
                          <parent link="base_link"/>
                          <child link="${side}_wheel_link"/>
                        </joint>
                      </xacro:macro>
                    </robot>""",
                    "pkg/urdf/bot.urdf.xacro": """<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="bot">
                      <xacro:property name="half_sep" value="0.06"/>
                      <xacro:include filename="$(find my_bot)/urdf/wheels.xacro"/>
                      <link name="base_footprint"/>
                      <joint name="bj" type="fixed"><parent link="base_footprint"/><child link="base_link"/></joint>
                      <link name="base_link"/>
                      <xacro:wheel side="left" y_sign="1.0"/>
                      <xacro:wheel side="right" y_sign="-1.0"/>
                    </robot>""",
                    "pkg/config/controller.yaml": """controller_manager:
  ros__parameters:
    wheel_separation: 0.25
""",
                },
            )
            report = scan_workspace(ws)
            self.assertIn("WHEEL-SEP-MISMATCH", _rule_ids(report))
            self.assertEqual(len(report.tf_graph.links), 4)
            self.assertEqual(report.tf_graph.orphans, [])

    def test_xml_entity_guard_and_sdf_duplicate_plugin(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _write_ws(
                Path(tmp),
                {
                    "evil.urdf": '<!DOCTYPE x [<!ENTITY lol "lol">]><robot name="r"/>',
                    "world.sdf": """<sdf version="1.9"><world name="office">
                      <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
                      <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
                    </world></sdf>""",
                },
            )
            report = scan_workspace(ws)
            self.assertIn("URDF-XML-ERROR", _rule_ids(report))
            self.assertIn("SDF-DUP-PLUGIN", _rule_ids(report))


class TestBridgeLuaNav2LaunchRules(unittest.TestCase):
    def test_pure_python_yaml_fallback_handles_bridge_and_nav2(self) -> None:
        bridge_text = """---
- ros_topic_name: "/clock"
  gz_topic_name: "/clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS
# comment
- ros_topic_name: "/imu"
  gz_topic_name: "/imu"
  ros_type_name: "sensor_msgs/msg/Imu"
  gz_type_name: "gz.msgs.IMU"
  direction: GZ_TO_ROS
"""
        parsed_bridge = _safe_load_yaml_fallback(bridge_text)
        self.assertIsInstance(parsed_bridge, list)
        self.assertEqual(len(parsed_bridge), 2)
        self.assertEqual(parsed_bridge[1]["gz_type_name"], "gz.msgs.IMU")

        nav2_text = """local_costmap:
  local_costmap:
    ros__parameters:
      robot_base_frame: base_footprint
      robot_radius: 0.14
      plugins: ["obstacle_layer", "inflation_layer"]
      inflation_layer:
        inflation_radius: 0.32
"""
        parsed_nav2 = _safe_load_yaml_fallback(nav2_text)
        params = parsed_nav2["local_costmap"]["local_costmap"]["ros__parameters"]
        self.assertEqual(params["robot_radius"], 0.14)
        self.assertEqual(params["plugins"], ["obstacle_layer", "inflation_layer"])
        self.assertEqual(params["inflation_layer"]["inflation_radius"], 0.32)

    def test_bridge_yaml_positive_and_negative(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bad = _write_ws(
                Path(tmp) / "bad",
                {
                    "bridge.yaml": """- ros_topic_name: "/clock"
  gz_topic_name: "/clock"
  ros_type_name: "rosgraph_msgs/msg/clock"
  gz_type_name: "gz.msgs.clock"
  direction: gz_to_ros
- ros_topic_name: "/clock"
  gz_topic_name: "/world/empty/clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS
"""
                },
            )
            rids = _rule_ids(scan_workspace(bad))
            self.assertIn("GZ-DUP-TOPIC", rids)
            self.assertIn("GZ-TYPE-CASE", rids)
            self.assertIn("GZ-WORLD-EMPTY", rids)
            self.assertIn("GZ-MISSING-IMU", rids)

            good = _write_ws(
                Path(tmp) / "good",
                {
                    "bridge.yaml": """- ros_topic_name: "/clock"
  gz_topic_name: "/clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS
- ros_topic_name: "/imu"
  gz_topic_name: "/imu"
  ros_type_name: "sensor_msgs/msg/Imu"
  gz_type_name: "gz.msgs.IMU"
  direction: GZ_TO_ROS
"""
                },
            )
            r_good = scan_workspace(good)
            self.assertEqual(r_good.error_count, 0)
            self.assertEqual(r_good.warn_count, 0)

    def test_cartographer_lua_rules_and_comment_immunity(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bad = _write_ws(
                Path(tmp) / "bad",
                {
                    "with_odom_2d.lua": """options = {
  odom_frame = "odom",
  use_odometry = false,
  tracking_frame = "imu_link",
TRAJECTORY_BUILDER_2D.use_imu_data = false
-- return options
"""
                },
            )
            rids = _rule_ids(scan_workspace(bad))
            self.assertIn("CARTO-ODOM-FALSE", rids)
            self.assertIn("CARTO-IMU-FALSE", rids)
            self.assertIn("CARTO-LUA-SYNTAX", rids)

            good = _write_ws(
                Path(tmp) / "good",
                {
                    "patrol_2d.lua": """-- Comment with unbalanced { brace and use_odometry = false
options = {
  odom_frame = "odom",
  tracking_frame = "imu_link",
  use_odometry = true,
  note = "contains { literal }",
}
TRAJECTORY_BUILDER_2D.use_imu_data = true
return options
"""
                },
            )
            r_good = scan_workspace(good)
            self.assertEqual(r_good.error_count, 0)
            self.assertEqual(r_good.warn_count, 0)

    def test_nav2_jazzy_vs_humble_rules(self) -> None:
        nav2_yaml = """amcl:
  ros__parameters:
    base_frame_id: base_footprint
controller_server:
  ros__parameters:
    controller_frequency: 20.0
local_costmap:
  local_costmap:
    ros__parameters:
      robot_base_frame: base_footprint
      robot_radius: 0.14
      inflation_layer:
        inflation_radius: 0.32
"""
        with tempfile.TemporaryDirectory() as tmp:
            ws = _write_ws(Path(tmp), {"nav2.yaml": nav2_yaml})
            r_jazzy = scan_workspace(ws, distro="jazzy")
            self.assertIn("NAV2-STAMPED-CMD-VEL", _rule_ids(r_jazzy))

            r_humble = scan_workspace(ws, distro="humble")
            self.assertNotIn("NAV2-STAMPED-CMD-VEL", _rule_ids(r_humble))
            self.assertEqual(r_humble.error_count, 0)

            bad = _write_ws(
                Path(tmp) / "bad",
                {
                    "nav2_jazzy.yaml": """amcl:
  ros__parameters:
    base_frame_id: base_footprint
bt_navigator:
  ros__parameters:
    robot_base_frame: base_link
controller_server:
  ros__parameters:
    enable_stamped_cmd_vel: true
velocity_smoother:
  ros__parameters:
    enable_stamped_cmd_vel: false
local_costmap:
  local_costmap:
    ros__parameters:
      robot_base_frame: base_link
      robot_radius: 0.02
      inflation_layer:
        inflation_radius: 0.01
global_costmap:
  global_costmap:
    ros__parameters:
      robot_base_frame: base_link
      robot_radius: 1.5
"""
                },
            )
            r_bad = scan_workspace(bad, distro="jazzy")
            rids = _rule_ids(r_bad)
            self.assertIn("NAV2-STAMPED-CMD-VEL", rids)
            self.assertIn("NAV2-MIXED-FRAME", rids)
            self.assertIn("NAV2-ROBOT-RADIUS", rids)
            self.assertIn("NAV2-INFLATION-VS-RADIUS", rids)

    def test_launch_ast_dup_rsp_mutex_branch_set_args_and_sim_time(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bad = _write_ws(
                Path(tmp) / "bad",
                {
                    "bad.launch.py": """from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher'),
        Node(package='robot_state_publisher', executable='robot_state_publisher'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource('a.launch.py'),
            launch_arguments={'use_sim_time', 'true'},
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource('b.launch.py'),
            launch_arguments={'foo': 'bar'},
        ),
    ])
"""
                },
            )
            r_bad = scan_workspace(bad)
            rids = _rule_ids(r_bad)
            self.assertIn("LAUNCH-DUP-RSP", rids)
            self.assertIn("LAUNCH-ARGS-SET", rids)
            self.assertIn("LAUNCH-USE-SIM-TIME", rids)
            set_findings = [f for f in r_bad.findings if f.rule_id == "LAUNCH-ARGS-SET"]
            self.assertEqual(len(set_findings), 2)

            # Mutually exclusive if/else branches must NOT false-positive
            good_mutex = _write_ws(
                Path(tmp) / "mutex",
                {
                    "bringup.launch.py": """from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def build(mode):
    use_sim_time = LaunchConfiguration('use_sim_time')
    if mode == 'mock':
        return [Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'use_sim_time': use_sim_time}])]
    else:
        return [Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'use_sim_time': use_sim_time}])]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('use_sim_time', default_value='true')])
"""
                },
            )
            r_mutex = scan_workspace(good_mutex)
            self.assertNotIn("LAUNCH-DUP-RSP", _rule_ids(r_mutex))
            self.assertEqual(r_mutex.error_count, 0)
            self.assertEqual(r_mutex.warn_count, 0)

    def test_launch_syntax_error_reported(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _write_ws(Path(tmp), {"broken.launch.py": "def generate_launch_description(:\n"})
            r = scan_workspace(ws)
            self.assertIn("LAUNCH-SYNTAX-ERROR", _rule_ids(r))


class TestVisualizationFixturesAndCli(unittest.TestCase):
    def test_buggy_and_clean_fixture_contracts(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            buggy_dir = write_buggy_fixture(Path(tmp) / "buggy")
            clean_dir = write_clean_fixture(Path(tmp) / "clean")

            buggy = scan_workspace(buggy_dir, distro="jazzy")
            clean = scan_workspace(clean_dir, distro="jazzy")

            self.assertFalse(buggy.passed)
            self.assertTrue(clean.passed)
            self.assertEqual(clean.error_count, 0)
            self.assertEqual(clean.warn_count, 0)

            bug_refs = {f.bug_ref for f in buggy.findings if f.bug_ref}
            self.assertEqual(bug_refs, {"Bug #1", "Bug #2", "Bug #3", "Bug #4", "Bug #5", "Bug #6"})

            expected_rules = {
                "LAUNCH-DUP-RSP",
                "LAUNCH-ARGS-SET",
                "LAUNCH-USE-SIM-TIME",
                "URDF-KDL-ROOT-INERTIA",
                "URDF-INERTIAL",
                "URDF-JOINT-REF",
                "TF-CYCLE",
                "TF-ORPHAN",
                "WHEEL-SEP-MISMATCH",
                "GZ-DUP-TOPIC",
                "GZ-TYPE-CASE",
                "GZ-WORLD-EMPTY",
                "GZ-MISSING-IMU",
                "CARTO-ODOM-FALSE",
                "CARTO-IMU-FALSE",
                "CARTO-LUA-SYNTAX",
                "NAV2-STAMPED-CMD-VEL",
                "NAV2-MIXED-FRAME",
                "NAV2-ROBOT-RADIUS",
            }
            self.assertTrue(expected_rules.issubset(_rule_ids(buggy)))

    def test_svg_xml_validity_zero_cdn_and_xss_safety(self) -> None:
        xss_name = '<script>alert("xss")</script>'
        graph = TFGraph(
            links=["root_link", xss_name, "orphan_<img src=x onerror=alert(1)>", "cyc_a", "cyc_b"],
            edges=[
                TFEdge("root_link", xss_name, 'j"&<1>', "fixed", (0.1, 0.2, 0.3), "a.urdf", 1),
                TFEdge("cyc_a", "cyc_b", "c1", "fixed", None, "a.urdf", 2),
                TFEdge("cyc_b", "cyc_a", "c2", "fixed", None, "a.urdf", 3),
            ],
            roots=["root_link"],
            cycles=[["cyc_a", "cyc_b", "cyc_a"]],
            orphans=["orphan_<img src=x onerror=alert(1)>"],
            primary_root="root_link",
            link_has_inertial={"root_link": False, xss_name: True},
            error_links={"cyc_a", "cyc_b"},
        )
        svg = render_tf_tree_svg(graph, title='Tree <script>alert(1)</script>')
        # Must parse as strict XML
        root = ET.fromstring(svg)
        self.assertTrue(root.tag.endswith("svg"))
        # No unescaped XSS payloads
        self.assertNotIn("<script>", svg)
        self.assertNotIn("<img ", svg)
        self.assertIn("&lt;script&gt;", svg)

        with tempfile.TemporaryDirectory() as tmp:
            buggy_dir = write_buggy_fixture(Path(tmp) / "buggy")
            clean_dir = write_clean_fixture(Path(tmp) / "clean")
            buggy = scan_workspace(buggy_dir)
            clean = scan_workspace(clean_dir)

            bar_svg = render_severity_bar_svg(buggy)
            ET.fromstring(bar_svg)
            ET.fromstring(render_tf_tree_svg(buggy.tf_graph))
            ET.fromstring(render_tf_tree_svg(clean.tf_graph))

            html_doc = render_html_report(buggy, comparison_report=clean, title=xss_name)
            self.assertNotIn('<script>alert("xss")</script>', html_doc)
            self.assertIn("&lt;script&gt;alert(&quot;xss&quot;)&lt;/script&gt;", html_doc)
            # Zero-CDN checks (no external scripts, links, images, @import, or css url(http...))
            self.assertIsNone(re.search(r"<script[^>]+src=", html_doc, re.IGNORECASE))
            self.assertIsNone(re.search(r"<link[^>]+href=", html_doc, re.IGNORECASE))
            self.assertIsNone(re.search(r"<img[^>]+src=", html_doc, re.IGNORECASE))
            self.assertIsNone(re.search(r"@import\s+", html_doc, re.IGNORECASE))
            self.assertIsNone(re.search(r"url\(\s*['\"]?https?:", html_doc, re.IGNORECASE))
            self.assertIsNone(re.search(r"https?://(?!www\.w3\.org/)", html_doc, re.IGNORECASE))

    def test_cli_scan_and_demo_exit_codes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            buggy_dir = write_buggy_fixture(tmp_path / "buggy")
            clean_dir = write_clean_fixture(tmp_path / "clean")
            out_scan = tmp_path / "out_scan"
            out_demo = tmp_path / "out_demo"

            rc_missing = cli_main(["scan", str(tmp_path / "does_not_exist")])
            self.assertEqual(rc_missing, 2)

            rc_buggy = cli_main(["scan", str(buggy_dir), "--distro", "jazzy", "--out", str(out_scan)])
            self.assertEqual(rc_buggy, 1)
            self.assertTrue((out_scan / "report.html").is_file())
            self.assertTrue((out_scan / "tf_tree.svg").is_file())
            self.assertTrue((out_scan / "report.json").is_file())
            ET.fromstring((out_scan / "tf_tree.svg").read_text(encoding="utf-8"))

            rc_clean = cli_main(["scan", str(clean_dir), "--distro", "jazzy"])
            self.assertEqual(rc_clean, 0)

            rc_demo = cli_main(["demo", "--out", str(out_demo)])
            self.assertEqual(rc_demo, 0)
            self.assertTrue((out_demo / "report.html").is_file())
            self.assertTrue((out_demo / "buggy_tf_tree.svg").is_file())
            self.assertTrue((out_demo / "clean_tf_tree.svg").is_file())
            summary = json.loads((out_demo / "demo_summary.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["buggy_fixture"]["exit_code"], 1)
            self.assertEqual(summary["clean_fixture"]["exit_code"], 0)
            self.assertEqual(summary["clean_fixture"]["errors"], 0)


if __name__ == "__main__":
    unittest.main()
