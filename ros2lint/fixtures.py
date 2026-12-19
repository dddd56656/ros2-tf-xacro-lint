"""Built-in buggy course-pattern fixture and clean patrol_bot-style fixture."""

from __future__ import annotations

from pathlib import Path

BUGGY_URDF = """<?xml version="1.0"?>
<robot name="buggy_bot">
  <!-- Bug #2: KDL root-link inertia trap (base_link has <inertial> and is root!) -->
  <link name="base_link">
    <visual>
      <geometry><box size="0.20 0.14 0.08"/></geometry>
    </visual>
    <inertial>
      <mass value="1.2"/>
      <inertia ixx="0.01" ixy="0.0" ixz="0.0" iyy="0.01" iyz="0.0" izz="0.02"/>
    </inertial>
  </link>

  <!-- Bug #2: missing <inertial> despite <visual> -->
  <link name="laser_link">
    <visual>
      <geometry><cylinder radius="0.03" length="0.02"/></geometry>
    </visual>
  </link>
  <joint name="laser_joint" type="fixed">
    <origin xyz="0.0 0.0 0.10" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="laser_link"/>
  </joint>

  <!-- Bug #2: negative mass and zero diagonal inertia -->
  <link name="bad_mass_link">
    <visual>
      <geometry><box size="0.04 0.04 0.04"/></geometry>
    </visual>
    <inertial>
      <mass value="-0.5"/>
      <inertia ixx="0.0" ixy="0.0" ixz="0.0" iyy="1e-4" iyz="0.0" izz="1e-4"/>
    </inertial>
  </link>
  <joint name="bad_mass_joint" type="fixed">
    <origin xyz="0.05 0.0 0.05" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="bad_mass_link"/>
  </joint>

  <!-- Bug #2: broken child link reference -->
  <joint name="broken_joint" type="fixed">
    <origin xyz="0.1 0.0 0.0" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="ghost_link"/>
  </joint>

  <!-- Bug #5: wheel joints imply wheel_separation = 0.16 m, conflicting with DiffDrive (0.24) & YAML (0.1078) -->
  <link name="left_wheel_link">
    <inertial>
      <mass value="0.05"/>
      <inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/>
    </inertial>
  </link>
  <joint name="left_wheel_joint" type="continuous">
    <origin xyz="0.0 0.08 0.0" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="left_wheel_link"/>
  </joint>

  <link name="right_wheel_link">
    <inertial>
      <mass value="0.05"/>
      <inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="1e-5"/>
    </inertial>
  </link>
  <joint name="right_wheel_joint" type="continuous">
    <origin xyz="0.0 -0.08 0.0" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="right_wheel_link"/>
  </joint>

  <!-- Bug #2: TF cycle (arm_a -> arm_b -> arm_a) -->
  <link name="arm_a"/>
  <link name="arm_b"/>
  <joint name="arm_a_to_b" type="fixed">
    <parent link="arm_a"/>
    <child link="arm_b"/>
  </joint>
  <joint name="arm_b_to_a" type="fixed">
    <parent link="arm_b"/>
    <child link="arm_a"/>
  </joint>

  <!-- Bug #2: orphan link disconnected from TF tree -->
  <link name="detached_sonar_link"/>

  <gazebo>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <wheel_separation>0.24</wheel_separation>
      <wheel_radius>0.035</wheel_radius>
    </plugin>
  </gazebo>
</robot>
"""

BUGGY_BRIDGE_YAML = """---
# Bug #4: duplicate /clock, casing error (clock vs Clock), hardcoded /world/empty/, missing /imu
- ros_topic_name: "/clock"
  gz_topic_name: "/clock"
  ros_type_name: "rosgraph_msgs/msg/clock"
  gz_type_name: "gz.msgs.clock"
  direction: GZ_TO_ROS

- ros_topic_name: "/clock"
  gz_topic_name: "/clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS

- ros_topic_name: "/odom"
  gz_topic_name: "/world/empty/model/buggy_bot/odometry"
  ros_type_name: "nav_msgs/msg/Odometry"
  gz_type_name: "gz.msgs.Odometry"
  direction: GZ_TO_ROS

- ros_topic_name: "/scan"
  gz_topic_name: "/lidar"
  ros_type_name: "sensor_msgs/msg/LaserScan"
  gz_type_name: "gz.msgs.LaserScan"
  direction: GZ_TO_ROS
"""

BUGGY_CARTOGRAPHER_LUA = """-- Bug #3: filename claims with_odom, odom_frame configured, yet use_odometry = false!
-- Also missing closing brace & return options.
options = {
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "odom",
  odom_frame = "odom",
  use_odometry = false,
  num_laser_scans = 1,

TRAJECTORY_BUILDER_2D.use_imu_data = false
"""

BUGGY_NAV2_YAML = """# Bug #6: Jazzy omits enable_stamped_cmd_vel, mixes base_footprint/base_link, bad robot_radius
amcl:
  ros__parameters:
    base_frame_id: "base_footprint"
    global_frame_id: "map"
    odom_frame_id: "odom"

bt_navigator:
  ros__parameters:
    global_frame: map
    robot_base_frame: base_link

controller_server:
  ros__parameters:
    controller_frequency: 20.0

local_costmap:
  local_costmap:
    ros__parameters:
      robot_base_frame: base_link
      robot_radius: 0.01
      inflation_layer:
        inflation_radius: 0.30

global_costmap:
  global_costmap:
    ros__parameters:
      robot_base_frame: base_footprint
      robot_radius: 2.5
      inflation_layer:
        inflation_radius: 0.30
"""

BUGGY_PROFILE_YAML = """profile_name: buggy_profile
robot:
  name: buggy_bot
  wheel_separation: 0.1078
  wheel_radius: 0.03425
"""

BUGGY_LAUNCH_PY = """\"\"\"Bug #1: duplicate robot_state_publisher (forgot joint_state_publisher!) + set bug + missing use_sim_time.\"\"\"
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    jonit_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
    )

    included = IncludeLaunchDescription(
        PythonLaunchDescriptionSource('child.launch.py'),
        launch_arguments={'use_sim_time', 'true'},
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        robot_state_pub,
        jonit_state_pub,
        rviz_node,
        included,
    ])
"""

CLEAN_URDF = """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="patrol_bot">
  <xacro:property name="wheel_joint_y" value="0.0539"/>
  <xacro:property name="wheel_separation" value="${wheel_joint_y * 2.0}"/>
  <xacro:property name="wheel_radius" value="0.03425"/>

  <link name="base_footprint"/>

  <joint name="base_joint" type="fixed">
    <origin xyz="0 0 0.05325" rpy="0 0 0"/>
    <parent link="base_footprint"/>
    <child link="base_link"/>
  </joint>

  <link name="base_link">
    <visual>
      <origin xyz="0.012 0 0.012" rpy="0 0 0"/>
      <geometry><box size="0.145 0.088 0.070"/></geometry>
    </visual>
    <inertial>
      <origin xyz="-0.004 -0.0006 0.0038" rpy="0 0 0"/>
      <mass value="0.85"/>
      <inertia ixx="8.95e-4" ixy="0.0" ixz="0.0" iyy="1.84e-3" iyz="0.0" izz="2.04e-3"/>
    </inertial>
  </link>

  <link name="left_wheel_link">
    <visual>
      <geometry><cylinder radius="${wheel_radius}" length="0.025"/></geometry>
    </visual>
    <inertial>
      <mass value="0.047"/>
      <inertia ixx="1.62e-5" ixy="0.0" ixz="0.0" iyy="2.76e-5" iyz="0.0" izz="1.62e-5"/>
    </inertial>
  </link>
  <joint name="left_wheel_joint" type="continuous">
    <origin xyz="0.018413 ${wheel_joint_y} -0.019" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="left_wheel_link"/>
  </joint>

  <link name="right_wheel_link">
    <visual>
      <geometry><cylinder radius="${wheel_radius}" length="0.025"/></geometry>
    </visual>
    <inertial>
      <mass value="0.047"/>
      <inertia ixx="1.62e-5" ixy="0.0" ixz="0.0" iyy="2.76e-5" iyz="0.0" izz="1.62e-5"/>
    </inertial>
  </link>
  <joint name="right_wheel_joint" type="continuous">
    <origin xyz="0.018413 ${-wheel_joint_y} -0.019" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="right_wheel_link"/>
  </joint>

  <link name="caster_link">
    <visual>
      <geometry><sphere radius="0.010"/></geometry>
    </visual>
    <inertial>
      <mass value="0.030"/>
      <inertia ixx="1.2e-6" ixy="0.0" ixz="0.0" iyy="1.2e-6" iyz="0.0" izz="1.2e-6"/>
    </inertial>
  </link>
  <joint name="caster_joint" type="fixed">
    <origin xyz="-0.050 0.0 -0.04325" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="caster_link"/>
  </joint>

  <link name="laser_link">
    <visual>
      <geometry><cylinder radius="0.031" length="0.022"/></geometry>
    </visual>
    <inertial>
      <mass value="0.065"/>
      <inertia ixx="2.04e-5" ixy="0.0" ixz="0.0" iyy="3.07e-5" iyz="0.0" izz="4.97e-5"/>
    </inertial>
  </link>
  <joint name="laser_joint" type="fixed">
    <origin xyz="-0.0094 -0.0008 0.099" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="laser_link"/>
  </joint>

  <link name="imu_link">
    <visual>
      <geometry><box size="0.020 0.020 0.008"/></geometry>
    </visual>
    <inertial>
      <mass value="0.010"/>
      <inertia ixx="1.0e-6" ixy="0.0" ixz="0.0" iyy="1.0e-6" iyz="0.0" izz="1.0e-6"/>
    </inertial>
  </link>
  <joint name="imu_joint" type="fixed">
    <origin xyz="0.0 0.0 0.020" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="imu_link"/>
  </joint>

  <link name="camera_link">
    <visual>
      <geometry><box size="0.025 0.048 0.028"/></geometry>
    </visual>
    <inertial>
      <mass value="0.015"/>
      <inertia ixx="2.0e-6" ixy="0.0" ixz="0.0" iyy="2.0e-6" iyz="0.0" izz="2.0e-6"/>
    </inertial>
  </link>
  <joint name="camera_joint" type="fixed">
    <origin xyz="0.1095 0.0 0.0242" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="camera_link"/>
  </joint>

  <link name="camera_optical_frame"/>
  <joint name="camera_optical_joint" type="fixed">
    <origin xyz="0 0 0" rpy="-1.5707963 0 -1.5707963"/>
    <parent link="camera_link"/>
    <child link="camera_optical_frame"/>
  </joint>

  <gazebo>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <wheel_separation>${wheel_separation}</wheel_separation>
      <wheel_radius>${wheel_radius}</wheel_radius>
    </plugin>
  </gazebo>
</robot>
"""

CLEAN_BRIDGE_YAML = """---
- ros_topic_name: "/clock"
  gz_topic_name: "/clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS

- ros_topic_name: "/cmd_vel"
  gz_topic_name: "/cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ

- ros_topic_name: "/odom"
  gz_topic_name: "/model/${ROBOT_NAME}/odometry"
  ros_type_name: "nav_msgs/msg/Odometry"
  gz_type_name: "gz.msgs.Odometry"
  direction: GZ_TO_ROS

- ros_topic_name: "/scan"
  gz_topic_name: "/lidar"
  ros_type_name: "sensor_msgs/msg/LaserScan"
  gz_type_name: "gz.msgs.LaserScan"
  direction: GZ_TO_ROS

- ros_topic_name: "/imu"
  gz_topic_name: "/imu"
  ros_type_name: "sensor_msgs/msg/Imu"
  gz_type_name: "gz.msgs.IMU"
  direction: GZ_TO_ROS
"""

CLEAN_CARTOGRAPHER_LUA = """include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  use_odometry = true,
  num_laser_scans = 1,
}

TRAJECTORY_BUILDER_2D.use_imu_data = true

return options
"""

CLEAN_NAV2_YAML = """amcl:
  ros__parameters:
    base_frame_id: "base_footprint"
    global_frame_id: "map"
    odom_frame_id: "odom"

bt_navigator:
  ros__parameters:
    global_frame: map
    robot_base_frame: base_footprint

controller_server:
  ros__parameters:
    controller_frequency: 20.0
    enable_stamped_cmd_vel: false

local_costmap:
  local_costmap:
    ros__parameters:
      robot_base_frame: base_footprint
      robot_radius: 0.14
      inflation_layer:
        inflation_radius: 0.32

global_costmap:
  global_costmap:
    ros__parameters:
      robot_base_frame: base_footprint
      robot_radius: 0.14
      inflation_layer:
        inflation_radius: 0.32

behavior_server:
  ros__parameters:
    robot_base_frame: base_footprint
    enable_stamped_cmd_vel: false

velocity_smoother:
  ros__parameters:
    enable_stamped_cmd_vel: false

collision_monitor:
  ros__parameters:
    base_frame_id: "base_footprint"
    enable_stamped_cmd_vel: false
"""

CLEAN_PROFILE_YAML = """profile_name: sim_gazebo
robot:
  name: patrol_bot
  base_frame: base_footprint
  robot_radius: 0.14
  wheel_separation: 0.1078
  wheel_radius: 0.03425
"""

CLEAN_LAUNCH_PY = """\"\"\"Clean patrol_bot-style display launch.\"\"\"
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_gui = LaunchConfiguration('gui')
    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        condition=UnlessCondition(use_gui),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=IfCondition(use_gui),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        robot_state_publisher_node,
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
    ])
"""


def _write_files(base: Path, files: dict[str, str]) -> Path:
    base.mkdir(parents=True, exist_ok=True)
    for rel, content in files.items():
        dst = base / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_text(content, encoding="utf-8")
    return base


def write_buggy_fixture(target_dir: str | Path) -> Path:
    """Materialize the buggy course-pattern ROS 2 workspace fixture."""
    return _write_files(
        Path(target_dir),
        {
            "urdf/buggy_bot.urdf": BUGGY_URDF,
            "config/ros_gz_bridge_buggy.yaml": BUGGY_BRIDGE_YAML,
            "config/robot_profile_buggy.yaml": BUGGY_PROFILE_YAML,
            "cartographer/with_odom_2d.lua": BUGGY_CARTOGRAPHER_LUA,
            "nav2/nav2_jazzy_buggy.yaml": BUGGY_NAV2_YAML,
            "launch/robot_buggy.launch.py": BUGGY_LAUNCH_PY,
        },
    )


def write_clean_fixture(target_dir: str | Path) -> Path:
    """Materialize the clean patrol_bot-style ROS 2 workspace fixture (0 errors, 0 warnings)."""
    return _write_files(
        Path(target_dir),
        {
            "urdf/patrol_bot.urdf.xacro": CLEAN_URDF,
            "config/ros_gz_bridge_patrol.yaml": CLEAN_BRIDGE_YAML,
            "config/sim_gazebo.yaml": CLEAN_PROFILE_YAML,
            "cartographer/patrol_2d.lua": CLEAN_CARTOGRAPHER_LUA,
            "nav2/nav2_jazzy.yaml": CLEAN_NAV2_YAML,
            "launch/display.launch.py": CLEAN_LAUNCH_PY,
        },
    )
