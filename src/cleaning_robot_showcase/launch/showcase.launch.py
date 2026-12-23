"""One-command showcase: Gazebo apartment with dirt, SLAM + Nav2, and a fully autonomous run:
the robot greets with the PiPER arm, maps the apartment by itself (frontier exploration), finds the
tables with its ZED depth camera, wipes every reachable part of each table top, cleans the whole
floor (lanes + along the walls) and returns home. Everything is planned from what it sees.

    ros2 launch cleaning_robot_showcase showcase.launch.py
    ros2 launch cleaning_robot_showcase showcase.launch.py auto_start:=false     # start cleaning later:
    ros2 run cleaning_robot_showcase coverage_cleaner --ros-args -p use_sim_time:=true
    ros2 launch cleaning_robot_showcase showcase.launch.py order:="[explore, tables]"         # skip the floor
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _world(pkg):
    """The world file; with CLEANBOT_RENDER_ENGINE=ogre a copy using the older Ogre 1 renderer for the
    sensors (WSL's GPU driver crashes Ogre 2 with 'GL3PlusTextureGpu::copyTo' UnimplementedException)."""
    path = os.path.join(pkg, "worlds", "showcase_apartment.world")
    engine = os.environ.get("CLEANBOT_RENDER_ENGINE", "")
    if not engine:
        return path
    out = os.path.join(tempfile.gettempdir(), f"showcase_apartment_{engine}.world")
    with open(path) as f, open(out, "w") as g:
        g.write(f.read().replace("<render_engine>ogre2</render_engine>", f"<render_engine>{engine}</render_engine>"))
    return out


def _setup(context):
    pkg = get_package_share_directory("cleaning_robot_showcase")
    bringup = get_package_share_directory("cleaning_robot_bringup")
    sim = {"use_sim_time": True}
    head = {"head_x_min": 0.0, "head_x_max": 0.35, "head_half_width": 0.25}

    system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "full_system.launch.py")),
        launch_arguments={
            "world_file": _world(pkg),
            "slam": "true",                 # SLAM Toolbox builds the map while the robot explores
            "localization": "false",
            "explore": "false",
            "nav_params": os.path.join(pkg, "config", "nav2_params_sim.yaml"),
            "slam_params": os.path.join(pkg, "config", "slam_params_sim.yaml"),
            "rviz_config": os.path.join(pkg, "rviz", "showcase.rviz"),
            "use_rviz": LaunchConfiguration("rviz").perform(context),
        }.items())

    tracker = Node(package="cleaning_robot_showcase", executable="coverage_tracker", output="screen",
                   parameters=[sim, head, {"robot_radius": 0.45}])
    # ZED depth camera (zed_camera.xacro) -> ROS, and the table finder
    zed = Node(package="ros_gz_bridge", executable="parameter_bridge", name="zed_bridge", output="screen",
               arguments=["/zed/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked",
                          "/zed/image@sensor_msgs/msg/Image[ignition.msgs.Image"], parameters=[sim])
    surfaces = Node(package="cleaning_robot_showcase", executable="surface_detector", output="screen", parameters=[sim])
    dirt = Node(package="cleaning_robot_showcase", executable="dirt_manager", output="screen",
                parameters=[os.path.join(pkg, "config", "dirt_spots.yaml"), sim, head, {"world_name": "default"}])
    # Lift + PiPER + gripper run under ign_ros2_control inside Gazebo (arm_sim_control.xacro)
    spawners = [Node(package="controller_manager", executable="spawner", output="screen",
                     arguments=[name, "--controller-manager", "/controller_manager",
                                "--controller-manager-timeout", "60"])
                for name in ("joint_state_broadcaster", "arm_controller", "gripper_controller")]
    order = [v.strip() for v in LaunchConfiguration("order").perform(context).strip("[]").split(",") if v.strip()]
    actions = [system, TimerAction(period=8.0, actions=spawners),
               TimerAction(period=12.0, actions=[tracker, dirt, zed, surfaces])]
    if LaunchConfiguration("auto_start").perform(context).lower() == "true":
        cleaner = Node(package="cleaning_robot_showcase", executable="coverage_cleaner", output="screen",
                       parameters=[sim, {"order": order,
                                         "explorer": LaunchConfiguration("explorer").perform(context)}])
        actions.append(TimerAction(period=25.0, actions=[cleaner]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("auto_start", default_value="true", description="start the cleaning run automatically"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("explorer", default_value="explore_lite",
                              description="explore_lite (the repo's m-explore-ros2) or builtin"),
        DeclareLaunchArgument("order", default_value="[hello, explore, tables, floor, home]",
                              description="mission steps: hello, explore, tables, floor, home"),
        OpaqueFunction(function=_setup),
    ])
