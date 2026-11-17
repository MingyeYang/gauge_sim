"""Start the plant simulation: Gazebo world + ROS bridge + static TF (+ moving workers).

Examples
  ros2 launch gauge_sim sim.launch.py                  # world with moving workers
  ros2 launch gauge_sim sim.launch.py workers:=false   # world without workers (use for mapping)
  ros2 launch gauge_sim sim.launch.py rviz:=true       # also open RViz2
  ros2 launch gauge_sim sim.launch.py headless:=true   # no Gazebo window (server only)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node


def static_tf(x, y, z, roll, pitch, yaw, parent, child):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                   "--roll", str(roll), "--pitch", str(pitch), "--yaw", str(yaw),
                   "--frame-id", parent, "--child-frame-id", child],
        parameters=[{"use_sim_time": True}],
        output="log",
    )


def generate_launch_description():
    pkg = get_package_share_directory("gauge_sim")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")
    models = os.path.join(pkg, "models")

    workers = LaunchConfiguration("workers")
    rviz = LaunchConfiguration("rviz")
    headless = LaunchConfiguration("headless")

    world_with = os.path.join(pkg, "worlds", "plant.sdf")
    world_without = os.path.join(pkg, "worlds", "plant_no_workers.sdf")

    # "-r" = start running; "-s" = server only (no window)
    gz_args = PythonExpression([
        "'-r ' + ('-s ' if '", headless, "' == 'true' else '') + ('",
        world_with, "' if '", workers, "' == 'true' else '", world_without, "')",
    ])

    return LaunchDescription([
        DeclareLaunchArgument("workers", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("headless", default_value="false"),

        # lets Gazebo find model://robot and model://gauge_assets
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            models + ":" + os.environ.get("GZ_SIM_RESOURCE_PATH", "")),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": gz_args}.items(),
        ),

        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": os.path.join(pkg, "config", "bridge.yaml"),
                         "use_sim_time": True}],
            output="screen",
        ),

        # fixed transforms; must match the sensor poses in models/robot/model.sdf
        static_tf(0.05, 0, 0.14, 0, 0, 0, "base_link", "base_scan"),
        static_tf(0.12, 0, 0.30, 0, 0, 0, "base_link", "camera_link"),
        static_tf(0, 0, 0, -1.5708, 0, -1.5708, "camera_link", "camera_optical_frame"),
        static_tf(0, 0, 0.05, 0, 0, 0, "base_link", "imu_link"),

        Node(
            package="gauge_sim",
            executable="worker_mover.py",
            parameters=[{"layout_file": os.path.join(pkg, "config", "layout.yaml"),
                         "use_sim_time": True}],
            condition=IfCondition(workers),
            output="screen",
        ),

        # ground truth + collision log for the evaluation (see README)
        Node(
            package="gauge_sim",
            executable="eval_interface.py",
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),

        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(pkg, "rviz", "sim.rviz")],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(rviz),
            output="log",
        ),
    ])
