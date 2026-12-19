"""Filter plus fault node. Example:

ros2 launch latefuse_ros filter_with_faults.launch.py odom:=/odom fix:=/uwb/pose delay:=0.5 wrong:=0.1
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = {"odom": "/odom", "fix": "/fix", "filter": "rewind+soften+restart",
        "delay": "0.0", "wrong": "0.0", "lost": "0.0"}


def generate_launch_description():
    a = {k: LaunchConfiguration(k) for k in ARGS}
    faults = {k: ParameterValue(a[k], value_type=float) for k in ("delay", "wrong", "lost")}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()] + [
        Node(package="latefuse_ros", executable="fault_node", parameters=[faults],
             remappings=[("fix_in", a["fix"]), ("fix_out", "fix_with_faults")]),
        Node(package="latefuse_ros", executable="filter_node", parameters=[{"filter": a["filter"]}],
             remappings=[("odom", a["odom"]), ("fix", "fix_with_faults")]),
    ])
