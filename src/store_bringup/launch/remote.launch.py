from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_remote(context):
    parameters = {"dry_run": ParameterValue(LaunchConfiguration("dry_run"), value_type=bool)}
    for key, value_type in (
        ("config_dir", str),
        ("velocity", float),
        ("acceleration", float),
        ("z_max_mm", float),
        ("z_min_mm", float),
        ("px_to_mm_scale", float),
        ("max_step_mm", float),
    ):
        value = LaunchConfiguration(key).perform(context)
        if value:
            parameters[key] = value_type(value)
    return [Node(package="store_robot_control", executable="remote_node",
                 parameters=[parameters], output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("config_dir", default_value=""),
        DeclareLaunchArgument("velocity", default_value="60.0"),
        DeclareLaunchArgument("acceleration", default_value="200.0"),
        DeclareLaunchArgument("z_max_mm", default_value="750.0"),
        DeclareLaunchArgument("z_min_mm", default_value="-6.0"),
        DeclareLaunchArgument("px_to_mm_scale", default_value="1.0"),
        DeclareLaunchArgument("max_step_mm", default_value="60.0"),
        OpaqueFunction(function=_launch_remote),
    ])
