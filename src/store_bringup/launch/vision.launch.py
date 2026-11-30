from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _find_docker_compose() -> str:
    here = Path(__file__).resolve()
    for parent in here.parents:
        candidate = parent / 'docker' / 'docker-compose.yaml'
        if candidate.is_file():
            return str(candidate)
    return str(Path.home() / 'store_ws' / 'docker' / 'docker-compose.yaml')


_DOCKER_COMPOSE_PATH = _find_docker_compose()


def generate_launch_description():
    real_realsense_cond = IfCondition(
        PythonExpression([
            "'", LaunchConfiguration('enable_realsense'), "' == 'true' and '",
            LaunchConfiguration('enable_realsense_mock'), "' != 'true'",
        ])
    )
    webcam_node_cond = IfCondition(
        PythonExpression([
            "'", LaunchConfiguration('enable_webcam'), "' == 'true' and '",
            LaunchConfiguration('use_webcam_as_camera'), "' != 'true'",
        ])
    )
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=''),
        DeclareLaunchArgument('vlm_enabled', default_value='true'),
        DeclareLaunchArgument('use_live_robot_pose', default_value='true'),
        DeclareLaunchArgument('enable_webcam', default_value='true'),
        DeclareLaunchArgument('enable_realsense', default_value='true'),
        DeclareLaunchArgument('enable_realsense_mock', default_value='false'),
        DeclareLaunchArgument('use_webcam_as_camera', default_value='false'),
        DeclareLaunchArgument('enable_yolo_docker', default_value='true'),
        ExecuteProcess(
            cmd=['docker', 'compose', '-f', _DOCKER_COMPOSE_PATH, 'up', '-d'],
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_yolo_docker')),
        ),
        Node(
            package='store_vision', executable='perception_node', output='screen',
            parameters=[{
                'config_dir': ParameterValue(LaunchConfiguration('config_dir'), value_type=str),
                'vlm_enabled': ParameterValue(LaunchConfiguration('vlm_enabled'), value_type=bool),
                'use_live_robot_pose': ParameterValue(
                    LaunchConfiguration('use_live_robot_pose'), value_type=bool,
                ),
            }],
        ),
        Node(
            package='store_vision', executable='webcam_node', output='screen',
            condition=webcam_node_cond,
        ),
        Node(
            package='store_vision', executable='realsense_node', output='screen',
            parameters=[{
                'mock_mode': False,
                'webcam_mode': ParameterValue(
                    LaunchConfiguration('use_webcam_as_camera'), value_type=bool,
                ),
            }],
            condition=real_realsense_cond,
        ),
        Node(
            package='store_vision', executable='realsense_node', output='screen',
            parameters=[{'mock_mode': True}],
            condition=IfCondition(LaunchConfiguration('enable_realsense_mock')),
        ),
    ])
