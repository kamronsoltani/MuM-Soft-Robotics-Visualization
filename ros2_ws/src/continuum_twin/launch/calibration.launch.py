from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from pathlib import Path


def generate_launch_description() -> LaunchDescription:
    enable_rviz = LaunchConfiguration('enable_rviz')
    auto_start_log = LaunchConfiguration('auto_start_log')
    rviz_config = PathJoinSubstitution([
        FindPackageShare('continuum_twin'),
        'config',
        'continuum_twin.rviz',
    ])
    jacobian_file = LaunchConfiguration('jacobian_file')

    return LaunchDescription([
        DeclareLaunchArgument('robot_length_m', default_value='0.1905'),
        DeclareLaunchArgument('enable_rviz', default_value='true'),
        DeclareLaunchArgument('auto_start_log', default_value='false'),
        DeclareLaunchArgument('enable_kinematics', default_value='true'),
        DeclareLaunchArgument('enable_damping', default_value='true'),
        DeclareLaunchArgument(
            'jacobian_file',
            default_value=str(Path.home() / 'continuum_calibration' / 'servo_jacobian.json'),
        ),
        Node(
            package='continuum_twin',
            executable='shape_estimator',
            name='shape_estimator',
            output='screen',
            parameters=[{
                'robot_length_m': LaunchConfiguration('robot_length_m'),
            }],
        ),
        Node(
            package='continuum_twin',
            executable='calibration_logger',
            name='calibration_logger',
            output='screen',
            parameters=[{
                'auto_start': auto_start_log,
            }],
        ),
        Node(
            package='continuum_twin',
            executable='servo_kinematics',
            name='servo_kinematics',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_kinematics')),
            parameters=[{
                'jacobian_file': jacobian_file,
            }],
        ),
        Node(
            package='continuum_twin',
            executable='damping_controller',
            name='damping_controller',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_damping')),
            parameters=[{
                'jacobian_file': jacobian_file,
                'enabled': False,
            }],
        ),
        Node(
            package='continuum_twin',
            executable='twin_node',
            name='continuum_twin_node',
            output='screen',
            condition=IfCondition(enable_rviz),
            parameters=[{
                'robot_length_m': LaunchConfiguration('robot_length_m'),
                'visual_length_scale': 0.5,
                'robot_radius_m': 0.012,
                'imu_topic_prefix': '/teensy_hub/imu_data_',
                'rotation_topic_prefix': '/teensy_hub/imu_rotation_data_',
                'use_hardware_fusion': True,
                'tip_imu_index': 3,
                'num_visual_segments': 10,
                'arc_samples': 120,
                'publish_rate_hz': 30.0,
                'calibration_duration_sec': 3.0,
                'show_primitive_segments': True,
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
            condition=IfCondition(enable_rviz),
        ),
    ])
