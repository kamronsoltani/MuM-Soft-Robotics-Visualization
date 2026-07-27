from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    rviz_config = PathJoinSubstitution([
        FindPackageShare('continuum_twin'),
        'config',
        'continuum_twin.rviz',
    ])
    jacobian_default = str(Path.home() / 'continuum_calibration' / 'servo_jacobian.json')

    return LaunchDescription([
        DeclareLaunchArgument('robot_length_m', default_value='0.1905'),
        DeclareLaunchArgument('visual_length_scale', default_value='0.5'),
        DeclareLaunchArgument('enable_rviz', default_value='true'),
        DeclareLaunchArgument('enable_damping', default_value='false'),
        DeclareLaunchArgument('jacobian_file', default_value=jacobian_default),
        # control_mode: tilt_damp (safest), tilt_pd (hold + damp), full
        DeclareLaunchArgument('control_mode', default_value='tilt_pd'),
        DeclareLaunchArgument('kp_tilt', default_value='6.0'),
        DeclareLaunchArgument('kd_tilt', default_value='2.5'),
        DeclareLaunchArgument('max_correction_du_us', default_value='30.0'),
        DeclareLaunchArgument('gain_ramp_sec', default_value='2.0'),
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
            executable='servo_kinematics',
            name='servo_kinematics',
            output='screen',
            parameters=[{
                'jacobian_file': LaunchConfiguration('jacobian_file'),
            }],
        ),
        Node(
            package='continuum_twin',
            executable='damping_controller',
            name='damping_controller',
            output='screen',
            parameters=[{
                'jacobian_file': LaunchConfiguration('jacobian_file'),
                'enabled': LaunchConfiguration('enable_damping'),
                'control_mode': LaunchConfiguration('control_mode'),
                'kp_tilt': LaunchConfiguration('kp_tilt'),
                'kd_tilt': LaunchConfiguration('kd_tilt'),
                'max_correction_du_us': LaunchConfiguration('max_correction_du_us'),
                'gain_ramp_sec': LaunchConfiguration('gain_ramp_sec'),
            }],
        ),
        Node(
            package='continuum_twin',
            executable='tip_goal_controller',
            name='tip_goal_controller',
            output='screen',
            parameters=[{
                'robot_length_m': LaunchConfiguration('robot_length_m'),
                'visual_length_scale': LaunchConfiguration('visual_length_scale'),
                'jacobian_file': LaunchConfiguration('jacobian_file'),
            }],
        ),
        Node(
            package='continuum_twin',
            executable='twin_node',
            name='continuum_twin_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_rviz')),
            parameters=[{
                'robot_length_m': LaunchConfiguration('robot_length_m'),
                'visual_length_scale': LaunchConfiguration('visual_length_scale'),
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
            condition=IfCondition(LaunchConfiguration('enable_rviz')),
        ),
    ])
