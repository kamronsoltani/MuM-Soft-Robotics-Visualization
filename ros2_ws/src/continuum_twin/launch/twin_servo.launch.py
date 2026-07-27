from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    robot_length = LaunchConfiguration('robot_length_m')
    robot_radius = LaunchConfiguration('robot_radius_m')
    segment_mesh_scale = LaunchConfiguration('segment_mesh_scale')
    enable_servo_keyboard = LaunchConfiguration('enable_servo_keyboard')
    rviz_config = PathJoinSubstitution([
        FindPackageShare('continuum_twin'),
        'config',
        'continuum_twin.rviz',
    ])

    return LaunchDescription([
        DeclareLaunchArgument('robot_length_m', default_value='0.1905'),
        DeclareLaunchArgument('visual_length_scale', default_value='0.5'),
        DeclareLaunchArgument('robot_radius_m', default_value='0.012'),
        DeclareLaunchArgument('use_bent_segment_meshes', default_value='false'),
        DeclareLaunchArgument(
            'segment_mesh_uri_template',
            default_value='package://continuum_twin/meshes/segment_{index}.stl',
        ),
        DeclareLaunchArgument('segment_mesh_scale', default_value='1.0'),
        DeclareLaunchArgument('show_primitive_segments', default_value='true'),
        # Keyboard teleop needs its own TTY; run separately:
        #   ros2 run continuum_twin servo_keyboard
        DeclareLaunchArgument('enable_servo_keyboard', default_value='false'),
        Node(
            package='continuum_twin',
            executable='twin_node',
            name='continuum_twin_node',
            output='screen',
            parameters=[{
                'robot_length_m': robot_length,
                'visual_length_scale': LaunchConfiguration('visual_length_scale'),
                'robot_radius_m': robot_radius,
                'imu_topic_prefix': '/teensy_hub/imu_data_',
                'rotation_topic_prefix': '/teensy_hub/imu_rotation_data_',
                'use_hardware_fusion': True,
                'tip_imu_index': 3,
                'num_visual_segments': 10,
                'arc_samples': 120,
                'publish_rate_hz': 30.0,
                'calibration_duration_sec': 3.0,
                'stationary_gyro_thresh_mdps': 120.0,
                'use_bent_segment_meshes': LaunchConfiguration('use_bent_segment_meshes'),
                'segment_mesh_uri_template': LaunchConfiguration('segment_mesh_uri_template'),
                'segment_mesh_scale': segment_mesh_scale,
                'segment_mesh_nominal_length_m': 0.0,
                'show_primitive_segments': LaunchConfiguration('show_primitive_segments'),
                'cad_mesh_uri': '',
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
        Node(
            package='continuum_twin',
            executable='servo_keyboard',
            name='servo_keyboard',
            output='screen',
            condition=IfCondition(enable_servo_keyboard),
        ),
    ])
