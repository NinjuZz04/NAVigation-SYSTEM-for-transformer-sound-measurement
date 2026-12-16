from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    camera_topic = LaunchConfiguration('camera_topic')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    marker_size = LaunchConfiguration('marker_size')
    camera_forward_offset = LaunchConfiguration('camera_forward_offset')
    camera_left_offset = LaunchConfiguration('camera_left_offset')
    camera_yaw_offset = LaunchConfiguration('camera_yaw_offset')
    camera_pitch_deg = LaunchConfiguration('camera_pitch_deg')

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_topic',
            default_value='/webcam/image/compressed',
            description='Compressed camera image topic.',
        ),
        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='/cmd_vel',
            description='Robot velocity command topic.',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/odom',
            description='Wheel odometry topic.',
        ),
        DeclareLaunchArgument(
            'marker_size',
            default_value='0.03',
            description='Printed ArUco marker side length in meters.',
        ),
        DeclareLaunchArgument(
            'camera_forward_offset',
            default_value='0.0',
            description='Camera forward offset from the robot base in meters.',
        ),
        DeclareLaunchArgument(
            'camera_left_offset',
            default_value='0.0',
            description='Camera left offset from the robot base in meters.',
        ),
        DeclareLaunchArgument(
            'camera_yaw_offset',
            default_value='0.0',
            description='Camera yaw offset from the robot base in radians.',
        ),
        DeclareLaunchArgument(
            'camera_pitch_deg',
            default_value='25.0',
            description='Camera downward pitch in degrees.',
        ),
        DeclareLaunchArgument(
            'open_dashboard',
            default_value='false',
            description='Open the ROS LIVE dashboard in a browser.',
        ),
        DeclareLaunchArgument(
            'rosbridge_url',
            default_value='ws://localhost:9090',
            description='ROS bridge WebSocket URL used by the dashboard.',
        ),
        Node(
            package='hitachi_navigation',
            executable='yellow_line_detector',
            name='yellow_line_detector',
            output='screen',
            parameters=[{'camera_topic': camera_topic}],
        ),
        Node(
            package='hitachi_navigation',
            executable='aruco_detector',
            name='aruco_detector',
            output='screen',
            parameters=[
                {
                    'camera_topic': camera_topic,
                    'marker_size': marker_size,
                }
            ],
        ),
        Node(
            package='hitachi_navigation',
            executable='robot_localizer',
            name='robot_localizer',
            output='screen',
            parameters=[
                {
                    'odom_topic': odom_topic,
                    'camera_forward_offset': camera_forward_offset,
                    'camera_left_offset': camera_left_offset,
                    'camera_yaw_offset': camera_yaw_offset,
                    'camera_pitch_deg': camera_pitch_deg,
                }
            ],
        ),
        Node(
            package='hitachi_navigation',
            executable='line_follower_test',
            name='line_follower',
            output='screen',
            parameters=[{'cmd_vel_topic': cmd_vel_topic}],
        ),
        Node(
            package='hitachi_navigation',
            executable='open_dashboard',
            name='navigation_dashboard',
            output='screen',
            arguments=[
                '--rosbridge',
                LaunchConfiguration('rosbridge_url'),
                '--cmd-vel-topic',
                cmd_vel_topic,
                '--odom-topic',
                odom_topic,
            ],
            condition=IfCondition(LaunchConfiguration('open_dashboard')),
        ),
    ])
