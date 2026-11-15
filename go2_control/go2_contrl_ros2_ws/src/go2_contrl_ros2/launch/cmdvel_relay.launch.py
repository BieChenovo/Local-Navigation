from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('network_interface', default_value='eth10'),
        Node(
            package='go2_contrl_ros2',
            executable='cmdvel_relay',
            output='screen',
            remappings=[('cmd_vel', '/cmd_vel')],
            parameters=[{
                'network_interface': LaunchConfiguration('network_interface'),
                # 安全限幅：第一次测试请保持默认小值
                'max_vx': 0.6,
                'max_vy': 0.4,
                'max_vyaw': 0.8,
                # cmd_vel 断流多久后自动停机；move_base 一般 20Hz 发布，0.5s 足够
                'cmd_timeout': 0.5,
                # SportClient 下发频率
                'pub_rate': 100.0,
            }],
        ),
    ])
