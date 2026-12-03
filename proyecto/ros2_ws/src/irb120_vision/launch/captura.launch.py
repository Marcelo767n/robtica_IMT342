from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('perfil', description='Ruta al perfil YAML de captura'),
        Node(
            package='irb120_vision',
            executable='captura',
            arguments=['--perfil', LaunchConfiguration('perfil')],
            output='screen',
        ),
    ])
