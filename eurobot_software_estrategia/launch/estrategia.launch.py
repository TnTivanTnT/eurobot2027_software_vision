import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_estrategia = get_package_share_directory('eurobot_software_estrategia')

    use_sim_time = LaunchConfiguration('use_sim_time')
    auto_start = LaunchConfiguration('auto_start')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Usar /clock (simulación) en lugar del reloj del sistema',
    )
    declare_auto_start = DeclareLaunchArgument(
        'auto_start',
        default_value='false',
        description='Arrancar la estrategia automáticamente',
    )

    estrategia_node = Node(
        package='eurobot_software_estrategia',
        executable='estrategia_node',
        name='estrategia_node',
        output='screen',
        parameters=[
            os.path.join(pkg_estrategia, 'config', 'estrategia.yaml'),
            {
                'use_sim_time': use_sim_time,
                'auto_start': auto_start,
            },
        ],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_auto_start,
        estrategia_node,
    ])
