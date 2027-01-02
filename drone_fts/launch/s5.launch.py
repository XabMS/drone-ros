"""Hito S5: los nodos de S4 más fts_monitor. Sin el FTS armado y sano, mission_manager no deja iniciar.

    ros2 launch drone_fts s5.launch.py city:=toulouse mission_id:=tls_demo_01 fts_port:=/dev/ttyAMA2

El FTS no se arranca aquí: es otro equipo. En simulación lo hace fts_sim, un proceso aparte (drone-sim, scripts/run_s5.sh).
Admite también los argumentos de s3.launch.py y s4.launch.py.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    s4 = os.path.join(get_package_share_directory('drone_fcu_loader'), 'launch', 's4.launch.py')
    return LaunchDescription([
        # UART aislada de I-08, o el pseudoterminal de fts_sim
        DeclareLaunchArgument('fts_port', default_value='/dev/ttyAMA2'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(s4), launch_arguments={'require_fts': 'true'}.items()),
        Node(
            package='drone_fts', executable='fts_monitor', name='fts_monitor', output='screen',
            parameters=[{'port': LaunchConfiguration('fts_port')}],
        ),
    ])
