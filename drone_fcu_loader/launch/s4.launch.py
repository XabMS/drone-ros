"""Hito S4: los nodos de S3 más fcu_loader y health_monitor. Sin el plan verificado en PX4, mission_manager no deja iniciar.

    ros2 launch drone_fcu_loader s4.launch.py city:=toulouse mission_id:=tls_demo_01

Admite también los argumentos de s3.launch.py.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    s3 = os.path.join(get_package_share_directory('drone_payload'), 'launch', 's3.launch.py')
    return LaunchDescription([
        # Enlace propio de la carga. En SITL, el segundo enlace onboard de PX4; en el dron, otra salida de mavlink-router
        DeclareLaunchArgument('fcu_loader_url', default_value='udpin:0.0.0.0:14030'),
        DeclareLaunchArgument('require_fts', default_value='false'),   # s5.launch.py lo pone a true
        IncludeLaunchDescription(PythonLaunchDescriptionSource(s3),
                                 launch_arguments={'require_fcu_load': 'true',
                                                   'require_fts': LaunchConfiguration('require_fts')}.items()),
        Node(
            package='drone_fcu_loader', executable='fcu_loader', name='fcu_loader', output='screen',
            parameters=[{'mavlink_url': LaunchConfiguration('fcu_loader_url')}],
        ),
        Node(package='drone_mission', executable='health_monitor', name='health_monitor', output='screen',
             parameters=[{'watch_fts': ParameterValue(LaunchConfiguration('require_fts'), value_type=bool)}]),
    ])
