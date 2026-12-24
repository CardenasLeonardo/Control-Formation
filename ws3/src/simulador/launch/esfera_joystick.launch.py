"""Launch del piloto de mando Xbox (T-269).

Arranca Gazebo Classic con el mundo demo, el puente que recibe el mando por
UDP y publica /joy, y el nodo que mueve una esfera con ese /joy.

El script de Windows (scripts/mando_xinput.ps1) se ejecuta aparte, en una
terminal de PowerShell de Windows, y envia los datagramas UDP a la IP de WSL.
Ver documentacion/guia_mando_xbox.md para los comandos exactos.

Argumentos:
  puerto:    puerto UDP donde escucha el puente (debe coincidir con el .ps1)
  botones:   'true' lanza ademas el identificador de botones (modulo secundario)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    gazebo_launch = os.path.join(
        get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
    world_path = os.path.join(
        get_package_share_directory('simulador'), 'worlds', 'demo.world')

    puerto = LaunchConfiguration('puerto')
    botones = LaunchConfiguration('botones')

    return LaunchDescription([
        DeclareLaunchArgument('puerto', default_value='9001',
            description='Puerto UDP del puente de mando'),
        DeclareLaunchArgument('botones', default_value='false',
            description="'true' para lanzar el identificador de botones"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()),

        Node(package='simulador', executable='puente_mando',
             name='puente_mando', output='screen',
             parameters=[{'puerto': puerto}]),

        # La esfera espera a /spawn_entity dentro del propio nodo, pero se
        # da un margen para que Gazebo levante.
        TimerAction(period=4.0, actions=[
            Node(package='simulador', executable='esfera_joystick',
                 name='esfera_joystick', output='screen',
                 parameters=[{
                     'v_max': 0.4,
                     'w_max': 0.3,
                     'zona_muerta': 0.12,
                     'timeout': 0.5,
                 }]),
        ]),

        TimerAction(period=4.0, actions=[
            Node(package='simulador', executable='esfera_botones',
                 name='esfera_botones', output='screen',
                 condition=IfCondition(botones)),
        ]),
    ])
