import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node


def spawn_robots(context, *args, **kwargs):

    n = int(LaunchConfiguration('n_robots').perform(context))

    pkg = get_package_share_directory('articubot_one')

    rsp_launch = os.path.join(pkg, 'launch', 'rsp.launch.py')

    gazebo_launch = os.path.join(
        get_package_share_directory('gazebo_ros'),
        'launch',
        'gazebo.launch.py'
    )

    actions = []

    # Lanzar Gazebo una sola vez
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch),
        launch_arguments={
            'verbose': 'false',
            'pause': 'false'
        }.items()
    )
    actions.append(gazebo)

    # Spawnear cada robot con un pequeño retardo entre cada uno
    for i in range(n):
        ns = f"robot{i}"

        # robot_state_publisher
        rsp_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rsp_launch),
            launch_arguments={
                'namespace': ns,
                'use_sim_time': 'true'
            }.items()
        )
        
        # spawn_entity
        spawn_action = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            namespace=ns,
            arguments=[
                '-topic', f'/{ns}/robot_description',
                '-entity', ns,
                '-x', str(i * 1.5),  # 1.5m de espaciado entre robots
                '-y', '0.0',
                '-z', '0.1',  # Ligeramente sobre el suelo para evitar colisión al spawnear
                '-R', '0.0',
                '-P', '0.0',
                '-Y', '0.0'
            ],
            output='screen'
        )

        # Agregar un pequeño retardo para que Gazebo procese cada robot
        # El primer robot spawnea inmediatamente después de Gazebo (3s)
        # Cada robot siguiente espera 2s adicionales
        #retardo = 3.0 + (i * 2.0)
        retardo = 0.1
        
        
        actions.append(TimerAction(
            period=retardo,
            actions=[rsp_action, spawn_action]
        ))

    return actions


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'n_robots',
            default_value='1',
            description='Cantidad de robots a spawnear en la simulación'),
        
        OpaqueFunction(function=spawn_robots)
    ])