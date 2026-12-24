import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg = get_package_share_directory('articubot_one')
    xacro_file = os.path.join(pkg, 'description', 'robot.urdf.xacro')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    es_lider = LaunchConfiguration('es_lider')
    color_robot = LaunchConfiguration('color_robot')
    tipo_lidar = LaunchConfiguration('tipo_lidar')
    escala = LaunchConfiguration('escala')

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' namespace:=', namespace,
            ' es_lider:=', es_lider,
            ' color_robot:=', color_robot,
            ' tipo_lidar:=', tipo_lidar,
            ' escala:=', escala
        ]),
        value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='robot0',
            description='Namespace del robot'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Usar tiempo de simulación'
        ),
        DeclareLaunchArgument(
            'es_lider',
            default_value='false',
            description='Si es true, el robot se pinta de verde (líder)'
        ),
        DeclareLaunchArgument(
            'color_robot',
            default_value='',
            description='rojo|azul|naranja|morado|amarillo|verde|gris — '
                        'pinta chasis y ruedas de ese color (vacío = gris/líder)'
        ),
        DeclareLaunchArgument(
            'tipo_lidar',
            default_value='360',
            description='360 (LiDAR único 360° centrado, default) | '
                        '4x180 (4 LiDARs de 180° en los laterales del chassis)'
        ),
        DeclareLaunchArgument(
            'escala',
            default_value='1.0',
            description='Factor de escala uniforme del robot (T-306: '
                        'robot intruso 3-4x más grande que los de la '
                        'formación). 1.0 = tamaño normal.'
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
                'frame_prefix': [namespace, '/']
            }],
            output='screen'
        )
    ])