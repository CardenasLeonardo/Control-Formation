import os

from ament_index_python.packages import get_package_share_directory


from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node



def generate_launch_description():


    # Incluir el launch file de robot_state_publisher, provisto por nuestro propio paquete. Forzar sim time habilitado
    # !!! ASEGURATE DE CONFIGURAR CORRECTAMENTE EL NOMBRE DEL PAQUETE !!!

    package_name='articubot_one' #<--- CHANGE ME
    
    rsp = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory(package_name),'launch','rsp.launch.py'
                )]), launch_arguments={'use_sim_time': 'true'}.items()
    )

    # Incluir el launch file de Gazebo, provisto por el paquete gazebo_ros
    gazebo = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
             )

    # Ejecutar el nodo spawner del paquete gazebo_ros. El nombre de la entidad no importa realmente si solo hay un robot.
    spawn_entity = Node(package='gazebo_ros', executable='spawn_entity.py',
                        arguments=['-topic', 'robot_description',
                                   '-entity', 'my_bot'],
                        output='screen')



    # ¡Lanzar todo!
    return LaunchDescription([
        rsp,
        gazebo,
        spawn_entity,
    ])
