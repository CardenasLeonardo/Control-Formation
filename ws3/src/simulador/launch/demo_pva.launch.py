import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    OpaqueFunction, TimerAction
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


# Circuito cuadrado: (0,0)→(4,0)→(4,4)→(0,4)→(0,0)
# Obstáculos a 2 m de cada segmento, escalonados para no solaparse.
# Forman un diamante interior que el robot esquiva en cada vuelta.
#
#   (0,4)──────────────────(4,4)
#     │      obs_4(2,3)      │
#  obs_1(1,2)    ◆    obs_3(3,2)
#     │      obs_2(2,1)      │
#   (0,0)──────────────────(4,0)
#
OBSTACLES = [
    ('obs_1', 1.0, 2.0),   # sur:   2m al norte del segmento sur,   en x=1
    ('obs_2', 2.0, 1.0),   # este:  2m al oeste del segmento este,  en y=1
    ('obs_3', 3.0, 2.0),   # norte: 2m al sur  del segmento norte,  en x=3
    ('obs_4', 2.0, 3.0),   # oeste: 2m al este del segmento oeste,  en y=3
]


def launch_setup(context, *args, **kwargs):

    waypoints_str = LaunchConfiguration('waypoints').perform(context)
    vmax          = float(LaunchConfiguration('vmax').perform(context))
    wmax          = float(LaunchConfiguration('wmax').perform(context))
    n_rayos_usados   = int(LaunchConfiguration('n_rayos_usados').perform(context))
    directorio_guardado      = LaunchConfiguration('directorio_guardado').perform(context)
    waypoints     = [float(v) for v in waypoints_str.split(',')]

    simulador_pkg = get_package_share_directory('simulador')
    obstacle_sdf  = os.path.join(simulador_pkg, 'models', 'obstacle_cylinder.sdf')
    camera_sdf    = os.path.join(simulador_pkg, 'models', 'overhead_camera.sdf')
    world_path    = os.path.join(simulador_pkg, 'worlds', 'demo.world')  # piso transparente

    articubot_pkg = get_package_share_directory('articubot_one')
    gazebo_launch = os.path.join(
        get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py'
    )
    rsp_launch = os.path.join(articubot_pkg, 'launch', 'rsp.launch.py')

    actions = []

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()
        )
    )

    # RSP
    actions.append(TimerAction(period=3.0, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rsp_launch),
            launch_arguments={'namespace': 'robot0', 'use_sim_time': 'false'}.items()
        )
    ]))

    # Spawn robot0 en el origen
    actions.append(TimerAction(period=3.5, actions=[
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', '/robot0/robot_description',
                '-entity', 'robot0',
                '-x', '0.0', '-y', '0.0', '-z', '0.1', '-Y', '0.0',
            ],
            output='screen'
        )
    ]))

    # Cámara cenital sobre el centro del circuito (2.0, 2.0), altura estándar
    # del proyecto (9.0 m) para la vista amplia.
    actions.append(TimerAction(period=3.5, actions=[
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-file', camera_sdf,
                '-entity', 'overhead_camera',
                '-x', '2.0', '-y', '2.0', '-z', '9.0',
                '-P', '1.5708',
            ],
            output='screen'
        )
    ]))

    # Gráfica de posición (trayectoria del robot, un solo panel — sin error de
    # formación porque aquí no hay líder ni consenso). Guarda al completar la
    # vuelta, antes de que gif_recorder mate el proceso con su apagado_automatico.
    actions.append(TimerAction(period=5.5, actions=[
        Node(
            package='simulador',
            executable='states_plotter_v2',
            name='states_plotter_v2',
            parameters=[{
                'directorio_guardado':          directorio_guardado,
                't_final':           180.0,
                'n_robots_esperados': 1,
                'solo_trayectoria':   True,
                'modo_parada':         'goal',
                'topico_meta':        '/robot0/meta_final_alcanzada',
                'retardo_parada':        1.0,
            }],
            output='screen'
        )
    ]))

    # Grabador de GIF — cierra solo al completar una vuelta del circuito
    actions.append(TimerAction(period=5.5, actions=[
        Node(
            package='simulador',
            executable='gif_recorder',
            name='gif_recorder',
            parameters=[{
                'directorio_guardado':      directorio_guardado,
                'gif_name':      'demo_pva.gif',
                'fps':           10.0,
                'modo_parada':     'goal',
                'topico_meta':    '/robot0/meta_final_alcanzada',
                'retardo_parada':    2.0,
                't_final':       180.0,
                'apagado_automatico': True,
            }],
            output='screen'
        )
    ]))

    # Cámara dinámica: se acerca al robot solo en el PRIMER acercamiento a un
    # obstáculo (zoom_unico=True); de ahí en adelante se queda en vista amplia.
    obstacles_flat = [v for _, ox, oy in OBSTACLES for v in (ox, oy)]
    actions.append(TimerAction(period=5.5, actions=[
        Node(
            package='simulador',
            executable='camera_zoom',
            name='camera_zoom',
            parameters=[{
                'nombre_entidad': 'overhead_camera',
                'topico_odom':  '/robot0/odom',
                'obstaculos':   obstacles_flat,
                'amplio_x':      2.0,
                'amplio_y':      2.0,
                'amplio_z':      9.0,
                'zoom_z':      2.5,
                'radio_zoom': 1.8,
                'zoom_unico':   True,
            }],
            output='screen'
        )
    ]))

    # Spawn obstáculos
    for name, ox, oy in OBSTACLES:
        actions.append(TimerAction(period=3.5, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', obstacle_sdf,
                    '-entity', name,
                    '-x', str(ox), '-y', str(oy), '-z', '0.5',
                ],
                output='screen'
            )
        ]))

    # Nodo de navegación por waypoints
    actions.append(TimerAction(period=5.0, actions=[
        Node(
            package='control_nodes',
            executable='navigate_waypoints_pva',
            name='navigate_waypoints',
            namespace='robot0',
            parameters=[{
                'waypoints':   waypoints,
                'vmax':        vmax,
                'wmax':        wmax,
                'n_rayos_usados': n_rayos_usados,
            }],
            output='screen'
        )
    ]))

    # PVA plotter — corre hasta Ctrl+C, guarda PDF al cerrar; además graba
    # la evolución del polígono como GIF, sincronizado con la misma meta
    # que gif_recorder (retardo_parada más corto para que termine primero).
    actions.append(TimerAction(period=6.0, actions=[
        Node(
            package='simulador',
            executable='pva_plotter',
            name='pva_plotter',
            parameters=[{
                'vmax':        vmax,
                'wmax':        wmax,
                'grabar_gif':  True,
                'directorio_guardado':    directorio_guardado,
                'gif_name':    'pva_evolution.gif',
                'fps_grabacion':  10.0,
                'modo_parada':   'goal',
                'topico_meta':  '/robot0/meta_final_alcanzada',
                'retardo_parada':  1.0,
                't_final':     180.0,
            }],
            output='screen'
        )
    ]))

    return actions


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'waypoints',
            default_value='4.0,0.0,4.0,4.0,0.0,4.0,0.0,0.0',
            description='Waypoints en bucle: x0,y0,x1,y1,...'
        ),
        DeclareLaunchArgument(
            'vmax',
            default_value='0.5',
            description='Velocidad lineal máxima (m/s)'
        ),
        DeclareLaunchArgument(
            'wmax',
            default_value='1.0',
            description='Velocidad angular máxima (rad/s)'
        ),
        DeclareLaunchArgument(
            'n_rayos_usados',
            default_value='0',
            description='Rayos LIDAR a usar (0 = todos los 360)'
        ),
        DeclareLaunchArgument(
            'directorio_guardado',
            default_value='figuras/demo_pva',
            description='Directorio donde se guardan gifs/ y frames/'
        ),
        OpaqueFunction(function=launch_setup)
    ])
