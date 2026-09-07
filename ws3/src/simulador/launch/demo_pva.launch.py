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
    obstacle_sdf  = os.path.join(simulador_pkg, 'models', 'obstacles', 'obstacle_cylinder.sdf')
    camera_sdf    = os.path.join(simulador_pkg, 'models', 'overhead_camera.sdf')
    iso_camera_sdf = os.path.join(simulador_pkg, 'models', 'isometric_camera.sdf')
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

    # Cámara isométrica por vueltas (camera_lap_switch): vuelta 1 seguidora
    # (isométrica orbitando a robot0), vuelta 2 en adelante aérea fija.
    # Circuito de 4x4 m — radios pequeños respecto al mosaico de los
    # experimentos de consenso. Spawn ya en la pose orbital inicial.
    actions.append(TimerAction(period=3.5, actions=[
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-file', iso_camera_sdf,
                '-entity', 'isometric_camera',
                '-x', '1.77', '-y', '1.77', '-z', '2.0',
                '-R', '0.0', '-P', '0.5236', '-Y', '-2.356194',
            ],
            output='screen'
        )
    ]))

    # Gráfica de posición (trayectoria del robot, un solo panel — sin error de
    # formación porque aquí no hay líder ni consenso). Con 2+ vueltas en
    # bucle, guarda por t_final (no al primer 'goal').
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
            }],
            output='screen'
        )
    ]))

    # Grabador de GIF — con 2+ vueltas en bucle, se corta por t_final (no al
    # primer 'goal', que ahora solo marca el cierre de la vuelta 1).
    actions.append(TimerAction(period=5.5, actions=[
        Node(
            package='simulador',
            executable='gif_recorder',
            name='gif_recorder',
            parameters=[{
                'directorio_guardado':      directorio_guardado,
                'topico_imagen': '/isometric_camera/image_raw',
                'gif_name':      'demo_pva.gif',
                'fps':           10.0,
                't_final':       180.0,
                'apagado_automatico': True,
            }],
            output='screen'
        )
    ]))

    # Cámara por vueltas: vuelta 1 seguidora (isométrica orbitando a
    # robot0, con push-in al arrancar), vuelta 2 en adelante aérea fija
    # sobre el centro del circuito (2,2) — se ve el diamante de obstáculos
    # completo. El cambio de modo lo dispara meta_final_alcanzada, que
    # navigate_waypoints_pva publica en cada cierre de vuelta.
    actions.append(TimerAction(period=5.5, actions=[
        Node(
            package='simulador',
            executable='camera_lap_switch',
            name='camera_lap_switch',
            parameters=[{
                'nombre_entidad': 'isometric_camera',
                'topicos_odom':  ['/robot0/odom'],
                'topico_evento':  '/robot0/meta_final_alcanzada',
                'modos_por_vuelta': ['orbital', 'aerea'],
                # Modo aérea fija, centrada en el circuito.
                'centro_x':       2.0,
                'centro_y':       2.0,
                'altura_aerea':   6.0,
                'transicion':     3.0,
                # Modo seguimiento orbital de robot0.
                'radio_orbita':   2.5,
                'altura_orbita':  2.0,
                'grados_por_seg': 8.0,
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

    # PVA plotter — con 2+ vueltas en bucle, graba/cierra por t_final (no al
    # primer 'goal'); guarda PDF al cerrar y graba la evolución del polígono
    # como GIF, cerrando antes que gif_recorder para dejar sus frames listos.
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
                't_final':     180.0,
            }],
            output='screen'
        )
    ]))

    # GIF combinado: cámara + evolución del polígono PVA lado a lado.
    # Cierra por t_final, después de pva_plotter y antes de gif_recorder
    # (que además apaga la simulación), para que ambas carpetas de frames
    # ya estén completas cuando se combine.
    actions.append(TimerAction(period=6.0, actions=[
        Node(
            package='simulador',
            executable='gif_combiner',
            name='gif_combiner',
            parameters=[{
                'directorio_guardado':     directorio_guardado,
                'gif_name':     'demo_pva_combined.gif',
                'fps':          10.0,
                't_final':      180.0,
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
