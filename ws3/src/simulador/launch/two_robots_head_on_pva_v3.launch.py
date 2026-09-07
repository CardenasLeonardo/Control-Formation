import os
import math

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    OpaqueFunction, TimerAction
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


# ------------------------------------------------------------------
# DOS PARES de robots, SIN obstáculos, corriendo a la par en el mismo
# mundo (uno unos metros abajo del otro para no estorbarse). Cada
# robot arranca en la posición inicial del otro de su par y tiene
# como meta la posición inicial del compañero — se cruzan de frente.
# Ninguno sabe del otro más que por su propio LIDAR: cada uno corre
# el pipeline v3 (navigate_waypoints_pva_v3) de forma completamente
# independiente.
#
#   Par A (y=0):        enfrentamiento SIMÉTRICO puro — ambos exactos
#                        en la misma línea, el rayo más cercano de
#                        cada uno cae casi justo en 0°/180°, donde el
#                        signo de sin(ángulo) que decide la dirección
#                        de rodeo (select_direction, sección 5.2 del
#                        paper) es básicamente ruido numérico: pueden
#                        salir por el mismo lado o por lados opuestos.
#
#   Par B (y=OFFSET_B): mismo encuentro, pero con un offset lateral
#                        IGUAL para ambos robots del par (mismo signo
#                        en Y). Eso rompe la simetría de forma
#                        determinista: el rayo más cercano de cada
#                        uno queda del mismo lado relativo, así que
#                        select_direction elige la MISMA dirección de
#                        búsqueda (S_L o S_R) para los dos -> se ven
#                        forzados a rodearse por el mismo lado.
# ------------------------------------------------------------------

X_SPAWN = 3.0   # separación inicial en X, a cada lado del origen del par

# Separación entre pares (en Y) para que no se estorben entre sí.
PAR_SEPARACION_Y = 6.0

# Offset lateral SIGNADO IGUAL para ambos robots del par B: fuerza a
# que el rayo más cercano de cada uno caiga del mismo lado relativo
# -> misma dirección de búsqueda -> se rodean por el mismo lado.
OFFSET_LADO_B = 0.3

PARES = [
    # (nombre, y_centro, offset_lateral_incial)
    ('A', 0.0,               0.0),
    ('B', -PAR_SEPARACION_Y, OFFSET_LADO_B),
]


def robots_del_par(nombre, y_centro, offset_lado):
    """Devuelve las posiciones/metas de los 2 robots de un par.

    offset_lado se suma a la Y de AMBOS robots por igual (mismo signo)
    -> mismo lado relativo -> misma dirección de rodeo forzada.
    """
    y0 = y_centro + offset_lado
    y1 = y_centro + offset_lado
    return {
        f'{nombre}0': {
            'x0': -X_SPAWN, 'y0': y0, 'theta0': 0.0,
            'meta': (X_SPAWN, y_centro),
        },
        f'{nombre}1': {
            'x0': X_SPAWN, 'y0': y1, 'theta0': math.pi,
            'meta': (-X_SPAWN, y_centro),
        },
    }


ROBOTS = {}
for nombre, y_centro, offset_lado in PARES:
    ROBOTS.update(robots_del_par(nombre, y_centro, offset_lado))


N_RAYS_USED = 360

# PVA — igual que en single_robot_pva_deadlock_v3, radio de influencia
# generoso para que se detecten con margen antes del choque.
D_SAFE      = 0.5
D_INFLUENCE = 3.0
XI = 1.0
RP = 0.25

MARGEN_V_Z = 0.5

VMAX = 0.5
WMAX = 0.5

# Tiempos
T_RSP        = 3.0
T_SPAWN_BOTS = T_RSP + 0.5
T_CONTROL    = T_SPAWN_BOTS + 1.5

RECORD_GIF    = True
GIF_FPS       = 10.0
T_FINAL       = 120.0

# Encuadre de cámara: vista aérea, centrada entre los dos pares, lo
# bastante alta para abarcar ambos encuentros en el mismo cuadro.
CAMERA_X      = 0.0
CAMERA_Y      = -PAR_SEPARACION_Y / 2.0
CAMERA_HEIGHT = 14.0
CAMERA_PITCH  = math.pi / 2.0


def launch_setup(context, *args, **kwargs):

    directorio_guardado = LaunchConfiguration('directorio_guardado').perform(context)

    camera_sdf = os.path.join(
        get_package_share_directory('simulador'), 'models', 'overhead_camera.sdf'
    )
    iso_camera_sdf = os.path.join(
        get_package_share_directory('simulador'), 'models', 'isometric_camera.sdf'
    )

    actions = []

    if RECORD_GIF:
        # Cámara isométrica girando lento, siguiendo el centroide de los 4
        # robots — con los 2 pares convergiendo cada uno a su cruce, el
        # centroide tiende naturalmente al punto medio entre ambos
        # amontonamientos. Push-in tardío (no al inicio: el cruce real
        # ocurre a mitad de evento, ~6 s después de arrancar).
        actions.append(TimerAction(period=T_RSP, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', iso_camera_sdf,
                    '-entity', 'isometric_camera',
                    '-x', str(CAMERA_X + 7.1), '-y', str(CAMERA_Y + 7.1), '-z', '8.0',
                    '-R', '0.0', '-P', '0.5236', '-Y', '-2.356194',
                ],
                output='screen'
            )
        ]))

        actions.append(TimerAction(period=T_CONTROL, actions=[
            Node(
                package='simulador',
                executable='gif_recorder',
                name='gif_recorder',
                parameters=[{
                    'directorio_guardado':      directorio_guardado,
                    'topico_imagen': '/isometric_camera/image_raw',
                    'gif_name':      'two_robots_head_on_pva_v3.gif',
                    'fps':           GIF_FPS,
                    'modo_parada':     'time',
                    't_final':       T_FINAL,
                    'apagado_automatico': True,
                }],
                output='screen'
            )
        ]))

        actions.append(TimerAction(period=T_CONTROL, actions=[
            Node(
                package='simulador',
                executable='camera_orbit',
                name='camera_orbit',
                parameters=[{
                    'nombre_entidad': 'isometric_camera',
                    'topicos_odom':  [f'/{ns}/odom' for ns in ROBOTS.keys()],
                    't_final':       T_FINAL,
                    'radio':          10.0,   # vista amplia: cubre los 2 pares (separación Y=6)
                    'altura':         8.0,
                    # Push-in tardío: los robots arrancan a X=±3 y cruzan
                    # sobre el centro a mitad de evento (~6 s a vmax=0.5).
                    'zoom_inicio':    5.0,
                    'zoom_duracion':  5.0,
                    'radio_zoom':     4.5,   # cerca, sobre el amontonamiento
                    'altura_zoom':    3.5,
                    'congelar_al_zoom': False,   # sigue girando lento tras el push-in
                    'grados_por_seg': 5.0,
                }],
                output='screen'
            )
        ]))

    # --- Navegación v3 para cada robot, totalmente independiente ---
    for ns, info in ROBOTS.items():
        meta_x, meta_y = info['meta']
        actions.append(TimerAction(period=T_CONTROL, actions=[
            Node(
                package='control_nodes',
                executable='navigate_waypoints_pva_v3',
                name='navigate',
                namespace=ns,
                parameters=[{
                    'waypoints':    [meta_x, meta_y],
                    'vmax':         VMAX,
                    'wmax':         WMAX,
                    'n_rayos_usados':  N_RAYS_USED,
                    'en_bucle':         False,
                    'd_seguro':       D_SAFE,
                    'd_influencia':  D_INFLUENCE,
                    'xi':             XI,
                    'rp':             RP,
                    'margen_v_z':     MARGEN_V_Z,
                }],
                output='screen'
            )
        ]))

    # --- Visualizador PVA en tiempo real — un panel FVP por robot,
    # dinámico según los id_robot que lleguen por /restricciones_pva
    # (los 4 publican ahí, sin namespace: el propio mensaje trae
    # id_robot para separarlos; salen 4 paneles: A0, A1, B0, B1).
    actions.append(TimerAction(period=T_CONTROL, actions=[
        Node(
            package='simulador',
            executable='pva_plotter',
            name='pva_plotter',
            parameters=[{
                'vmax':        VMAX,
                'wmax':        WMAX,
                'grabar_gif':  RECORD_GIF,
                'directorio_guardado':    directorio_guardado,
                'gif_name':    'two_robots_head_on_pva_v3_fvp.gif',
                'fps_grabacion':  GIF_FPS,
                'modo_parada':   'time',
                't_final':     T_FINAL,
                'n_rayos_usados': N_RAYS_USED,
            }],
            output='screen'
        )
    ]))

    # --- Gráfica de trayectorias de los 4 robots ---
    actions.append(TimerAction(period=T_CONTROL, actions=[
        Node(
            package='simulador',
            executable='states_plotter_v2',
            name='states_plotter_v2',
            parameters=[{
                'directorio_guardado':          directorio_guardado,
                't_final':           T_FINAL,
                'n_robots_esperados': len(ROBOTS),
                'solo_trayectoria':   True,
                'modo_parada':         'time',
            }],
            output='screen'
        )
    ]))

    # --- GIF combinado (cámara + paneles FVP) ---
    if RECORD_GIF:
        actions.append(TimerAction(period=T_CONTROL, actions=[
            Node(
                package='simulador',
                executable='gif_combiner',
                name='gif_combiner',
                parameters=[{
                    'directorio_guardado':     directorio_guardado,
                    'gif_name':     'two_robots_head_on_pva_v3_combined.gif',
                    'fps':          GIF_FPS,
                    'modo_parada':    'time',
                    't_final':      T_FINAL,
                }],
                output='screen'
            )
        ]))

    return actions


def generate_launch_description():

    gazebo_launch = os.path.join(
        get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py'
    )
    world_path = os.path.join(
        get_package_share_directory('simulador'), 'worlds', 'demo.world'
    )
    articubot_pkg = get_package_share_directory('articubot_one')
    rsp_launch    = os.path.join(articubot_pkg, 'launch', 'rsp.launch.py')

    rsp_actions = []
    spawn_actions = []
    for ns, info in ROBOTS.items():
        rsp_actions.append(TimerAction(period=T_RSP, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rsp_launch),
                launch_arguments={'namespace': ns, 'use_sim_time': 'false'}.items()
            )
        ]))
        spawn_actions.append(TimerAction(period=T_SPAWN_BOTS, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-topic', f'/{ns}/robot_description',
                    '-entity', ns,
                    '-x', str(info['x0']), '-y', str(info['y0']), '-z', '0.1',
                    '-Y', str(info['theta0']),
                ],
                output='screen'
            )
        ]))

    return LaunchDescription([

        DeclareLaunchArgument('directorio_guardado',
            default_value='figuras/two_robots_head_on_pva_v3',
            description='Directorio donde se guardan gifs/ y frames/'),

        # --- Gazebo ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()
        ),

        # --- robot_state_publisher de cada robot ---
        *rsp_actions,

        # --- Spawn de los 4 robots (2 pares), en posiciones opuestas ---
        *spawn_actions,

        # --- Cámara + control v3 + plotters (dependen de directorio_guardado) ---
        OpaqueFunction(function=launch_setup),

    ])
