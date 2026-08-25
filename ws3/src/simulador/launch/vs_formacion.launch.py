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
# Parámetros globales
# ------------------------------------------------------------------

N_ROBOTS = 5
ANGLE_V  = math.pi / 4
D        = 1.0

# Escenario común a las cuatro experimentaciones (consenso_lider,
# consenso_formacion, vs_formacion): robot0 en el origen mirando al este
# (theta=0), formación V ya desplegada al spawn.
THETA_0  = 0.0   # heading inicial: este

# Robots spawnean en el origen (mismo punto de partida que los demás
# experimentos); el centroide de la estructura virtual arranca ahí también.
ROBOT_X = 0.0
ROBOT_Y = 0.0
VS_X = ROBOT_X
VS_Y = ROBOT_Y

# waypoints[0] es la posición inicial del centroide; la curva pasa por todos
# ellos. Mismo cuadrado 5x5m que consenso_lider.launch.py y
# consenso_formacion.launch.py — sin esquinas redondeadas, para que las
# cuatro experimentaciones sean directamente comparables.
WAYPOINTS = [
    0.0, 0.0,
    5.0, 0.0,
    5.0, 5.0,
    0.0, 5.0,
    0.0, 0.0,
]

# Tiempos
T_START      = 3.0
T_ROBOT_STEP = 1.5
T_AIRE       = T_START + N_ROBOTS * T_ROBOT_STEP + 1.0   # 11.5 s
T_CONTROL    = T_AIRE + 1.0                               # 12.5 s
START_DELAY  = T_CONTROL - T_START + 2.0                 # 11.5 s

# Grabación de GIF (cámara cenital) — se detiene sola al completar la
# trayectoria de la estructura virtual, no por tiempo fijo
RECORD_GIF    = True
CAMERA_HEIGHT = 9.0     # antes 16.0: más cerca, robots se ven más grandes
CAMERA_X      = 2.5     # centro del cuadrado 5x5m de la ruta
CAMERA_Y      = 2.5
GIF_FPS       = 10.0
STOP_DELAY    = 2.0

# Cierre de las gráficas (states_plotter_v2): margen generoso sobre el tiempo
# estimado para recorrer toda la trayectoria a v_max=0.25 m/s.
T_FINAL = 150.0


# ------------------------------------------------------------------
# Posiciones iniciales en V
# ------------------------------------------------------------------

def _v_positions(n, cx, cy, theta, angulo_v, d):
    n_followers = n - 1
    n_left  = n_followers // 2
    n_right = n_followers - n_left

    def rot(th, vx, vy):
        c, s = math.cos(th), math.sin(th)
        return c*vx - s*vy, s*vx + c*vy

    pos = {0: (cx, cy)}
    for k in range(1, n_left + 1):
        ox, oy = rot(theta + angulo_v, -k*d, 0.0)
        pos[k] = (round(cx + ox, 4), round(cy + oy, 4))
    for k in range(1, n_right + 1):
        ox, oy = rot(theta - angulo_v, -k*d, 0.0)
        pos[n_left + k] = (round(cx + ox, 4), round(cy + oy, 4))
    return pos


# ------------------------------------------------------------------
# Spawns de robots
# ------------------------------------------------------------------

def launch_setup(context, *args, **kwargs):

    directorio_guardado = LaunchConfiguration('directorio_guardado').perform(context)

    articubot_pkg = get_package_share_directory('articubot_one')
    rsp_launch    = os.path.join(articubot_pkg, 'launch', 'rsp.launch.py')
    camera_sdf    = os.path.join(
        get_package_share_directory('simulador'), 'models', 'overhead_camera.sdf'
    )

    robot_pos = _v_positions(N_ROBOTS, ROBOT_X, ROBOT_Y, THETA_0, ANGLE_V, D)

    actions = []

    if RECORD_GIF:
        actions.append(TimerAction(period=T_START, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', camera_sdf,
                    '-entity', 'overhead_camera',
                    '-x', str(CAMERA_X), '-y', str(CAMERA_Y), '-z', str(CAMERA_HEIGHT),
                    '-P', '1.5708',
                ],
                output='screen'
            )
        ]))

        actions.append(TimerAction(period=T_AIRE, actions=[
            Node(
                package='simulador',
                executable='gif_recorder',
                name='gif_recorder',
                parameters=[{
                    'directorio_guardado':      directorio_guardado,
                    'gif_name':      'vs_formacion.gif',
                    'fps':           GIF_FPS,
                    'modo_parada':     'goal',
                    'topico_meta':    '/meta_final_alcanzada',
                    'retardo_parada':    STOP_DELAY,
                    't_final':       300.0,
                    'apagado_automatico': True,
                }],
                output='screen'
            )
        ]))

    # --- Spawn staggered de cada robot ---
    for i in range(N_ROBOTS):
        ns     = f'robot{i}'
        x0, y0 = robot_pos[i]
        t_rsp  = T_START + i * T_ROBOT_STEP

        actions.append(TimerAction(period=t_rsp, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rsp_launch),
                launch_arguments={'namespace': ns, 'use_sim_time': 'false'}.items()
            )
        ]))

        actions.append(TimerAction(period=t_rsp + 0.5, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-topic', f'/{ns}/robot_description',
                    '-entity', ns,
                    '-x', str(x0), '-y', str(y0), '-z', '0.1',
                    '-Y', str(THETA_0),
                ],
                output='screen'
            )
        ]))

    # --- AIRE ---
    actions.append(TimerAction(period=T_AIRE, actions=[
        Node(
            package='simulador',
            executable='aire',
            name='aire',
            parameters=[{'radio_vecinos': 15.0}],
            output='screen'
        )
    ]))

    # --- Gráficas: trayectoria + error de formación vs offset ideal ---
    actions.append(TimerAction(period=T_AIRE, actions=[
        Node(
            package='simulador',
            executable='states_plotter_v2',
            name='states_plotter_v2',
            parameters=[{
                'directorio_guardado':                   directorio_guardado,
                't_final':                    T_FINAL,   # respaldo de seguridad
                'n_robots_esperados':          N_ROBOTS,
                'error_vs_estructura_virtual': True,
                'angulo_v_formacion':          ANGLE_V,
                'd_formacion':                D,
                # Guarda al completar la trayectoria (antes de que
                # gif_recorder mate este proceso con su apagado_automatico/pkill
                # si termina antes de T_FINAL, que es lo normal).
                'modo_parada':    'goal',
                'topico_meta':   '/meta_final_alcanzada',
                'retardo_parada':   1.0,
            }],
            output='screen'
        )
    ]))

    # --- Nodo de consenso para cada robot (todos siguen la estructura virtual) ---
    for i in range(N_ROBOTS):
        ns = f'robot{i}'
        actions.append(TimerAction(period=T_CONTROL, actions=[
            Node(
                package='control_nodes',
                executable='consenso_node',
                name='consenso',
                namespace=ns,
                parameters=[{
                    'tipo_consenso': 'formacion',
                    'n_robots':       N_ROBOTS,
                    'angulo_v':        ANGLE_V,
                    'd':              D,
                    'beta':           2.0,
                    'k1':             1.0,
                    'k2':             1.5,
                    'vmax':           0.5,
                    'wmax':           0.6,
                    'd_seguro':         0.35,
                    'd_influencia':    0.60,
                }],
                output='screen'
            )
        ]))

    return actions


# ------------------------------------------------------------------
# Launch description
# ------------------------------------------------------------------

def generate_launch_description():

    gazebo_launch = os.path.join(
        get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py'
    )
    world_path = os.path.join(
        get_package_share_directory('simulador'), 'worlds', 'demo.world'
    )

    return LaunchDescription([

        DeclareLaunchArgument('directorio_guardado',
            default_value='figuras/vs_formacion',
            description='Directorio donde se guardan gifs/ y frames/'),

        # --- Gazebo con plugin de estado ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()
        ),

        # --- Estructura virtual: esferas + trayectoria + publicación ---
        TimerAction(period=T_START, actions=[
            Node(
                package='simulador',
                executable='vs_node',
                name='vs_node',
                parameters=[{
                    'n_robots':    N_ROBOTS,
                    'angulo_v':     ANGLE_V,
                    'd':           D,
                    'waypoints':   WAYPOINTS,
                    'v_max':       0.25,
                    'retardo_inicio': START_DELAY,
                }],
                output='screen',
            )
        ]),

        # --- Robots ---
        OpaqueFunction(function=launch_setup),

    ])
