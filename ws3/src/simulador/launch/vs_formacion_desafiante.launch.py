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

# Trayectoria de Navegación Desafiante: mismo mosaico 3x3 y mismo orden de
# esquinas que vs_formacion_noble.launch.py, pero con una meta intermedia
# desplazada a mitad de cada lado. A diferencia de las versiones previas
# (un solo vértice desplazado -> giros de hasta 18°, imposibles), aquí cada
# vértice se reemplaza por un ARCO de 3 waypoints interpolados (Bézier
# cuadrática hacia el vértice original) — referencias intermedias que no
# se notan como waypoints propios, pero que le dan a la spline suficiente
# resolución para curvar suave: ningún giro entre puntos consecutivos baja
# de ~50°. El resultado sigue siendo un zigzag reconocible por lado, sin
# pedirle a la formación un giro que no puede dar.
#
# waypoints[0] es la posición inicial del centroide; la curva pasa por
# todos ellos. idx 0 = (0,0) es el arranque (solo 1a vez, WP_ARRANQUE=1);
# idx 1.. es el circuito que se repite en bucle (esquinas + arcos):
#   arranque: (0,0)
#   circuito: (5,0) [arco] (5,5) [arco] (0,5) [arco] (-5,5) [arco]
#             (-5,0) [arco] (-5,-5) [arco] (0,-5) [arco] (5,-5)
WAYPOINTS = [
    0.0, 0.0,
    5.0, 0.0,
    4.55, 1.25,
    4.4, 2.5,
    4.55, 3.75,
    5.0, 5.0,
    3.75, 4.55,
    2.5, 4.4,
    1.25, 4.55,
    0.0, 5.0,
    -1.25, 4.55,
    -2.5, 4.4,
    -3.75, 4.55,
    -5.0, 5.0,
    -4.55, 3.75,
    -4.4, 2.5,
    -4.55, 1.25,
    -5.0, 0.0,
    -4.55, -1.25,
    -4.4, -2.5,
    -4.55, -3.75,
    -5.0, -5.0,
    -3.75, -4.55,
    -2.5, -4.4,
    -1.25, -4.55,
    0.0, -5.0,
    1.25, -4.55,
    2.5, -4.4,
    3.75, -4.55,
    5.0, -5.0,
]
WP_ARRANQUE = 1

# Tiempos
T_START      = 3.0
T_ROBOT_STEP = 1.5
T_AIRE       = T_START + N_ROBOTS * T_ROBOT_STEP + 1.0   # 11.5 s
T_CONTROL    = T_AIRE + 1.0                               # 12.5 s
START_DELAY  = T_CONTROL - T_START + 2.0                 # 11.5 s

# Grabación de GIF — se detiene por t_final (T_FINAL), no al primer cierre
# de circuito, porque el centroide da varias vueltas.
RECORD_GIF    = True
GIF_FPS       = 10.0
STOP_DELAY    = 2.0

# Cámara por vueltas (camera_lap_switch): un modo de encuadre por vuelta del
# centroide virtual al mosaico, cambiando con cada cierre de circuito
# (evento 'meta_final_alcanzada', sin namespace — lo publica vs_node). Guion:
#   vuelta 1: SIGUIENDO al centroide virtual (isométrica orbitándolo)
#   vuelta 2: AÉREA FIJA (encuadra todo el circuito)
#   vuelta 3+: SIGUIENDO al centroide otra vez
# Poner en False para volver a la cenital fija de siempre.
LAP_SWITCH_CAMERA = True

# Centro del encuadre aéreo (centro del mosaico 3x3).
MOSAICO_CENTRO = (0.0, 0.0)

# Duración total: margen generoso para varias vueltas completas al mosaico.
T_FINAL = 540.0   # 9 min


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
    iso_camera_sdf = os.path.join(
        get_package_share_directory('simulador'), 'models', 'isometric_camera.sdf'
    )

    robot_pos = _v_positions(N_ROBOTS, ROBOT_X, ROBOT_Y, THETA_0, ANGLE_V, D)

    actions = []

    if RECORD_GIF and not LAP_SWITCH_CAMERA:
        actions.append(TimerAction(period=T_START, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', camera_sdf,
                    '-entity', 'overhead_camera',
                    '-x', '2.5', '-y', '2.5', '-z', '9.0',
                    '-P', '1.5708',
                ],
                output='screen'
            )
        ]))

    if RECORD_GIF and LAP_SWITCH_CAMERA:
        # Cámara isométrica: 1a vuelta en modo orbital (sigue al centroide
        # virtual), así que se spawnea ya en una pose isométrica cercana;
        # camera_lap_switch la controla desde ahí.
        mcx, mcy = MOSAICO_CENTRO
        actions.append(TimerAction(period=T_START, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', iso_camera_sdf,
                    '-entity', 'isometric_camera',
                    '-x', str(mcx + 3.9), '-y', str(mcy + 3.9), '-z', '4.0',
                    '-R', '0.0', '-P', '0.5236', '-Y', '-2.356194',
                ],
                output='screen'
            )
        ]))

    if RECORD_GIF:
        gif_topico = ('/isometric_camera/image_raw' if LAP_SWITCH_CAMERA
                      else '/overhead_camera/image_raw')
        actions.append(TimerAction(period=T_AIRE, actions=[
            Node(
                package='simulador',
                executable='gif_recorder',
                name='gif_recorder',
                parameters=[{
                    'directorio_guardado':      directorio_guardado,
                    'topico_imagen': gif_topico,
                    'gif_name':      'vs_formacion_desafiante.gif',
                    'fps':           GIF_FPS,
                    # El centroide da varias vueltas: se corta por T_FINAL,
                    # no al primer cierre de circuito.
                    't_final':       T_FINAL,
                    'retardo_parada':    STOP_DELAY,
                    'apagado_automatico': True,
                }],
                output='screen'
            )
        ]))

    if RECORD_GIF and LAP_SWITCH_CAMERA:
        topicos_odom = [f'/robot{i}/odom' for i in range(N_ROBOTS)]
        mcx, mcy = MOSAICO_CENTRO
        actions.append(TimerAction(period=T_AIRE, actions=[
            Node(
                package='simulador',
                executable='camera_lap_switch',
                name='camera_lap_switch',
                parameters=[{
                    'nombre_entidad':  'isometric_camera',
                    'topicos_odom':    topicos_odom,
                    'tasa_actualizacion': 30.0,
                    # vs_node publica esto (sin namespace) cada vez que el
                    # centroide cierra el circuito; camera_lap_switch avanza
                    # un modo en la lista con cada uno.
                    'topico_evento':   '/meta_final_alcanzada',
                    # No hay líder físico aquí: se sigue el centroide del
                    # grupo (todos los robots convergen al mismo punto de la
                    # V, sin ninguno por delante).
                    'objetivo_orbital': 'centroide',
                    # Guion: vuelta 1 seguidora, vuelta 2 aérea, vuelta 3+
                    # seguidora otra vez.
                    'modos_por_vuelta': ['orbital', 'aerea', 'orbital'],
                    # Modo aérea fija (sobre el centro del mosaico).
                    'centro_x':        float(mcx),
                    'centro_y':        float(mcy),
                    'altura_aerea':    11.0,
                    # Transición al cambiar de modo.
                    'transicion':      4.0,
                    # Modo seguimiento orbital del centroide.
                    'radio_orbita':    5.5,
                    'altura_orbita':   4.0,
                    'grados_por_seg':  3.0,   # giro lento (~1 vuelta cada 2 min)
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
                't_final':                    T_FINAL,   # varias vueltas: se guarda por tiempo
                'n_robots_esperados':          N_ROBOTS,
                'error_vs_estructura_virtual': True,
                'angulo_v_formacion':          ANGLE_V,
                'd_formacion':                D,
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
                    'vmax':           1.0,   # era 0.5 — la formación avanza más rápido
                    'wmax':           1.0,   # era 0.6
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
            default_value='figuras/vs_formacion_desafiante',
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
                    'v_max':       0.5,   # era 0.25 — recorre el mosaico más rápido
                    'retardo_inicio': START_DELAY,
                    'en_bucle':     True,
                    'wp_arranque':  WP_ARRANQUE,
                }],
                output='screen',
            )
        ]),

        # --- Robots ---
        OpaqueFunction(function=launch_setup),

    ])
