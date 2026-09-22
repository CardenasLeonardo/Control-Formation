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


# ==================================================================
# CRUCE DE FORMACIONES: dos formaciones en V, cada una de 5 robots,
# recorriendo caminos en ZIGZAG simétricos (espejados en Y) que se
# CRUZAN VARIAS VECES, cada cruce en un ángulo distinto al anterior
# (alternando +63°/-63° respecto al eje X) — no un único choque
# frontal, sino una secuencia de encuentros oblicuos repetidos.
#
# Las formaciones NO SE CONOCEN entre sí: cada una corre su propio
# vs_node (estructura virtual) y su propio nodo aire (grafo de
# vecindad/consenso), en tópicos separados — igual que dos "mundos"
# de consenso independientes que comparten el mismo espacio físico.
# La ÚNICA interacción entre A y B es a través del LIDAR de cada
# robot: cada uno ve a los robots de la otra formación como
# obstáculos móviles más, y los bordea con consenso_bordeo_node
# (PVAv2 + DeadlockV2 + reincorporación por dirección libre) tal
# como bordearía cualquier otro obstáculo.
#
# Los IDs de robot son ÚNICOS entre formaciones (formA_robot0..4,
# formB_robot0..4) porque varios tópicos derivados (vecinos_rx de
# AIRE, /restricciones_pva del pva_plotter) se indexan por id_robot,
# no por namespace — con IDs duplicados esos tópicos colisionarían
# aunque las formaciones estén namespaceadas.
# ==================================================================

N_ROBOTS = 5
ANGLE_V  = math.pi / 4
D        = 1.0

COLORES = ['rojo', 'azul', 'naranja', 'morado', 'amarillo']

# ------------------------------------------------------------------
# Caminos en zigzag: ambos recorren las MISMAS coordenadas X, con Y
# en fase opuesta -- así, en la mitad de cada tramo (donde Y cruza 0),
# A y B coinciden en el mismo punto y el mismo instante por
# construcción (verificado numéricamente: distancia mínima 0.0 m en
# 4 cruces, con ángulo relativo de ~126° entre ambas trayectorias en
# cada uno, alternando el signo tramo a tramo).
# ------------------------------------------------------------------
_XS = [-16.0, -8.0, 0.0, 8.0, 16.0]
_CAMINO_A = [(x, -8.0 if i % 2 == 0 else 8.0) for i, x in enumerate(_XS)]
_CAMINO_B = [(x,  8.0 if i % 2 == 0 else -8.0) for i, x in enumerate(_XS)]


def _flatten(pts):
    flat = []
    for x, y in pts:
        flat += [x, y]
    return flat


def _theta_inicial(pts):
    (x0, y0), (x1, y1) = pts[0], pts[1]
    return math.atan2(y1 - y0, x1 - x0)


FORMACIONES = {
    'formA': {
        'x0': _CAMINO_A[0][0], 'y0': _CAMINO_A[0][1],
        'theta0': _theta_inicial(_CAMINO_A),
        'waypoints': _flatten(_CAMINO_A),
    },
    'formB': {
        'x0': _CAMINO_B[0][0], 'y0': _CAMINO_B[0][1],
        'theta0': _theta_inicial(_CAMINO_B),
        'waypoints': _flatten(_CAMINO_B),
    },
}

VS_VMAX     = 0.4
WP_ARRANQUE = 0
EN_BUCLE    = False

# ------------------------------------------------------------------
# consenso_bordeo_node (ConsensusFormation + PVAv2 + DeadlockV2)
# ------------------------------------------------------------------
K1   = 1.0
K2   = 1.5
BETA = 2.0
VMAX_ROBOT = 1.0
WMAX_ROBOT = 1.0

D_SEGURO      = 0.5
D_INFLUENCIA  = 1.5     # generoso: los robots de la otra formación se
                        # detectan con margen antes del cruce directo.
XI            = 1.0
RP            = 0.25
N_RAYOS_USADOS = 0

BORDEO_UMBRAL_VELOCIDAD = 0.05
BORDEO_TOL_SLOT         = 0.60
MARGEN_V_Z              = 0.05     # se mantiene por compatibilidad (no es el criterio real)
MARGEN_DIRECCION        = 0.0      # histéresis del criterio de dirección libre
RAMPA_REINCORPORACION   = 3.0

VS_UMBRAL_MOVIMIENTO = 0.05

RADIO_VECINOS  = 15.0
TIMEOUT_VECINO = 0.5

# ------------------------------------------------------------------
# Cámara: isométrica, SIGUIENDO a la formación A (mismo estilo que
# vs_formacion_bordeo/vs_formacion: camera_orbit sigue el centroide de
# un grupo de tópicos odom, en vez de quedar fija). Se elige A porque
# la elección es arbitraria — ambas formaciones son equivalentes.
# ------------------------------------------------------------------
ORBIT_FORMACION_SEGUIDA = 'formA'

ISO_SPAWN_XYZ  = (-16.0 - 4.0, -8.0 + 4.0, 4.0)   # cerca del arranque de A
ISO_SPAWN_RPY  = (0.0, 0.5236, -2.356194)
ORBIT_RADIO         = 9.0
ORBIT_ALTURA        = 7.0
ORBIT_ZOOM_INICIO   = 0.0
ORBIT_ZOOM_DURACION = 5.0
ORBIT_RADIO_ZOOM    = 6.5
ORBIT_ALTURA_ZOOM   = 5.0
ORBIT_GRADOS_POR_SEG = 4.0
ORBIT_CONGELAR_AL_ZOOM = False   # el grupo se traslada por todo el zigzag

RECORD_GIF = True
GIF_FPS    = 10.0
GIF_NAME   = 'cruce_formaciones.gif'
STOP_DELAY = 2.0
T_FINAL    = 300.0   # 4 tramos largos -> más tiempo que el cruce único anterior

SAVE_DIR_DEFAULT = 'figuras/cruce_formaciones'

T_START      = 3.0
T_ROBOT_STEP = 1.5
T_AIRE       = T_START + 2 * N_ROBOTS * T_ROBOT_STEP + 1.0
T_CONTROL    = T_AIRE + 1.0
START_DELAY  = T_CONTROL - T_START + 2.0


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


def launch_setup(context, *args, **kwargs):

    directorio_guardado = LaunchConfiguration('directorio_guardado').perform(context)

    articubot_pkg  = get_package_share_directory('articubot_one')
    rsp_launch     = os.path.join(articubot_pkg, 'launch', 'rsp.launch.py')
    simulador_pkg  = get_package_share_directory('simulador')
    iso_camera_sdf = os.path.join(simulador_pkg, 'models', 'isometric_camera.sdf')

    actions = []

    # --- Cámara isométrica, siguiendo a la formación elegida ---
    if RECORD_GIF:
        ix, iy, iz   = ISO_SPAWN_XYZ
        ir, ip, iyaw = ISO_SPAWN_RPY
        actions.append(TimerAction(period=T_START, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', iso_camera_sdf,
                    '-entity', 'isometric_camera',
                    '-x', str(ix), '-y', str(iy), '-z', str(iz),
                    '-R', str(ir), '-P', str(ip), '-Y', str(iyaw),
                ],
                output='screen'
            )
        ]))

    # --- Grabador de GIF ---
    if RECORD_GIF:
        actions.append(TimerAction(period=T_AIRE, actions=[
            Node(
                package='simulador',
                executable='gif_recorder',
                name='gif_recorder',
                parameters=[{
                    'directorio_guardado': directorio_guardado,
                    'topico_imagen':       '/isometric_camera/image_raw',
                    'gif_name':            GIF_NAME,
                    'fps':                 GIF_FPS,
                    't_final':             T_FINAL,
                    'retardo_parada':      STOP_DELAY,
                    'apagado_automatico':  True,
                }],
                output='screen'
            )
        ]))

    # --- Nodo camera_orbit: sigue el centroide de la formación elegida ---
    if RECORD_GIF:
        topicos_odom = [f'/{ORBIT_FORMACION_SEGUIDA}_robot{i}/odom' for i in range(N_ROBOTS)]
        actions.append(TimerAction(period=T_AIRE, actions=[
            Node(
                package='simulador',
                executable='camera_orbit',
                name='camera_orbit',
                parameters=[{
                    'nombre_entidad':   'isometric_camera',
                    'topicos_odom':     topicos_odom,
                    't_final':          T_FINAL,
                    'radio':            ORBIT_RADIO,
                    'altura':           ORBIT_ALTURA,
                    'zoom_inicio':      ORBIT_ZOOM_INICIO,
                    'zoom_duracion':    ORBIT_ZOOM_DURACION,
                    'radio_zoom':       ORBIT_RADIO_ZOOM,
                    'altura_zoom':      ORBIT_ALTURA_ZOOM,
                    'congelar_al_zoom': ORBIT_CONGELAR_AL_ZOOM,
                    'grados_por_seg':   ORBIT_GRADOS_POR_SEG,
                }],
                output='screen'
            )
        ]))

    # --- Por cada formación: spawn de robots + vs_node + aire + consenso_bordeo ---
    for form_ns, info in FORMACIONES.items():

        robot_pos = _v_positions(N_ROBOTS, info['x0'], info['y0'], info['theta0'], ANGLE_V, D)

        topico_vs        = f'/{form_ns}/estructura_virtual'
        topico_vs_lista  = f'/{form_ns}/estructura_virtual_lista'
        topico_estados_tx = f'/{form_ns}/estados_robots_tx'

        # --- Estructura virtual de esta formación ---
        actions.append(TimerAction(period=T_START, actions=[
            Node(
                package='simulador',
                executable='vs_node',
                name='vs_node',
                namespace=form_ns,
                parameters=[{
                    'n_robots':       N_ROBOTS,
                    'angulo_v':       ANGLE_V,
                    'd':              D,
                    'waypoints':      info['waypoints'],
                    'v_max':          VS_VMAX,
                    'retardo_inicio': START_DELAY,
                    'en_bucle':       EN_BUCLE,
                    'wp_arranque':    WP_ARRANQUE,
                    'prefijo_entidad': f'{form_ns}_',
                    'topico_estructura_virtual':       topico_vs,
                    'topico_estructura_virtual_lista': topico_vs_lista,
                }],
                output='screen',
            )
        ]))

        # --- AIRE propio de esta formación ---
        actions.append(TimerAction(period=T_AIRE, actions=[
            Node(
                package='simulador',
                executable='aire',
                name='aire',
                namespace=form_ns,
                parameters=[{
                    'radio_vecinos':  RADIO_VECINOS,
                    'timeout_vecino': TIMEOUT_VECINO,
                    'topico_estados_robots_tx': topico_estados_tx,
                }],
                output='screen'
            )
        ]))

        # --- Robots de esta formación: IDs únicos (formA_robot0, ...) ---
        for i in range(N_ROBOTS):
            ns     = f'{form_ns}_robot{i}'
            x0, y0 = robot_pos[i]
            t_rsp  = T_START + (list(FORMACIONES).index(form_ns) * N_ROBOTS + i) * T_ROBOT_STEP
            color  = COLORES[i % len(COLORES)]

            actions.append(TimerAction(period=t_rsp, actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(rsp_launch),
                    launch_arguments={
                        'namespace':    ns,
                        'use_sim_time': 'false',
                        'color_robot':  color,
                    }.items()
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
                        '-Y', str(info['theta0']),
                    ],
                    output='screen'
                )
            ]))

            actions.append(TimerAction(period=T_CONTROL, actions=[
                Node(
                    package='control_nodes',
                    executable='consenso_bordeo_node',
                    name='consenso_bordeo',
                    namespace=ns,
                    parameters=[{
                        'n_robots':  N_ROBOTS,
                        'angulo_v':  ANGLE_V,
                        'd':         D,
                        'beta':      BETA,
                        'k1':        K1,
                        'k2':        K2,
                        'vmax':      VMAX_ROBOT,
                        'wmax':      WMAX_ROBOT,
                        'd_seguro':        D_SEGURO,
                        'd_influencia':    D_INFLUENCIA,
                        'xi':              XI,
                        'rp':              RP,
                        'n_rayos_usados':  N_RAYOS_USADOS,
                        'bordeo_umbral_velocidad': BORDEO_UMBRAL_VELOCIDAD,
                        'bordeo_tol_slot':         BORDEO_TOL_SLOT,
                        'margen_v_z':              MARGEN_V_Z,
                        'margen_direccion':        MARGEN_DIRECCION,
                        'rampa_reincorporacion':   RAMPA_REINCORPORACION,
                        'vs_umbral_movimiento':    VS_UMBRAL_MOVIMIENTO,
                        'topico_estructura_virtual':       topico_vs,
                        'topico_estructura_virtual_lista': topico_vs_lista,
                        'topico_estados_robots_tx':        topico_estados_tx,
                    }],
                    output='screen'
                )
            ]))

    # --- Marcador de bordeo: rastro rojo (entra) / verde (sale) en el piso ---
    actions.append(TimerAction(period=T_CONTROL, actions=[
        Node(
            package='simulador',
            executable='marcador_bordeo',
            name='marcador_bordeo',
            output='screen'
        )
    ]))

    # --- Gráficas: trayectoria de los 10 robots (ambas formaciones juntas) ---
    actions.append(TimerAction(period=T_AIRE, actions=[
        Node(
            package='simulador',
            executable='states_plotter_v2',
            name='states_plotter_v2',
            parameters=[{
                'directorio_guardado':          directorio_guardado,
                't_final':                     T_FINAL,
                'n_robots_esperados':           2 * N_ROBOTS,
                'solo_trayectoria':             True,
            }],
            output='screen'
        )
    ]))

    # --- pva_plotter: FVP de los 10 robots en una rejilla ---
    colores_str = ','.join(
        f'{form_ns}_robot{i}:{COLORES[i % len(COLORES)]}'
        for form_ns in FORMACIONES for i in range(N_ROBOTS)
    )
    actions.append(TimerAction(period=T_CONTROL, actions=[
        Node(
            package='simulador',
            executable='pva_plotter',
            name='pva_plotter',
            parameters=[{
                'vmax':            VMAX_ROBOT,
                'wmax':            WMAX_ROBOT,
                'n_rayos_usados':  N_RAYOS_USADOS,
                'colores_robots':  colores_str,
                'grabar_gif':      RECORD_GIF,
                'directorio_guardado': directorio_guardado,
                'gif_name':        'pva_evolution.gif',
                'fps_grabacion':   GIF_FPS,
                't_final':         T_FINAL,
                'retardo_parada':  STOP_DELAY - 0.5,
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

    return LaunchDescription([

        DeclareLaunchArgument('directorio_guardado',
            default_value=SAVE_DIR_DEFAULT,
            description='Directorio donde se guardan gifs/ y frames/'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()
        ),

        OpaqueFunction(function=launch_setup),

    ])
