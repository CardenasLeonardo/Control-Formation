import os
import math
import tempfile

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
# Misma trayectoria del mosaico 3x3 que consenso_lider / vs_formacion
# (circuito perimetral en bucle), pero con obstáculos DISPERSOS por
# varias celdas del recorrido — algunos estáticos, algunos MÓVILES
# (vaivén senoidal vía obstaculo_movil_node) — para ver cómo el
# pipeline de bordeo (consenso_bordeo_node: consenso + PVA v2 +
# DeadlockV2 con reincorporación) reacciona en un recorrido largo y
# repetido, no solo en una recta aislada como vs_formacion_bordeo.
# ==================================================================

# ------------------------------------------------------------------
# Formación en V
# ------------------------------------------------------------------
N_ROBOTS = 5
ANGLE_V  = math.pi / 4
D        = 1.0
THETA_0  = 0.0

ROBOT_X = 0.0
ROBOT_Y = 0.0

COLORES = ['rojo', 'azul', 'naranja', 'morado', 'amarillo']

# ------------------------------------------------------------------
# Trayectoria del centroide virtual — mismo circuito perimetral de
# consenso_lider / vs_formacion, pero ESCALADO x2 (mosaico ±10 en vez
# de ±5): metas más separadas, más plano recorrido entre una y otra,
# más margen para que el bordeo se note sin que la formación esté
# maniobrando todo el tiempo.
#   arranque: (0,0)
#   circuito: (10,0) (10,10) (0,10) (-10,10) (-10,0) (-10,-10) (0,-10) (10,-10)
# ------------------------------------------------------------------
ESCALA_MOSAICO = 2.0   # factor sobre el mosaico original de ±5

WAYPOINTS = [
    0.0, 0.0,
    5.0, 0.0,
    5.0, 5.0,
    0.0, 5.0,
    -5.0, 5.0,
    -5.0, 0.0,
    -5.0, -5.0,
    0.0, -5.0,
    5.0, -5.0,
]
WAYPOINTS = [v * ESCALA_MOSAICO for v in WAYPOINTS]
WP_ARRANQUE = 1
EN_BUCLE    = True
VS_VMAX     = 0.5

# ------------------------------------------------------------------
# Obstáculos ESTÁTICOS: dispersos por varios tramos del circuito
# (posiciones escaladas x2 junto con el mosaico; tamaño de las cajas
# SIN escalar — el objetivo es más espacio libre entre obstáculos, no
# obstáculos más grandes).
# (nombre, x, y, ancho_x, ancho_y)
# ------------------------------------------------------------------
OBSTACLES_ESTATICOS = [
    ('caja_tramo_este',   5.0,  0.0, 0.8, 0.8),    # tramo (0,0)->(10,0)
    ('caja_tramo_norte',  10.0,  5.0, 0.8, 0.8),   # tramo (10,0)->(10,10)
    ('caja_esquina_no',  -6.0,  10.0, 1.0, 1.0),   # tramo (0,10)->(-10,10)
    ('caja_tramo_oeste', -10.0, -5.0, 0.8, 0.8),   # tramo (-10,0)->(-10,-10)
    ('caja_tramo_sur',    5.0, -10.0, 0.8, 0.8),   # tramo (0,-10)->(10,-10)
]

# ------------------------------------------------------------------
# Obstáculos MÓVILES: vaivén senoidal sobre un eje (posiciones y
# amplitudes escaladas x2 junto con el mosaico).
# (nombre, x_centro, y_centro, ancho_x, ancho_y, amplitud, eje, periodo)
# ------------------------------------------------------------------
OBSTACLES_MOVILES = [
    # Oscila en X cerca del origen, sobre el tramo de arranque (0,0)->(10,0).
    ('cubo_movil_3', 3.0,  0.0, 0.6, 0.6, 2.0, 'x', 14.0),
    # Cruza perpendicular al tramo (10,0)->(10,10): oscila en X sobre la
    # línea x=10, así entra y sale del camino de la formación.
    ('cubo_movil_1', 10.0,  3.0, 0.7, 0.7, 3.0, 'x', 16.0),
    # Oscila en Y sobre el tramo (-10,10)->(-10,0).
    ('cubo_movil_2', -10.0, 5.0, 0.7, 0.7, 3.0, 'y', 18.0),
]

OBSTACLE_Z     = 0.4      # altura de spawn (mitad del alto de la caja)
OBS_COLOR_FIJO  = '0.8 0.2 0.2 1.0'    # rojo — obstáculos estáticos
OBS_COLOR_MOVIL = '0.9 0.6 0.0 1.0'    # naranja — obstáculos móviles
T_SPAWN_OBS    = 2.0
OBS_SPAWN_STEP = 0.2
# Periodos casi duplicados respecto a la primera versión (6/8/10 -> 14/16/18)
# para un vaivén notablemente más lento; tasa de actualización subida a 30 Hz
# (igual al framerate típico de la cámara) para que el movimiento se vea
# fluido, sin saltos entre poses.
OBS_MOVIL_TASA = 30.0     # Hz de actualización de pose (obstaculo_movil_node)

# ------------------------------------------------------------------
# consenso_bordeo_node (ConsensusFormation + PVAv2 + DeadlockV2)
# ------------------------------------------------------------------
K1   = 1.0
K2   = 1.5
BETA = 2.0
VMAX_ROBOT = 1.0
WMAX_ROBOT = 1.0

D_SEGURO      = 0.5
D_INFLUENCIA  = 1.20
XI            = 1.0
RP            = 0.25
N_RAYOS_USADOS = 0

BORDEO_UMBRAL_VELOCIDAD = 0.05
BORDEO_TOL_SLOT         = 0.60
MARGEN_V_Z              = 0.05     # se mantiene por compatibilidad (no es el criterio real)
MARGEN_DIRECCION        = 0.0      # histéresis del criterio de dirección libre
RAMPA_REINCORPORACION   = 3.0

VS_UMBRAL_MOVIMIENTO = 0.05

# ------------------------------------------------------------------
# AIRE
# ------------------------------------------------------------------
RADIO_VECINOS  = 15.0
TIMEOUT_VECINO = 0.5

# ------------------------------------------------------------------
# Cámara: cenital fija sobre el centro del mosaico (el circuito es
# amplio y con obstáculos dispersos — más claro que la orbital aquí).
# ------------------------------------------------------------------
# horizontal_fov=1.3 rad, sensor cuadrado -> lado visible = 2*h*tan(fov/2).
# Con el mosaico a ±10m (± ~11m contando obstáculos en el borde), h=20
# cubre ±15.2m con margen cómodo (antes h=16 alcanzaba justo para ±5m).
OVERHEAD_XYZ   = (0.0, 0.0, 20.0)
OVERHEAD_PITCH = 1.5708

# ------------------------------------------------------------------
# Grabación
# ------------------------------------------------------------------
RECORD_GIF = True
GIF_FPS    = 10.0
GIF_NAME   = 'vs_formacion_obstaculos.gif'
STOP_DELAY = 2.0
T_FINAL    = 480.0   # circuito x2 de largo -> más tiempo para varias vueltas

SAVE_DIR_DEFAULT = 'figuras/vs_formacion_obstaculos'

# ------------------------------------------------------------------
# Tiempos de arranque
# ------------------------------------------------------------------
T_START      = 3.0
T_ROBOT_STEP = 1.5
T_AIRE       = T_START + N_ROBOTS * T_ROBOT_STEP + 1.0
T_CONTROL    = T_AIRE + 1.0
START_DELAY  = T_CONTROL - T_START + 2.0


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


def _obstacle_sdf(name, sx, sy, sz, color):
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="col">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
      </collision>
      <visual name="vis">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


def launch_setup(context, *args, **kwargs):

    directorio_guardado = LaunchConfiguration('directorio_guardado').perform(context)

    articubot_pkg  = get_package_share_directory('articubot_one')
    rsp_launch     = os.path.join(articubot_pkg, 'launch', 'rsp.launch.py')
    simulador_pkg  = get_package_share_directory('simulador')
    camera_sdf     = os.path.join(simulador_pkg, 'models', 'overhead_camera.sdf')

    robot_pos = _v_positions(N_ROBOTS, ROBOT_X, ROBOT_Y, THETA_0, ANGLE_V, D)

    actions = []

    # --- Obstáculos ESTÁTICOS ---
    obstacles_tmp_dir = tempfile.mkdtemp(prefix='vs_obstaculos_fijos_')
    for i, (name, ox, oy, sx, sy) in enumerate(OBSTACLES_ESTATICOS):
        sdf_path = os.path.join(obstacles_tmp_dir, f'{name}.sdf')
        with open(sdf_path, 'w') as f:
            f.write(_obstacle_sdf(name, sx, sy, OBSTACLE_Z * 2.0, OBS_COLOR_FIJO))
        actions.append(TimerAction(
            period=T_SPAWN_OBS + i * OBS_SPAWN_STEP,
            actions=[
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    arguments=[
                        '-file',   sdf_path,
                        '-entity', name,
                        '-x', str(ox), '-y', str(oy), '-z', str(OBSTACLE_Z),
                    ],
                    output='screen'
                )
            ]
        ))

    # --- Obstáculos MÓVILES: se spawnean igual que los fijos (mismo SDF de
    # caja estática — 'static' de Gazebo solo bloquea la física, no impide
    # que obstaculo_movil_node los reposicione a mano vía set_entity_state).
    t_spawn_moviles = T_SPAWN_OBS + len(OBSTACLES_ESTATICOS) * OBS_SPAWN_STEP
    for i, (name, cx, cy, sx, sy, amp, eje, periodo) in enumerate(OBSTACLES_MOVILES):
        sdf_path = os.path.join(obstacles_tmp_dir, f'{name}.sdf')
        with open(sdf_path, 'w') as f:
            f.write(_obstacle_sdf(name, sx, sy, OBSTACLE_Z * 2.0, OBS_COLOR_MOVIL))
        actions.append(TimerAction(
            period=t_spawn_moviles + i * OBS_SPAWN_STEP,
            actions=[
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    arguments=[
                        '-file',   sdf_path,
                        '-entity', name,
                        '-x', str(cx), '-y', str(cy), '-z', str(OBSTACLE_Z),
                    ],
                    output='screen'
                )
            ]
        ))

    # --- Nodo que anima los obstáculos móviles ---
    if OBSTACLES_MOVILES:
        obstaculos_param = ';'.join(
            f'{name}:{cx}:{cy}:{OBSTACLE_Z}:{amp}:{eje}:{periodo}'
            for name, cx, cy, sx, sy, amp, eje, periodo in OBSTACLES_MOVILES
        )
        actions.append(TimerAction(period=t_spawn_moviles + 1.0, actions=[
            Node(
                package='simulador',
                executable='obstaculo_movil',
                name='obstaculo_movil',
                parameters=[{
                    'obstaculos':          obstaculos_param,
                    'tasa_actualizacion':  OBS_MOVIL_TASA,
                }],
                output='screen'
            )
        ]))

    # --- Cámara: cenital fija ---
    if RECORD_GIF:
        ox, oy, oz = OVERHEAD_XYZ
        actions.append(TimerAction(period=T_START, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', camera_sdf,
                    '-entity', 'overhead_camera',
                    '-x', str(ox), '-y', str(oy), '-z', str(oz),
                    '-P', str(OVERHEAD_PITCH),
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
                    'topico_imagen':       '/overhead_camera/image_raw',
                    'gif_name':            GIF_NAME,
                    'fps':                 GIF_FPS,
                    't_final':             T_FINAL,
                    'retardo_parada':      STOP_DELAY,
                    'apagado_automatico':  True,
                }],
                output='screen'
            )
        ]))

    # --- Spawn staggered de cada robot ---
    for i in range(N_ROBOTS):
        ns     = f'robot{i}'
        x0, y0 = robot_pos[i]
        t_rsp  = T_START + i * T_ROBOT_STEP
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
            parameters=[{
                'radio_vecinos':  RADIO_VECINOS,
                'timeout_vecino': TIMEOUT_VECINO,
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

    # --- Gráficas: trayectoria + error de formación ---
    actions.append(TimerAction(period=T_AIRE, actions=[
        Node(
            package='simulador',
            executable='states_plotter_v2',
            name='states_plotter_v2',
            parameters=[{
                'directorio_guardado':          directorio_guardado,
                't_final':                     T_FINAL,
                'n_robots_esperados':           N_ROBOTS,
                'error_vs_estructura_virtual':  True,
                'angulo_v_formacion':           ANGLE_V,
                'd_formacion':                 D,
            }],
            output='screen'
        )
    ]))

    # --- pva_plotter: FVP de los N_ROBOTS en una rejilla ---
    colores_str = ','.join(f'robot{i}:{COLORES[i % len(COLORES)]}'
                           for i in range(N_ROBOTS))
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

    # --- consenso_bordeo_node por robot ---
    for i in range(N_ROBOTS):
        ns = f'robot{i}'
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

        # --- Estructura virtual ---
        TimerAction(period=T_START, actions=[
            Node(
                package='simulador',
                executable='vs_node',
                name='vs_node',
                parameters=[{
                    'n_robots':       N_ROBOTS,
                    'angulo_v':       ANGLE_V,
                    'd':              D,
                    'waypoints':      WAYPOINTS,
                    'v_max':          VS_VMAX,
                    'retardo_inicio': START_DELAY,
                    'en_bucle':       EN_BUCLE,
                    'wp_arranque':    WP_ARRANQUE,
                }],
                output='screen',
            )
        ]),

        OpaqueFunction(function=launch_setup),

    ])
