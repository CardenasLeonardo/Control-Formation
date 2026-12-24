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
# TODOS LOS PARÁMETROS DE TUNING EN UN SOLO LUGAR
# Heredados del vs_formacion_bordeo.launch.py — sin cambios para la
# parte de formación+bordeo. Solo se añaden los nuevos parámetros
# de la capa de meta-consenso de SVs (marcados con [NUEVO]).
# Modifica aquí; el cuerpo del launch solo referencia estas constantes.
# ==================================================================

# ------------------------------------------------------------------
# Formación en V — idéntico al vs_formacion_bordeo.launch.py
# ------------------------------------------------------------------
N_ROBOTS = 5
ANGLE_V  = math.pi / 4     # apertura de la V (rad)
D        = 1.0             # separación entre robots en cada brazo (m)
THETA_0  = 0.0             # heading inicial de todos los robots (este)

# Origen de la formación y del centroide virtual
ROBOT_X = 0.0
ROBOT_Y = 0.0
VS_X = ROBOT_X
VS_Y = ROBOT_Y

# Color por robot (índice = robotN). Ver robot_core.xacro:
#   rojo|azul|naranja|morado|amarillo|verde|gris
COLORES = ['rojo', 'azul', 'naranja', 'morado', 'amarillo']

# ------------------------------------------------------------------
# Trayectoria del centroide virtual (vs_node) — idéntica al original
# ------------------------------------------------------------------
# Meta ÚNICA en (50, 0): la formación recorre una recta larga y se
# detiene. Ruta recta a propósito — aísla el bordeo del efecto de los
# giros. Con solo 2 waypoints la spline Catmull-Rom degenera en recta.
WAYPOINTS   = [0.0, 0.0, 50.0, 0.0]
WP_ARRANQUE = 0
EN_BUCLE    = False
VS_VMAX     = 0.5          # velocidad del centroide virtual (m/s)

# ------------------------------------------------------------------
# Obstáculos: idénticos al vs_formacion_bordeo.launch.py
# ------------------------------------------------------------------
OBSTACLES = [
    ('caja_1',      15.0,  1.7, 1.5, 1.5),   # brazo izquierdo: robot3 + robot4
    ('caja_2',      30.0, -1.7, 1.5, 1.5),   # brazo derecho: robot1 + robot2
    # Caja pequeña MUY afuera del brazo izquierdo (y ∈ [1.9, 2.7]) — solo
    # cae en la trayectoria de robot4 (slot y≈1.41), no de robot3 (y≈0.71).
    ('caja_solo_r4', 42.0, 2.3, 0.8, 0.8),
]
OBSTACLE_Z     = 0.5      # altura de spawn (mitad del alto de la caja)
OBS_COLOR      = '0.8 0.2 0.2 1.0'   # rgba del obstáculo
T_SPAWN_OBS    = 2.0
OBS_SPAWN_STEP = 0.2

# ------------------------------------------------------------------
# consenso_bordeo_node (ConsensusFormation + PVAv2 + DeadlockV2)
# — todo idéntico al vs_formacion_bordeo.launch.py original
# ------------------------------------------------------------------
# Ganancias de la ley de control polar y consenso
K1   = 1.0                # ganancia lineal
K2   = 1.5                # ganancia angular
BETA = 2.0                # atracción al slot (0 durante el bordeo, rampa al salir)
VMAX_ROBOT = 1.0          # velocidad lineal máx del robot (m/s)
WMAX_ROBOT = 1.0          # velocidad angular máx del robot (rad/s)

# PVA v2 (mismo pipeline que navigate_waypoints_pva_v3)
D_SEGURO      = 0.7      # distancia de parada dura ante obstáculo (m)
D_INFLUENCIA  = 1.20      # distancia a la que empieza a frenar/reaccionar (m)
XI            = 1.0       # escala del margen de velocidad permitido
RP            = 0.25      # peso de w en la normal de cada restricción
N_RAYOS_USADOS = 0        # 0 = usar los 360 rayos del LiDAR

# Bordeo (DeadlockV2)
BORDEO_UMBRAL_VELOCIDAD = 0.05   # ‖u*‖ por debajo de esto -> declara bloqueo
BORDEO_TOL_SLOT         = 0.60   # radio (m) alrededor del slot para "llegué"
MARGEN_V_Z              = 0.05
MARGEN_DIRECCION        = 0.0
RAMPA_REINCORPORACION   = 3.0    # s de rampa de beta (0 -> nominal) al salir

# El nodo no mueve los robots hasta que el centroide virtual se haya
# desplazado más que esto — evita el giro sobre el eje al inicio.
VS_UMBRAL_MOVIMIENTO = 0.05

# ------------------------------------------------------------------
# AIRE (grafo de vecindad) — idéntico al original
# ------------------------------------------------------------------
RADIO_VECINOS  = 15.0     # radio de percepción (m)
TIMEOUT_VECINO = 0.5      # s sin publicar antes de que AIRE olvide a un robot

# ------------------------------------------------------------------
# Cámara — idéntica al original (isométrica orbitando)
# ------------------------------------------------------------------
ORBIT_CAMERA = True

OVERHEAD_XYZ   = (25.0, 0.0, 20.0)
OVERHEAD_PITCH = 1.5708

ISO_SPAWN_XYZ  = (-4.0, 4.0, 4.0)      # pose isométrica de arranque
ISO_SPAWN_RPY  = (0.0, 0.5236, -2.356194)
ORBIT_RADIO         = 8.0
ORBIT_ALTURA        = 6.0
ORBIT_ZOOM_INICIO   = 0.0
ORBIT_ZOOM_DURACION = 5.0
ORBIT_RADIO_ZOOM    = 6.0
ORBIT_ALTURA_ZOOM   = 4.5
ORBIT_GRADOS_POR_SEG = 4.0
ORBIT_CONGELAR_AL_ZOOM = False   # el grupo se traslada: seguir orbitando

# ------------------------------------------------------------------
# Grabación — idéntica al original
# ------------------------------------------------------------------
RECORD_GIF = True
GIF_FPS    = 10.0
GIF_NAME   = 'vs_formacion_bordeo_meta_consenso.gif'
STOP_DELAY = 2.0
T_FINAL    = 180.0

SAVE_DIR_DEFAULT = 'figuras/vs_formacion_bordeo_meta_consenso'

# ------------------------------------------------------------------
# [NUEVO] Parámetros del meta-consenso de SVs
# ------------------------------------------------------------------
# Ganancia del consenso entre SVs privadas (0 = sin consenso, 1 = full)
K_CONSENSO_SV = 0.3        # [NUEVO] ganancia de fusión de SVs vecinas
CONFIANZA_INICIAL = 1.0   # [NUEVO] confianza inicial en la SV real
RADIO_FUSION_SV = 5.0     # [NUEVO] radio para considerar a un robot como vecino SV

# Visualización de SVs en el overlay
MOSTRAR_SV_REAL = True     # [NUEVO] dibujar la VS real (dorado)
MOSTRAR_SV_PRIVADAS = True  # [NUEVO] dibujar las SVs privadas de cada robot
MOSTRAR_SV_CONSENSUADAS = True  # [NUEVO] dibujar las SVs consensuadas
RADIO_SV_REAL = 0.6        # [NUEVO] radio de la esfera de la VS real (m)
RADIO_SV_PRIVADA = 0.4    # [NUEVO] radio de las SVs privadas (m)
RADIO_SV_CONSENSUADA = 0.5  # [NUEVO] radio de las SVs consensuadas (m)

# Tiempos de arranque (derivados — idénticos al original)
T_START      = 3.0
T_ROBOT_STEP = 1.5
T_AIRE       = T_START + N_ROBOTS * T_ROBOT_STEP + 1.0   # 11.5 s
T_CONTROL    = T_AIRE + 1.0                               # 12.5 s
START_DELAY  = T_CONTROL - T_START + 2.0                 # 11.5 s


# ------------------------------------------------------------------
# Posiciones iniciales en V — idéntica al original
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
# SDF de obstáculo (caja estática) — idéntico al original
# ------------------------------------------------------------------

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


# ------------------------------------------------------------------
# Spawns — ampliado con nodos de meta-consenso de SVs
# ------------------------------------------------------------------

def launch_setup(context, *args, **kwargs):

    directorio_guardado = LaunchConfiguration('directorio_guardado').perform(context)

    articubot_pkg  = get_package_share_directory('articubot_one')
    rsp_launch     = os.path.join(articubot_pkg, 'launch', 'rsp.launch.py')
    simulador_pkg  = get_package_share_directory('simulador')
    camera_sdf     = os.path.join(simulador_pkg, 'models', 'overhead_camera.sdf')
    iso_camera_sdf = os.path.join(simulador_pkg, 'models', 'isometric_camera.sdf')

    robot_pos = _v_positions(N_ROBOTS, ROBOT_X, ROBOT_Y, THETA_0, ANGLE_V, D)

    actions = []

    # ==================================================================
    # [NUEVO] Obstáculos de overlay SV — esferas temporales para
    # visualizar las SVs. NO afectan la física.
    # ==================================================================
    # Se crean archivos SDF temporales para las esferas de overlay SV.
    # No se spawnean como entidades físicas — solo se usan para generar
    # los overlays en el visualizador.

    # --- Cámara: cenital fija ---
    if RECORD_GIF and not ORBIT_CAMERA:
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

    # --- Cámara: isométrica siguiendo al grupo ---
    if RECORD_GIF and ORBIT_CAMERA:
        ix, iy, iz    = ISO_SPAWN_XYZ
        ir, ip, iyaw  = ISO_SPAWN_RPY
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
        gif_topico = ('/isometric_camera/image_raw' if ORBIT_CAMERA
                      else '/overhead_camera/image_raw')
        actions.append(TimerAction(period=T_AIRE, actions=[
            Node(
                package='simulador',
                executable='gif_recorder',
                name='gif_recorder',
                parameters=[{
                    'directorio_guardado': directorio_guardado,
                    'topico_imagen':       gif_topico,
                    'gif_name':            GIF_NAME,
                    'fps':                 GIF_FPS,
                    't_final':             T_FINAL,
                    'retardo_parada':      STOP_DELAY,
                    'apagado_automatico':  True,
                }],
                output='screen'
            )
        ]))

    # --- Nodo camera_orbit ---
    if RECORD_GIF and ORBIT_CAMERA:
        topicos_odom = [f'/robot{i}/odom' for i in range(N_ROBOTS)]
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

    # --- consenso_bordeo_node por robot (TODO IDÉNTICO AL ORIGINAL) ---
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
                    # PVA v2
                    'd_seguro':        D_SEGURO,
                    'd_influencia':    D_INFLUENCIA,
                    'xi':              XI,
                    'rp':              RP,
                    'n_rayos_usados':  N_RAYOS_USADOS,
                    # Bordeo (DeadlockV2)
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

    # ==================================================================
    # [NUEVO] Nodos de meta-consenso de SVs (por robot)
    # ==================================================================

    # sv_local_node: cada robot publica su SV privada
    for i in range(N_ROBOTS):
        ns = f'robot{i}'
        color = COLORES[i % len(COLORES)]
        actions.append(TimerAction(period=T_CONTROL, actions=[
            Node(
                package='simulador',
                executable='sv_local_node',
                name='sv_local',
                namespace=ns,
                parameters=[{
                    'color_robot': color,
                    'topico_estructura_virtual': '/estructura_virtual',
                    'topico_estructura_virtual_lista': '/estructura_virtual_lista',
                }],
                output='screen'
            )
        ]))

    # sv_consenso_node: cada robot hace meta-consenso con sus vecinos
    for i in range(N_ROBOTS):
        ns = f'robot{i}'
        actions.append(TimerAction(period=T_CONTROL, actions=[
            Node(
                package='simulador',
                executable='sv_consenso_node',
                name='sv_consenso',
                namespace=ns,
                parameters=[{
                    'n_robots':             N_ROBOTS,
                    'k_consenso_sv':        K_CONSENSO_SV,
                    'confianza_inicial':    CONFIANZA_INICIAL,
                    'radio_fusion_sv':      RADIO_FUSION_SV,
                    'topico_estructura_virtual': '/estructura_virtual',
                    'topico_estados_robots_tx': '/estados_robots_tx',
                    'topico_sv_local_base': '/sv_local',
                }],
                output='screen'
            )
        ]))

    # sv_visualizer_overlay: visualiza todas las SVs como esferas translúcidas
    actions.append(TimerAction(period=T_AIRE, actions=[
        Node(
            package='simulador',
            executable='sv_visualizer_overlay',
            name='sv_visualizer_overlay',
            parameters=[{
                'n_robots':                    N_ROBOTS,
                'directorio_guardado':         directorio_guardado,
                'save_dir_overlay':            'overlay_sv',
                'fps':                         GIF_FPS,
                't_final':                     T_FINAL,
                'apagado_automatico':          False,
                # Visualización
                'mostrar_sv_real':             MOSTRAR_SV_REAL,
                'mostrar_sv_privadas':         MOSTRAR_SV_PRIVADAS,
                'mostrar_sv_consensuadas':     MOSTRAR_SV_CONSENSUADAS,
                'radio_sv_real':               RADIO_SV_REAL,
                'radio_sv_privada':            RADIO_SV_PRIVADA,
                'radio_sv_consensuada':        RADIO_SV_CONSENSUADA,
                'sv_real_color':               'dorado',
                'colores_robots':              colores_str,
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
            default_value=SAVE_DIR_DEFAULT,
            description='Directorio donde se guardan gifs/ y frames/'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()
        ),

        # --- Estructura virtual (idéntica al original) ---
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
