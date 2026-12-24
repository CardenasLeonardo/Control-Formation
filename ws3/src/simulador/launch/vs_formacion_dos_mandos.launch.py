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
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

# T-285: N_ROBOTS por defecto viene del YAML del panel de control si
# existe (mismo archivo que lee vs_node.py); 5 si no existe o está
# corrupto. Import protegido: si por algún motivo el paquete simulador no
# está en el PYTHONPATH al parsear el launch, N_ROBOTS cae en 5 como
# siempre en vez de que el launch falle por completo.
try:
    from simulador.config_panel import (
        leer_n_robots as _leer_n_robots_panel,
        leer_formacion_inicial as _leer_formacion_inicial_panel)
except ImportError:
    def _leer_n_robots_panel():
        return 5

    def _leer_formacion_inicial_panel():
        return 0


# ==================================================================
# TODOS LOS PARÁMETROS DE TUNING EN UN SOLO LUGAR
# Modifica aquí; el cuerpo del launch solo referencia estas constantes.
# ==================================================================

# ------------------------------------------------------------------
# Formación en V
# ------------------------------------------------------------------
N_ROBOTS = _leer_n_robots_panel()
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
# Trayectoria del centroide virtual (vs_node)
# ------------------------------------------------------------------
# Meta ÚNICA en (50, 0): la formación recorre una recta larga y se
# detiene. Ruta recta a propósito — aísla el bordeo del efecto de los
# giros. Con solo 2 waypoints la spline Catmull-Rom degenera en recta.
WAYPOINTS   = [0.0, 0.0, 50.0, 0.0]
WP_ARRANQUE = 0
EN_BUCLE    = False
VS_VMAX     = 0.5          # velocidad del centroide virtual (m/s)

# ------------------------------------------------------------------
# Obstáculos: cajas sobre la recta y = 0
# (nombre, x, y, ancho_x, ancho_y). El offset lateral (y) selecciona a
# qué robot(s) afecta. Slots de la V (THETA_0=0, ANGLE_V=pi/4, D=1):
#   robot0 (0.00, 0.00)  central
#   robot1 (-0.71, -0.71), robot2 (-1.41, -1.41)   brazo derecho (y<0)
#   robot3 (-0.71, +0.71), robot4 (-1.41, +1.41)   brazo izquierdo (y>0)
# Escalonadas en X para que los bordeos no coincidan.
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
# Se mantiene por compatibilidad con DeadlockV2, pero el criterio de
# salida real es DIRECCIÓN LIBRE (margen_direccion), no V(z) — con el
# slot en movimiento, V(z) < V_block puede bajar solo porque la meta se
# acercó, no porque el robot haya progresado bordeando.
MARGEN_V_Z              = 0.05
# Histéresis del criterio de dirección libre: margen algebraico exigido
# antes de aceptar que la dirección hacia el slot ya no está bloqueada
# por la restricción que se está bordeando (evita rebote al filo).
MARGEN_DIRECCION        = 0.0
RAMPA_REINCORPORACION   = 3.0    # s de rampa de beta (0 -> nominal) al salir

# El nodo no mueve los robots hasta que el centroide virtual se haya
# desplazado más que esto — evita el giro sobre el eje al inicio.
VS_UMBRAL_MOVIMIENTO = 0.05

# T-272: con el centroide controlado por mando, un giro puro en el sitio
# no desplaza (x_v, y_v), así que un umbral SOLO de traslación nunca
# arrancaría a los robots si Leona empieza girando. Se añade un umbral de
# rotación acumulada (rad) como condición alternativa: 0.2 rad ~= 11.5°,
# un giro claramente intencional del mando pero pequeño frente a una vuelta
# completa, elegido para que el arranque se sienta inmediato sin disparar
# por el ruido/zona muerta del stick.
VS_UMBRAL_ROTACION = 0.2

# ------------------------------------------------------------------
# AIRE (grafo de vecindad)
# ------------------------------------------------------------------
RADIO_VECINOS  = 15.0     # radio de percepción (m)
TIMEOUT_VECINO = 0.5      # s sin publicar antes de que AIRE olvide a un robot
                          # (así el que bordea sale del consenso de los demás)

# ------------------------------------------------------------------
# Cámara
# ------------------------------------------------------------------
# ORBIT_CAMERA=True -> isométrica siguiendo al grupo por la recta
# (camera_orbit, sin fases). False -> cenital fija (overhead_camera).
ORBIT_CAMERA = True

# Cenital fija (si ORBIT_CAMERA=False)
OVERHEAD_XYZ   = (25.0, 0.0, 20.0)
OVERHEAD_PITCH = 1.5708

# Isométrica siguiendo al grupo (camera_orbit)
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
# Grabación
# ------------------------------------------------------------------
RECORD_GIF = False   # T-295: Leona no quiere grabación en este escenario
GIF_FPS    = 10.0
GIF_NAME   = 'vs_formacion_bordeo.gif'
STOP_DELAY = 2.0
# Duración: recta de 50 m a VS_VMAX (~100 s) + retardo_inicio + margen de bordeos.
# T-296: duración ilimitada (Leona explora libremente con el mando, sin un
# tiempo fijo de experimento). states_plotter_v2 SÍ mata el proceso entero
# al llegar a t_final (guarda figuras finales y hace rclpy.shutdown()), así
# que se sube a un valor enorme (24 h) en vez de desactivarlo: sus gráficas
# en vivo de trayectoria y error siguen siendo útiles mientras se juega. Con
# RECORD_GIF=False (T-295), pva_plotter nunca ejecuta su rama de 'time' de
# cualquier forma (solo se activa si graba GIF), así que este valor no
# cambia su comportamiento, pero se deja igual de grande por consistencia.
T_FINAL    = 24 * 3600.0

SAVE_DIR_DEFAULT = 'figuras/vs_formacion_bordeo'

# ------------------------------------------------------------------
# T-306: robot intruso (real, diff_drive) con segundo mando
# ------------------------------------------------------------------
INTRUSO_ESCALA   = 3.5     # 3-4x el tamaño de un robot de la formación
INTRUSO_X0       = 20.0    # aparece sobre la recta de la formación (y=0)
INTRUSO_Y0       = -4.0    # a un lado, para no spawnear encima de un robot
INTRUSO_THETA0   = math.pi  # mirando hacia la formación
# T-309: topes de velocidad con rampa (RT/LT para lineal, LB/RB para
# angular), mismo mecanismo que vs_centroide_joystick/vmax_robot_joystick.
# *_BASE es el valor "muy lento" de siempre (T-306, sin tocar gatillos);
# *_TOPE es lo más agresivo que se puede poner con el gatillo a fondo —
# deliberadamente bajo frente a VMAX_ROBOT=1.0 (formación) para que el
# intruso siga siendo claramente más lento incluso a tope.
INTRUSO_V_MAX_BASE = 0.15   # m/s, igual que antes de T-309
INTRUSO_V_MAX_TOPE = 0.5    # m/s con RT a fondo
INTRUSO_RAMPA_V_MAX = 2.5   # s de base a tope a fondo
INTRUSO_W_MAX_BASE = 0.3    # rad/s, igual que antes de T-309
INTRUSO_W_MAX_TOPE = 1.0    # rad/s con RB sostenido
INTRUSO_RAMPA_W_MAX = 2.5   # s de base a tope sostenido
INTRUSO_PUERTO_UDP = 9002  # segundo mando (el de la formación usa 9001)
INTRUSO_TOPICO_JOY = '/joy2'
# T-310: tópicos ABSOLUTOS (con /) para que no se namespacen bajo
# 'intruso' igual que /joy2 — el panel_control los lee directo.
INTRUSO_TOPICO_VMAX = '/vmax_intruso'
INTRUSO_TOPICO_WMAX = '/wmax_intruso'

# ------------------------------------------------------------------
# Tiempos de arranque (derivados — normalmente no se tocan)
# ------------------------------------------------------------------
T_START      = 3.0
T_ROBOT_STEP = 1.5
T_AIRE       = T_START + N_ROBOTS * T_ROBOT_STEP + 1.0   # 11.5 s
T_CONTROL    = T_AIRE + 1.0                               # 12.5 s
START_DELAY  = T_CONTROL - T_START + 2.0                 # 11.5 s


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
# SDF de obstáculo (caja estática)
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
# Spawns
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

    # --- Obstáculos, escalonados ---
    obstacles_tmp_dir = tempfile.mkdtemp(prefix='vs_bordeo_obstacles_')
    for i, (name, ox, oy, sx, sy) in enumerate(OBSTACLES):
        sdf_path = os.path.join(obstacles_tmp_dir, f'{name}.sdf')
        with open(sdf_path, 'w') as f:
            f.write(_obstacle_sdf(name, sx, sy, OBSTACLE_Z * 2.0, OBS_COLOR))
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
    # T-277: en este launch la cámara isométrica la controla camara_joystick
    # (stick derecho + LB/RB), no camera_orbit (que giraría sola y competiría
    # por la misma entidad 'isometric_camera'). Se deja el spawn de la
    # cámara y el gif_recorder igual que en vs_formacion_bordeo.launch.py,
    # solo se omite este nodo.
    if False and RECORD_GIF and ORBIT_CAMERA:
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
                    # T-307: 'escala' es una LaunchConfiguration COMPARTIDA
                    # entre todos los IncludeLaunchDescription de
                    # rsp.launch.py en este proceso de launch (confirmado
                    # con un ros2 launch real: DeclareLaunchArgument NO
                    # re-declara/aisla el valor por include, solo fija un
                    # default si el nombre aún no existe en el contexto).
                    # Como el include del intruso (más abajo) SÍ pasa
                    # escala=3.5, sin esto los robots de la formación
                    # heredaban ese mismo valor en vez de su 1.0 esperado
                    # — por eso salían todos gigantes. Se pasa explícito
                    # en cada include para que cada uno fije el suyo.
                    'escala':       '1.0',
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

    # --- T-306: robot intruso (real, diff_drive, escalado) ---
    actions.append(TimerAction(period=T_START, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rsp_launch),
            launch_arguments={
                'namespace':    'intruso',
                'use_sim_time': 'false',
                'color_robot':  'gris',
                'escala':       str(INTRUSO_ESCALA),
            }.items()
        )
    ]))
    actions.append(TimerAction(period=T_START + 0.5, actions=[
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', '/intruso/robot_description',
                '-entity', 'intruso',
                '-x', str(INTRUSO_X0), '-y', str(INTRUSO_Y0), '-z', '0.1',
                '-Y', str(INTRUSO_THETA0),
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

    # --- pva_plotter: FVP de los N_ROBOTS en una rejilla, borde del panel
    #     = deadlock (naranja/verde), fondo del título = color del robot.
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
                'retardo_parada':  STOP_DELAY - 0.5,   # cierra antes que gif_recorder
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
                    # T-281: tope de velocidad del robot controlable en vivo
                    # con LB/RB (vmax_robot_joystick publica aquí).
                    'topico_vmax_robot':       '/vmax_robot',
                    'rampa_reincorporacion':   RAMPA_REINCORPORACION,
                    'vs_umbral_movimiento':    VS_UMBRAL_MOVIMIENTO,
                    'vs_umbral_rotacion':      VS_UMBRAL_ROTACION,
                    # T-284: formación en vivo con D-pad (formacion_selector_node).
                    'topico_formacion_index':  '/formacion_index',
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

        # T-287: permite excluir puente_mando cuando ya hay uno corriendo
        # (el panel_control lanza su propio puente_mando en Pantalla 1,
        # ANTES del botón "Lanzar", para poder navegar con el mando antes
        # de arrancar Gazebo; al lanzar, pasa con_puente_mando:=false para
        # no duplicar el bind del puerto UDP). Por defecto 'true': lanzar
        # este launch directamente (sin el panel) sigue funcionando igual
        # que siempre.
        DeclareLaunchArgument('con_puente_mando',
            default_value='true',
            description="'false' si ya hay un puente_mando corriendo "
                        "(p. ej. lanzado por panel_control, T-287)"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()
        ),

        # --- Puente de mando (T-269): UDP -> /joy. El script de Windows
        # (scripts/mando_xinput.ps1) se ejecuta aparte, en PowerShell; no
        # se duplica aquí. Ver documentacion/guia_mando_xbox.md.
        Node(
            package='simulador',
            executable='puente_mando',
            name='puente_mando',
            parameters=[{'puerto': 9001}],
            output='screen',
            condition=IfCondition(LaunchConfiguration('con_puente_mando')),
        ),

        # --- T-306: segundo puente de mando -> /joy2 (robot intruso).
        # Mismo nodo, segunda instancia: puerto UDP e topico de salida
        # distintos para no mezclarse con el mando de la formación.
        # El script de Windows correspondiente se lanza con
        # -IndiceMando 1 -Puerto 9002 (ver guia_mando_xbox.md, Fase 3).
        Node(
            package='simulador',
            executable='puente_mando',
            name='puente_mando_intruso',
            parameters=[{
                'puerto': INTRUSO_PUERTO_UDP,
                'topico_salida': INTRUSO_TOPICO_JOY,
            }],
            output='screen',
            condition=IfCondition(LaunchConfiguration('con_puente_mando')),
        ),

        # --- T-306: nodo de control del robot intruso (/joy2 -> cmd_vel) ---
        Node(
            package='simulador',
            executable='intruso_joystick',
            name='intruso_joystick',
            namespace='intruso',
            parameters=[{
                'v_max_base': INTRUSO_V_MAX_BASE,
                'v_max_tope': INTRUSO_V_MAX_TOPE,
                'rampa_v_max': INTRUSO_RAMPA_V_MAX,
                'w_max_base': INTRUSO_W_MAX_BASE,
                'w_max_tope': INTRUSO_W_MAX_TOPE,
                'rampa_w_max': INTRUSO_RAMPA_W_MAX,
                'topico_joy': INTRUSO_TOPICO_JOY,
                'topico_vmax_intruso': INTRUSO_TOPICO_VMAX,
                'topico_wmax_intruso': INTRUSO_TOPICO_WMAX,
            }],
            output='screen',
        ),

        # --- Estructura virtual, centroide controlado por mando (T-272) ---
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
                    'modo_centroide': 'joystick',
                    'joy_v_max':      0.4,
                    'joy_w_max':      0.3,
                    'joy_zona_muerta': 0.12,
                    # T-277: TODO el movimiento (avance y giro) con el stick
                    # IZQUIERDO únicamente. axes = [lx, ly, rx, ry, lt, rt];
                    # avance = ly (eje 1, vertical), giro = lx (eje 0,
                    # horizontal). El stick derecho queda libre para la
                    # cámara (camara_joystick).
                    'joy_eje_avance': 1,
                    'joy_eje_giro':   0,
                    'joy_invertir_avance': False,
                    'joy_invertir_giro':   True,   # T-280: giro invertido por defecto
                    'joy_timeout':    0.5,
                    # T-277/T-281: acelerador por gatillos LT/RT (ejes 4 y 5
                    # de /joy) del centroide de la Estructura Virtual.
                    # Subido en T-281: v_max_tope=0.9 m/s queda por debajo
                    # de VMAX_ROBOT=1.0 m/s (el límite físico de cada robot
                    # en este launch), dejando margen para que el consenso y
                    # el PVA absorban el error de seguimiento sin saturar
                    # sus propios comandos; v_max_base=0.4 m/s (velocidad en
                    # reposo, sin tocar gatillos) es más alta que antes
                    # (0.2) pero sigue siendo cómoda para maniobrar fino.
                    # Rampa de 2.5 s para ir de un extremo al otro a fondo.
                    'joy_v_max_base':  0.4,
                    'joy_v_max_tope':  0.9,
                    'joy_rampa_v_max': 2.5,
                    'joy_eje_lt': 4,
                    'joy_eje_rt': 5,
                    # T-284: formación en vivo con D-pad (formacion_selector_node)
                    # — las esferas siguen la misma formación que los robots.
                    'topico_formacion_index': '/formacion_index',
                }],
                output='screen',
            )
        ]),

        # T-295: Leona abandonó la cámara por mando (ver T-291) y apagó la
        # grabación (RECORD_GIF=False), por lo que la entidad
        # 'isometric_camera' ya no se spawnea en este launch; se retira
        # camara_joystick (T-277/T-281) para no dejarlo corriendo sin
        # entidad que mover. El nodo (camara_joystick_node.py) se conserva
        # en el paquete por si se retoma más adelante.

        # --- Tope de velocidad de los ROBOTS con LB/RB (T-281). Distinto
        # del acelerador del centroide (RT/LT, en vs_node de arriba):
        # vmax_base = VMAX_ROBOT actual del launch (1.0 m/s, sin tocar el
        # límite validado si no se usa el mando); vmax_tope = 2.0 m/s,
        # bastante más alto, para dar margen real de "turbo" sin dejar de
        # ser un valor que el PVA/control_law siguen manejando (se satura
        # igual que cualquier vmax fijo). Misma rampa que el acelerador del
        # centroide (2.5 s de un extremo al otro a fondo).
        Node(
            package='simulador',
            executable='vmax_robot_joystick',
            name='vmax_robot_joystick',
            parameters=[{
                'topico_vmax_robot': '/vmax_robot',
                'boton_subir': 5,   # RB
                'boton_bajar': 4,   # LB
                'vmax_base': VMAX_ROBOT,
                'vmax_tope': 2.0,
                'rampa': 2.5,
            }],
            output='screen',
        ),

        # --- T-284: selector de formación (V/hexágono/línea) con D-pad
        # izquierda/derecha. Solo en este launch (con mando); no se añade
        # a vs_formacion_bordeo.launch.py, que sigue siendo solo la V.
        Node(
            package='control_nodes',
            executable='formacion_selector_node',
            name='formacion_selector',
            parameters=[{
                'eje_dpad_x': 6,
                'topico_formacion_index': '/formacion_index',
                # T-287: formacion_inicial viene del YAML del panel si se
                # eligió ahí; 0 (V) si no existe o no se usó el panel.
                'formacion_inicial': _leer_formacion_inicial_panel(),
            }],
            output='screen',
        ),

        OpaqueFunction(function=launch_setup),

    ])
