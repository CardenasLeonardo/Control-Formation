# ==================================================================
# VARIANTE: robot con 4 LiDARs de 180° en los laterales (frontal,
# trasero, izq, der) en vez del LiDAR único de 360° centrado.
#
# Solo cambia:
#   - tipo_lidar='4x180' al incluir rsp.launch.py (spawnea lidar_4x.xacro
#     en vez de lidar.xacro).
#   - executable de navegación: navigate_waypoints_pva_v3_4lidar en vez
#     de navigate_waypoints_pva_v3 (se suscribe a los 4 topics scan_<lado>
#     y funde sus restricciones con PVAv2.apply_multi; ver
#     control_nodes/navigate_waypoints_pva_v3_4lidar.py).
#   - RP ya no se usa (era el brazo de palanca escalar del sensor
#     único) — los RP_i de los 4 sensores están fijos en
#     navigate_waypoints_pva_v3_4lidar._SENSORES_RP, coincidiendo con
#     las poses reales del xacro.
#
# Todo lo demás (waypoints, obstáculo, deadlock/salida, cámara,
# gráficas) es EXACTAMENTE igual que single_robot_pva_deadlock_v3.launch.py
# — no se tocó ese launch ni el robot de 360° original.
# ==================================================================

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



# Robot
ROBOT_X  =  0.0
ROBOT_Y  = -3.0
THETA_0  = math.pi / 2.0   # heading norte

# Obstáculo (nombre, x, y, ancho_x, ancho_y) 
WALL_X  = 1.0
WALL_Y  = 2.0
OBSTACLES = [
    ('wall_0', WALL_X, WALL_Y, 4.0, 0.3),
]
OBSTACLE_Z = 0.5

WAYPOINTS = [0.0, 5.0]

# Rayos LIDAR usados por PVA (0 = todos los 360)
N_RAYS_USED = 360

# PVA
D_SAFE      = 0.5
D_INFLUENCE = 3.0
XI = 1.0   # escala del margen de velocidad permitido
# RP escalar no aplica en esta variante: cada uno de los 4 sensores
# tiene su propio RP_i=(rp_x,rp_y,yaw), fijo en
# navigate_waypoints_pva_v3_4lidar._SENSORES_RP (debe coincidir con
# lidar_4x.xacro).
VMAX = 0.5
WMAX = 0.5

# Histéresis de salida del deadlock (anti-rebote)
MARGEN_V_Z = 2.0


# Tiempos
T_RSP       = 3.0
T_SPAWN_BOT = T_RSP + 0.5
T_SPAWN_OBS = T_RSP + 1.0
OBS_SPAWN_STEP = 0.2
T_CONTROL   = T_SPAWN_OBS + len(OBSTACLES) * OBS_SPAWN_STEP + 1.5

GOAL_TOPIC = '/robot0/meta_final_alcanzada'

# Grabación de GIF (cámara cenital) — se detiene sola al llegar a la meta
RECORD_GIF    = True
GIF_FPS       = 10.0
STOP_DELAY    = 2.0
T_FINAL       = 240.0
COMBINE_STOP_DELAY = STOP_DELAY - 0.5

# Encuadre de cámara: vista aérea (cenital), CENTRADA EN EL ORIGEN
# para orientarse fácil junto con las gráficas (que también usan el
# origen como referencia). horizontal_fov=1.3 rad (~74.5°) y sensor
# cuadrado (1280x1280) -> a esta altura el lado visible en el suelo
# es 2*h*tan(fov/2) ~ 15.2m, o sea ve desde (-7.6,-7.6) a (7.6,7.6).
CAMERA_X      = 0.0
CAMERA_Y      = 0.0
CAMERA_HEIGHT = 10.0
CAMERA_PITCH  = math.pi / 2.0


# ------------------------------------------------------------------
# Nodos que dependen de directorio_guardado (resuelto en runtime)
# ------------------------------------------------------------------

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
        # Cámara isométrica siguiendo al robot (camera_orbit): gira lento
        # con push-in al arrancar. Tramo (0,-3)->(0,5), ~8 m — radios más
        # amplios que en demo_pva (circuito 4x4 m).
        actions.append(TimerAction(period=T_RSP, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', iso_camera_sdf,
                    '-entity', 'isometric_camera',
                    '-x', '2.83', '-y', str(ROBOT_Y + 2.83), '-z', '4.5',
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
                    'gif_name':      'single_robot_pva_deadlock_v3_4lidar.gif',
                    'fps':           GIF_FPS,
                    'modo_parada':     'goal',
                    'topico_meta':    GOAL_TOPIC,
                    'retardo_parada':    STOP_DELAY,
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
                    'topicos_odom':  ['/robot0/odom'],
                    't_final':       T_FINAL,
                    'radio':          4.0,   # vista amplia inicial
                    'altura':         4.5,
                    'zoom_inicio':    0.0,
                    'zoom_duracion':  4.0,
                    'radio_zoom':     2.5,   # cerca, tras el push-in
                    'altura_zoom':    2.2,
                    'congelar_al_zoom': False,   # sigue girando lento el resto del tramo
                    'grados_por_seg': 6.0,
                }],
                output='screen'
            )
        ]))

    # --- Navegación con PVA v2 (fiel al paper), 4 LiDARs de 180° ---
    actions.append(TimerAction(period=T_CONTROL, actions=[
        Node(
            package='control_nodes',
            executable='navigate_waypoints_pva_v3_4lidar',
            name='navigate',
            namespace='robot0',
            parameters=[{
                'waypoints':    WAYPOINTS,
                'vmax':         VMAX,
                'wmax':         WMAX,
                'n_rayos_usados':  N_RAYS_USED,
                'en_bucle':         False,
                'd_seguro':       D_SAFE,
                'd_influencia':  D_INFLUENCE,
                'xi':             XI,
                'margen_v_z':     MARGEN_V_Z,
            }],
            output='screen'
        )
    ]))

    # --- Visualizador PVA en tiempo real ---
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
                'gif_name':    'single_robot_pva_deadlock_v3_4lidar_fvp.gif',
                'fps_grabacion':  GIF_FPS,
                'modo_parada':   'goal',
                'topico_meta':  GOAL_TOPIC,
                'retardo_parada':  STOP_DELAY,
                't_final':     T_FINAL,
                'n_rayos_usados': N_RAYS_USED,
            }],
            output='screen'
        )
    ]))

    # --- Gráfica de trayectoria ---
    actions.append(TimerAction(period=T_CONTROL, actions=[
        Node(
            package='simulador',
            executable='states_plotter_v2',
            name='states_plotter_v2',
            parameters=[{
                'directorio_guardado':          directorio_guardado,
                't_final':           T_FINAL,
                'n_robots_esperados': 1,
                'solo_trayectoria':   True,
                'modo_parada':         'goal',
                'topico_meta':        GOAL_TOPIC,
                'retardo_parada':        STOP_DELAY,
            }],
            output='screen'
        )
    ]))

    # --- GIF combinado ---
    if RECORD_GIF:
        actions.append(TimerAction(period=T_CONTROL, actions=[
            Node(
                package='simulador',
                executable='gif_combiner',
                name='gif_combiner',
                parameters=[{
                    'directorio_guardado':     directorio_guardado,
                    'gif_name':     'single_robot_pva_deadlock_v3_4lidar_combined.gif',
                    'fps':          GIF_FPS,
                    'modo_parada':    'goal',
                    'topico_meta':   GOAL_TOPIC,
                    'retardo_parada':   COMBINE_STOP_DELAY,
                    't_final':      T_FINAL,
                }],
                output='screen'
            )
        ]))

    return actions


# ------------------------------------------------------------------
# Launch description
# ------------------------------------------------------------------

def _obstacle_sdf(name, sx, sy, sz=1.0, color='0.8 0.2 0.2 1.0'):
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


def generate_launch_description():

    gazebo_launch = os.path.join(
        get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py'
    )
    world_path = os.path.join(
        get_package_share_directory('simulador'), 'worlds', 'demo.world'
    )
    articubot_pkg = get_package_share_directory('articubot_one')
    rsp_launch    = os.path.join(articubot_pkg, 'launch', 'rsp.launch.py')

    obstacles_tmp_dir = tempfile.mkdtemp(prefix='pva_v3_obstacles_')
    obstacle_sdf_paths = {}
    for name, ox, oy, sx, sy in OBSTACLES:
        path = os.path.join(obstacles_tmp_dir, f'{name}.sdf')
        with open(path, 'w') as f:
            f.write(_obstacle_sdf(name, sx, sy, OBSTACLE_Z * 2.0))
        obstacle_sdf_paths[name] = path

    obstacle_spawn_actions = []
    for i, (name, ox, oy, sx, sy) in enumerate(OBSTACLES):
        obstacle_spawn_actions.append(TimerAction(
            period=T_SPAWN_OBS + i * OBS_SPAWN_STEP,
            actions=[
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    arguments=[
                        '-file',   obstacle_sdf_paths[name],
                        '-entity', name,
                        '-x', str(ox),
                        '-y', str(oy),
                        '-z', str(OBSTACLE_Z),
                    ],
                    output='screen'
                )
            ]
        ))

    return LaunchDescription([

        DeclareLaunchArgument('directorio_guardado',
            default_value='figuras/single_robot_pva_deadlock_v3_4lidar',
            description='Directorio donde se guardan gifs/ y frames/'),

        # --- Gazebo ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()
        ),

        # --- Robot: robot_state_publisher ---
        TimerAction(period=T_RSP, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rsp_launch),
                launch_arguments={
                    'namespace': 'robot0',
                    'use_sim_time': 'false',
                    'tipo_lidar': '4x180',
                }.items()
            )
        ]),

        # --- Spawn robot ---
        TimerAction(period=T_SPAWN_BOT, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-topic', '/robot0/robot_description',
                    '-entity', 'robot0',
                    '-x', str(ROBOT_X),
                    '-y', str(ROBOT_Y),
                    '-z', '0.1',
                    '-Y', str(THETA_0),
                ],
                output='screen'
            )
        ]),

        # --- Spawn de obstáculos, escalonado ---
        *obstacle_spawn_actions,

        # --- Cámara + control v2 + plotters (dependen de directorio_guardado) ---
        OpaqueFunction(function=launch_setup),

    ])
