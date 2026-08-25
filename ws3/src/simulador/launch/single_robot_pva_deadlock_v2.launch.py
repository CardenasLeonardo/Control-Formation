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


# ------------------------------------------------------------------
# Mismo escenario que single_robot_pva_deadlock.launch.py, pero con el
# pipeline V2 (navigate_waypoints_pva_v2): implementación fiel al paper
# de Ramírez & Zeghloul (Robotica 2001) — módulo "reaching the goal"
# (QP sobre el FVP) + módulo "boundary following" (restricción seguida
# = rayo de menor distancia, dirección fijada una vez al entrar en
# deadlock, vértice s_L/s_R por w máx/mín sobre el FVP completo, y
# salida cuando V(z) < V_block).
#
# Los módulos v1 (pva.py / deadlock.py) quedan intactos — este launch
# permite comparar ambos pipelines con el mismo escenario.
# ------------------------------------------------------------------

# Robot
ROBOT_X  =  0.0
ROBOT_Y  = -3.0
THETA_0  = math.pi / 2.0   # heading norte

# Pared original: 4m de ancho, centrada en x=1.0 — deja un hueco a la
# izquierda (x < -1.0) por el que el robot puede escapar rodeando.
WALL_X  = 1.0
WALL_Y  = 2.0

# (nombre, x, y, ancho_x, ancho_y) — solo el primer obstáculo.
OBSTACLES = [
    ('wall_0', WALL_X, WALL_Y, 4.0, 0.3),
]
OBSTACLE_Z = 0.5

WAYPOINTS = [0.0, 14.0]

# Rayos LIDAR usados por PVA (0 = todos los 360)
N_RAYS_USED = 36

# PVA
D_SAFE      = 0.5
D_INFLUENCE = 3.0
XI = 1.0   # escala del margen de velocidad permitido
RP = 0.25  # peso de w en la normal de cada restricción (B = RP * sin(angle))

VMAX = 0.5
WMAX = 0.5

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

# Encuadre de cámara: vista aérea (cenital)
CAMERA_X      = ROBOT_X
CAMERA_Y      = (ROBOT_Y + WALL_Y) / 2.0
CAMERA_HEIGHT = 8.0
CAMERA_PITCH  = math.pi / 2.0


# ------------------------------------------------------------------
# Nodos que dependen de directorio_guardado (resuelto en runtime)
# ------------------------------------------------------------------

def launch_setup(context, *args, **kwargs):

    directorio_guardado = LaunchConfiguration('directorio_guardado').perform(context)

    camera_sdf = os.path.join(
        get_package_share_directory('simulador'), 'models', 'overhead_camera.sdf'
    )

    actions = []

    if RECORD_GIF:
        actions.append(TimerAction(period=T_RSP, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', camera_sdf,
                    '-entity', 'overhead_camera',
                    '-x', str(CAMERA_X), '-y', str(CAMERA_Y), '-z', str(CAMERA_HEIGHT),
                    '-P', str(CAMERA_PITCH),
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
                    'gif_name':      'single_robot_pva_deadlock_v2.gif',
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

    # --- Navegación con PVA v2 (fiel al paper) ---
    actions.append(TimerAction(period=T_CONTROL, actions=[
        Node(
            package='control_nodes',
            executable='navigate_waypoints_pva_v2',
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
                'rp':             RP,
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
                'gif_name':    'single_robot_pva_deadlock_v2_fvp.gif',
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
                    'gif_name':     'single_robot_pva_deadlock_v2_combined.gif',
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

    obstacles_tmp_dir = tempfile.mkdtemp(prefix='pva_v2_obstacles_')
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
            default_value='figuras/single_robot_pva_deadlock_v2',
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
                    'use_sim_time': 'false'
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
