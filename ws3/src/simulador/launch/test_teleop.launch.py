import os
import math
import tempfile

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


# ------------------------------------------------------------------
# Mismo escenario (robot + curso de obstáculos) que
# single_robot_pva_deadlock.launch.py, pero SIN control automático: el
# nodo navigate_teleop_pva corre el pipeline COMPLETO (control nominal
# hacia META + PVA + Deadlock, igual que el nodo real) y lo publica
# para pva_plotter, pero NO inyecta el comando resultante a cmd_vel —
# el robot se mueve solo con lo que vos le mandes desde
# teleop_twist_keyboard, lanzado aparte en otra terminal:
#
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard \
#       --ros-args -r cmd_vel:=/robot0/cmd_vel
#
# Al declarar una meta real, distance_to_goal deja de ser None, así
# que el criterio de entrada a deadlock ya no confunde "el robot está
# quieto porque nadie le pidió moverse" con un atasco genuino.
#
# Sin grabación de GIF ni criterio de parada — la simulación queda
# corriendo hasta que la cierres a mano (Ctrl+C).
# ------------------------------------------------------------------

# Robot
ROBOT_X  =  0.0
ROBOT_Y  = -3.0
THETA_0  = math.pi / 2.0   # heading norte

# Mismo curso de obstáculos que single_robot_pva_deadlock.launch.py.
WALL_X  = 1.0
WALL_Y  = 2.0

OBSTACLES = [
    ('wall_0', WALL_X, WALL_Y, 4.0, 0.3),
    ('obs_1', -2.5, 4.0,  1.0, 1.0),
    ('obs_2',  2.2, 4.6,  0.8, 1.6),
    ('obs_3', -1.0, 6.0,  1.4, 0.6),
    ('obs_4',  3.0, 7.0,  0.6, 0.6),
    ('obs_5', -3.2, 7.8,  0.6, 2.4),
    ('obs_6',  0.5, 9.0,  2.2, 0.5),
    ('obs_7', -1.6, 10.4, 1.0, 1.0),
    ('obs_8',  2.0, 11.4, 0.7, 0.7),
    ('obs_9', -0.3, 12.6, 1.8, 0.5),
]
OBSTACLE_Z = 0.5

# Rayos LIDAR usados por PVA (0 = todos los 360)
N_RAYS_USED = 6

# PVA — mismos valores que single_robot_pva_deadlock.launch.py.
D_SAFE      = 1.0
D_INFLUENCE = 3.0
XI = 1.0   # escala del margen de velocidad permitido (ver build_constraints en pva.py)
RP = 0.25  # peso de w en la normal de cada restricción (B = RP * sin(angle))

VMAX = 0.5
WMAX = 0.5

# Meta declarada — el pipeline PVA+Deadlock corre calculando u_ref real
# hacia esta meta (mismo control nominal que el nodo real), pero el
# comando resultante NO se aplica a cmd_vel — el robot se mueve solo
# con lo que le mandes desde teleop_twist_keyboard.
META = [0.0, 14.0]

# Tiempos
T_RSP       = 3.0
T_SPAWN_BOT = T_RSP + 0.5
T_SPAWN_OBS = T_RSP + 1.0   # primer obstáculo; el resto se escalona 0.2s c/u
OBS_SPAWN_STEP = 0.2
T_CONTROL   = T_SPAWN_OBS + len(OBSTACLES) * OBS_SPAWN_STEP + 1.5


def _obstacle_sdf(name, sx, sy, sz=1.0, color='0.8 0.2 0.2 1.0'):
    # Misma caja estática que single_robot_pva_deadlock.launch.py.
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

    obstacles_tmp_dir = tempfile.mkdtemp(prefix='pva_teleop_obstacles_')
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

        # --- Spawn de todos los obstáculos, escalonado ---
        *obstacle_spawn_actions,

        # --- Observador PVA + Deadlock, SIN publicar cmd_vel — maneje
        # el robot con teleop_twist_keyboard aparte, ver comentario
        # arriba del archivo. ---
        TimerAction(period=T_CONTROL, actions=[
            Node(
                package='control_nodes',
                executable='navigate_teleop_pva',
                name='navigate_teleop',
                namespace='robot0',
                parameters=[{
                    'vmax':         VMAX,
                    'wmax':         WMAX,
                    'n_rayos_usados':  N_RAYS_USED,
                    'd_seguro':       D_SAFE,
                    'd_influencia':  D_INFLUENCE,
                    'xi':             XI,
                    'rp':             RP,
                    'meta':         META,
                }],
                output='screen'
            )
        ]),

        # --- Visualizador PVA en tiempo real (polígono FVP + vértice
        # elegido) — sin grabar GIF ni criterio de parada, queda
        # corriendo hasta que cierres el launch. ---
        TimerAction(period=T_CONTROL, actions=[
            Node(
                package='simulador',
                executable='pva_plotter',
                name='pva_plotter',
                parameters=[{
                    'vmax':        VMAX,
                    'wmax':        WMAX,
                    'grabar_gif':  False,
                    'n_rayos_usados': N_RAYS_USED,
                }],
                output='screen'
            )
        ]),

    ])
