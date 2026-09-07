import os
import math

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    OpaqueFunction, TimerAction
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

# Posición de spawn del líder — inicio y cierre de la trayectoria por defecto
LEADER_X = 0.0
LEADER_Y = 0.0

# Cámara por vueltas (camera_lap_switch): un modo de encuadre por vuelta del
# líder al mosaico, cambiando con cada cierre de circuito
# (evento /robot0/meta_final_alcanzada). Guion:
#   vuelta 1: SIGUIENDO al grupo (isométrica orbitándolo)
#   vuelta 2: AÉREA FIJA (encuadra todo el circuito)
#   vuelta 3+: SIGUIENDO al grupo otra vez
# Poner en False para volver a la cenital fija de siempre.
LAP_SWITCH_CAMERA = True

# Centro del encuadre aéreo (normalmente el centro del mosaico 3x3).
MOSAICO_CENTRO = (0.0, 0.0)


def compute_initial_positions(n, id_lider, angulo_v, d):
    """
    Posiciones iniciales en formación V con theta_leader=0 (líder mirando al este).
    Líder en (LEADER_X, LEADER_Y). Seguidores en sus anclas virtuales:
    r_i = R(θ_L ± angulo_v) * [-k*d, 0].
    """

    n_followers = n - 1
    n_left  = n_followers // 2
    n_right = n_followers - n_left

    def rot(theta, vx, vy):
        c, s = math.cos(theta), math.sin(theta)
        return c * vx - s * vy, s * vx + c * vy

    leader_num = int(id_lider.replace('robot', ''))
    positions  = {leader_num: (LEADER_X, LEADER_Y)}

    idx = 1
    for k in range(1, n_left + 1):
        rx, ry = rot(angulo_v, -k * d, 0.0)
        positions[idx] = (round(LEADER_X + rx, 4), round(LEADER_Y + ry, 4))
        idx += 1

    for k in range(1, n_right + 1):
        rx, ry = rot(-angulo_v, -k * d, 0.0)
        positions[idx] = (round(LEADER_X + rx, 4), round(LEADER_Y + ry, 4))
        idx += 1

    return positions


def launch_setup(context, *args, **kwargs):

    n             = int(LaunchConfiguration('n_robots').perform(context))
    R             = float(LaunchConfiguration('radio_vecinos').perform(context))
    id_lider     = LaunchConfiguration('id_lider').perform(context)
    angulo_v       = float(LaunchConfiguration('angulo_v').perform(context))
    d             = float(LaunchConfiguration('d').perform(context))
    waypoints_str = LaunchConfiguration('waypoints').perform(context)
    t_final       = float(LaunchConfiguration('t_final').perform(context))
    directorio_guardado      = LaunchConfiguration('directorio_guardado').perform(context)
    grabar_gif    = LaunchConfiguration('grabar_gif').perform(context).lower() == 'true'
    camera_height = float(LaunchConfiguration('camera_height').perform(context))
    gif_fps       = float(LaunchConfiguration('gif_fps').perform(context))
    waypoints     = [float(v) for v in waypoints_str.split(',')]

    init_pos = compute_initial_positions(n, id_lider, angulo_v, d)

    articubot_pkg = get_package_share_directory('articubot_one')
    gazebo_launch = os.path.join(
        get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py'
    )
    rsp_launch = os.path.join(articubot_pkg, 'launch', 'rsp.launch.py')
    world_path = os.path.join(                                  # mundo con piso transparente
        get_package_share_directory('simulador'), 'worlds', 'demo.world'
    )
    camera_sdf = os.path.join(
        get_package_share_directory('simulador'), 'models', 'overhead_camera.sdf'
    )
    iso_camera_sdf = os.path.join(
        get_package_share_directory('simulador'), 'models', 'isometric_camera.sdf'
    )

    # Encuadre de cámara: bounding box de las posiciones de spawn + la ruta del líder
    wp_pairs = [(waypoints[i], waypoints[i + 1]) for i in range(0, len(waypoints), 2)]
    all_x = [p[0] for p in init_pos.values()] + [p[0] for p in wp_pairs]
    all_y = [p[1] for p in init_pos.values()] + [p[1] for p in wp_pairs]
    camera_x = (max(all_x) + min(all_x)) / 2.0
    camera_y = (max(all_y) + min(all_y)) / 2.0

    actions = []

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()
        )
    )

    if grabar_gif and not LAP_SWITCH_CAMERA:
        actions.append(TimerAction(period=2.0, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', camera_sdf,
                    '-entity', 'overhead_camera',
                    '-x', str(camera_x), '-y', str(camera_y), '-z', str(camera_height),
                    '-P', '1.5708',
                ],
                output='screen'
            )
        ]))

    if grabar_gif and LAP_SWITCH_CAMERA:
        # Cámara isométrica: 1a vuelta en modo orbital (sigue al grupo), así
        # que se spawnea ya en una pose isométrica cercana; camera_lap_switch
        # la controla desde ahí y la sube a la vista aérea fija al cerrar la
        # primera vuelta.
        mcx, mcy = MOSAICO_CENTRO
        actions.append(TimerAction(period=2.0, actions=[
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

    # Staggered: robot i arranca en t = 3 + i*1.5 s
    for i in range(n):
        ns    = f'robot{i}'
        x0, y0 = init_pos.get(i, (0.0, i * 1.5))
        retardo = 3.0 + i * 1.5

        rsp_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rsp_launch),
            launch_arguments={
                'namespace': ns,
                'use_sim_time': 'false',
                # El líder se pinta de verde para distinguirlo de la formación.
                'es_lider': 'true' if ns == id_lider else 'false',
            }.items()
        )

        spawn_node = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', f'/{ns}/robot_description',
                '-entity', ns,
                '-x', str(x0), '-y', str(y0), '-z', '0.1',
                '-Y', '0.0',
            ],
            output='screen'
        )

        if ns == id_lider:
            control_node = Node(
                package='control_nodes',
                executable='navigate_waypoints_pva',
                name='navigate_waypoints',
                namespace=ns,
                parameters=[{
                    'waypoints': waypoints,
                    'vmax': 0.5,   # era 0.25 — la formación avanza más rápido
                    'wmax': 0.8,   # era 0.5
                    'tol_waypoint': 0.4,   # antes 2.0: el líder cortaba las esquinas
                    'wp_arranque': 1,      # el (0,0) inicial solo se recorre una vez
                }],
                output='screen'
            )
        else:
            control_node = Node(
                package='control_nodes',
                executable='consenso_node',
                name='consenso',
                namespace=ns,
                parameters=[{
                    'tipo_consenso': 'formacion',
                    'id_lider':      id_lider,
                    # Estrategia previa: la referencia de la V es el líder
                    # físico real (no hay vs_node en este launch, así que sin
                    # esto los seguidores nunca reciben /estructura_virtual
                    # y se quedan quietos).
                    'usar_lider_fisico': True,
                    'n_robots':       n,
                    'angulo_v':        angulo_v,
                    'd':              d,
                    'beta':           2.0,
                    'k1':             1.0,
                    'k2':             1.5,
                    'vmax':           1.0,   # era 0.8 — para seguir el ritmo del líder
                    'wmax':           1.0,   # era 0.8
                    # PVA solo como saturación (sin evasión por LiDAR),
                    # como en el nodo de formación original
                    'd_seguro':         0.0,
                    'd_influencia':    0.0,
                }],
                output='screen'
            )

        actions.append(TimerAction(period=retardo,       actions=[rsp_node]))
        actions.append(TimerAction(period=retardo + 0.5, actions=[spawn_node]))
        actions.append(TimerAction(period=retardo + 1.5, actions=[control_node]))

    # AIRE y plotter después de que todos los robots estén activos
    late_delay = 3.0 + n * 1.5 + 2.0

    actions.append(TimerAction(period=late_delay, actions=[
        Node(
            package='simulador',
            executable='aire',
            name='aire',
            parameters=[{'radio_vecinos': R}],
            output='screen'
        )
    ]))

    actions.append(TimerAction(period=late_delay, actions=[
        Node(
            package='simulador',
            executable='states_plotter_v2',
            name='states_plotter_v2',
            parameters=[{
                'directorio_guardado':          directorio_guardado,
                't_final':           t_final,   # respaldo de seguridad
                'n_robots_esperados': n,
                # Líder físico real (navigate_waypoints_pva) + offset de V:
                # el ideal de cada robot es la pose del líder más su offset,
                # misma fórmula que usa consenso_node (ConsensusFormation).
                'referencia_error':      'leader_robot',
                'id_lider_formacion':  id_lider,
                'angulo_v_formacion':    angulo_v,
                'd_formacion':          d,
                # Con la cámara por vueltas el líder da varias vueltas; se
                # guarda por t_final, no al primer cierre de circuito.
            }],
            output='screen'
        )
    ]))

    if grabar_gif:
        gif_topico = ('/isometric_camera/image_raw' if LAP_SWITCH_CAMERA
                      else '/overhead_camera/image_raw')
        actions.append(TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='gif_recorder',
                name='gif_recorder',
                parameters=[{
                    'directorio_guardado':      directorio_guardado,
                    'topico_imagen': gif_topico,
                    't_final':       t_final,   # respaldo de seguridad
                    'fps':           gif_fps,
                    'gif_name':      'formacion.gif',
                    # Con la cámara por vueltas el líder da varias vueltas
                    # (evento en cada cierre); se corta por t_final, no por
                    # el primer 'goal'.
                    'apagado_automatico': True,
                }],
                output='screen'
            )
        ]))

    if grabar_gif and LAP_SWITCH_CAMERA:
        topicos_odom = [f'/robot{i}/odom' for i in range(n)]
        mcx, mcy = MOSAICO_CENTRO
        actions.append(TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='camera_lap_switch',
                name='camera_lap_switch',
                parameters=[{
                    'nombre_entidad':  'isometric_camera',
                    'topicos_odom':    topicos_odom,
                    'tasa_actualizacion': 30.0,
                    # El líder publica esto cada vez que cierra el circuito;
                    # camera_lap_switch avanza un modo en la lista con cada uno.
                    'topico_evento':   f'/{id_lider}/meta_final_alcanzada',
                    # Sigue al líder (1er tópico de odom) en vez del centroide:
                    # en formación V el líder va por delante y con el centroide
                    # quedaba hacia el borde del cuadro.
                    'objetivo_orbital': 'primero',
                    # Guion: vuelta 1 seguidora, vuelta 2 aérea, vuelta 3+
                    # seguidora otra vez.
                    'modos_por_vuelta': ['orbital', 'aerea', 'orbital'],
                    # Modo aérea fija (sobre el centro del mosaico).
                    'centro_x':        float(mcx),
                    'centro_y':        float(mcy),
                    'altura_aerea':    11.0,
                    # Transición al cambiar de modo.
                    'transicion':      4.0,
                    # Modo seguimiento orbital, centrado en el líder.
                    'radio_orbita':    5.5,
                    'altura_orbita':   4.0,
                    'grados_por_seg':  3.0,   # giro lento (~1 vuelta cada 2 min)
                }],
                output='screen'
            )
        ]))

    # actions.append(TimerAction(period=late_delay, actions=[
    #     Node(
    #         package='simulador',
    #         executable='pva_plotter',
    #         name='pva_plotter',
    #         parameters=[{
    #             'directorio_guardado': directorio_guardado,
    #             't_final':  t_final,
    #         }],
    #         output='screen'
    #     )
    # ]))

    return actions


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument('n_robots',
            default_value='5',
            description='Total de robots (líder + seguidores)'),
        DeclareLaunchArgument('radio_vecinos',
            default_value='10.0',
            description='Radio de percepción AIRE (m)'),
        DeclareLaunchArgument('id_lider',
            default_value='robot0',
            description='Namespace del robot líder'),
        DeclareLaunchArgument('angulo_v',
            default_value='0.7854',
            description='Ángulo de apertura de la V (rad), default π/4 = 45°'),
        DeclareLaunchArgument('d',
            default_value='1.0',
            description='Separación entre robots en el brazo de la V (m)'),
        DeclareLaunchArgument('waypoints',
            # Recorrido por las 8 celdas del mosaico 3x3 (mismas posiciones
            # (-5,5)..(5,-5) del consenso promedio, sin el centro). idx 0 =
            # (0,0) es el arranque (solo 1a vez, wp_arranque=1); idx 1..8 es
            # el circuito perimetral antihorario que se repite en bucle:
            #   arranque: (0,0)
            #   circuito: (5,0) (5,5) (0,5) (-5,5) (-5,0) (-5,-5) (0,-5) (5,-5)
            default_value=(
                '0.0,0.0, 5.0,0.0, 5.0,5.0, 0.0,5.0, -5.0,5.0, '
                '-5.0,0.0, -5.0,-5.0, 0.0,-5.0, 5.0,-5.0'
            ),
            description='Waypoints del líder: x0,y0,x1,y1,... (navegación punto a punto, no spline)'),
        DeclareLaunchArgument('t_final',
            default_value='540.0',
            description='Duración de la simulación (s)'),
        DeclareLaunchArgument('directorio_guardado',
            default_value='figuras/formacion',
            description='Directorio donde se guardan las figuras'),
        DeclareLaunchArgument('grabar_gif',
            default_value='true',
            description='Si es true, spawnea la cámara cenital y graba un GIF de la simulación'),
        DeclareLaunchArgument('camera_height',
            default_value='9.0',
            description='Altura de la cámara cenital (m) — estándar del proyecto'),
        DeclareLaunchArgument('gif_fps',
            default_value='10.0',
            description='Fotogramas por segundo del GIF grabado'),
        OpaqueFunction(function=launch_setup)
    ])
