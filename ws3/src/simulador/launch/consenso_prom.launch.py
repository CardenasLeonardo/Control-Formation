import os
import math
import random
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


# Mosaico 3x3 centrado en el origen: los 8 robots ocupan 8 de las 9 celdas
# de una rejilla regular con coordenadas en {-SEP, 0, +SEP} (la celda
# central, el origen, queda libre — hacia ahí converge el consenso).
SEP = 5.0

_GRID_3x3 = [
    (-1,  1), (0,  1), (1,  1),
    (-1,  0),          (1,  0),
    (-1, -1), (0, -1), (1, -1),
]
# Yaw inicial aleatorio (uniforme en [-pi, pi]). Semilla fija para que la
# corrida sea reproducible; cambiar YAW_SEED para otro sorteo.
YAW_SEED = 42
_rng = random.Random(YAW_SEED)
POSES_8 = [
    (gx * SEP, gy * SEP, _rng.uniform(-math.pi, math.pi))
    for (gx, gy) in _GRID_3x3
]

# Grabación de GIF (cámara cenital) — se detiene sola al llegar a t_final
# (no hay señal de "meta alcanzada" en consenso promedio, solo t_final).
RECORD_GIF    = True
CAMERA_HEIGHT = 9.0   # estándar del proyecto — "más cerca, robots se ven más grandes"
GIF_FPS       = 10.0

# Cámara cinematográfica: en vez de dejar la cenital fija, un nodo (camera_cine)
# mueve la entidad overhead_camera siguiendo un guion por tiempo
# (establishing -> push-in -> órbita casi cenital -> cierre) centrado en el
# centroide instantáneo del grupo. Poner en False para volver a la cámara fija.
CINE_CAMERA   = True

# Super GIF multi-cámara: además de la cenital cinemática, spawnea una
# segunda cámara isométrica (camera_orbit) que gira sin parar alrededor del
# grupo. Ambas cámaras graban A LA VEZ durante toda la simulación, cada una
# en su propia carpeta de frames; al terminar, multi_gif_combiner ensambla
# el GIF final. Con layout 'secuencia' (default) primero va toda la toma
# cenital y luego toda la isométrica, como un video que corta de una vista
# a la otra. Con 'hstack'/'vstack'/'grid' se muestran las dos a la vez.
# Requiere CINE_CAMERA=True (usa su carpeta de frames como vista frontal).
MULTICAM_GIF  = True
MULTICAM_LAYOUT = 'secuencia'   # 'secuencia' | 'hstack' | 'vstack' | 'grid'
MULTICAM_MAX_FRAMES = 400       # tope de frames del GIF final


def launch_setup(context, *args, **kwargs):
    # Leer parámetros del launch #
    n        = int(LaunchConfiguration('n_robots').perform(context))           # número de robots activos
    R        = float(LaunchConfiguration('radio_vecinos').perform(context))  # radio de percepción AIRE (m)
    t_final  = float(LaunchConfiguration('t_final').perform(context))          # duración de la simulación (s)
    directorio_guardado = LaunchConfiguration('directorio_guardado').perform(context)                # carpeta de destino de figuras
    poses    = POSES_8[:n]                                                     # recortar poses a los n robots usados

    # Rutas de paquetes y archivos de launch #
    articubot_pkg = get_package_share_directory('articubot_one')              # path del paquete articubot_one
    gazebo_launch = os.path.join(                                             # launch file principal de Gazebo
        get_package_share_directory('gazebo_ros'),
        'launch',
        'gazebo.launch.py'
    )
    rsp_launch = os.path.join(articubot_pkg, 'launch', 'rsp.launch.py')   # launch del robot state publisher
    world_path = os.path.join(                                            # mundo con piso transparente
        get_package_share_directory('simulador'), 'worlds', 'demo.world'
    )
    camera_sdf = os.path.join(
        get_package_share_directory('simulador'), 'models', 'overhead_camera.sdf'
    )
    iso_camera_sdf = os.path.join(
        get_package_share_directory('simulador'), 'models', 'isometric_camera.sdf'
    )

    # Encuadre de cámara: bounding box de las poses iniciales usadas
    wp_x = [p[0] for p in poses]
    wp_y = [p[1] for p in poses]
    camera_x = (max(wp_x) + min(wp_x)) / 2.0
    camera_y = (max(wp_y) + min(wp_y)) / 2.0

    # Arranque de Gazebo (con piso transparente) #
    actions = []
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={'world': world_path}.items()
        )
    )

    if RECORD_GIF:
        # Con cámara cinemática, spawnear ya en la pose de "establishing"
        # (más alta) para que camera_cine no tenga que dar un salto en el
        # frame 0. Sin ella, se usa la altura estándar del proyecto.
        spawn_z = 15.0 if CINE_CAMERA else CAMERA_HEIGHT   # = z_establishing de camera_cine
        actions.append(TimerAction(period=2.0, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-file', camera_sdf,
                    '-entity', 'overhead_camera',
                    '-x', str(camera_x), '-y', str(camera_y), '-z', str(spawn_z),
                    '-P', '1.5708',
                ],
                output='screen'
            )
        ]))

        # Segunda cámara para el super GIF: isométrica, spawn en el punto de
        # arranque de la órbita (camera_orbit la reubica en cada tick).
        if MULTICAM_GIF and CINE_CAMERA:
            actions.append(TimerAction(period=2.0, actions=[
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    arguments=[
                        '-file', iso_camera_sdf,
                        '-entity', 'isometric_camera',
                        '-x', str(camera_x + 13.0), '-y', str(camera_y + 13.0), '-z', '10.0',
                        '-R', '0.0', '-P', '0.5236', '-Y', '-2.356194',
                    ],
                    output='screen'
                )
            ]))

    # Spawn escalonado: RSP → robot → nodo de control (uno por uno para no sobrecargar Gazebo) #
    for i, (x0, y0, yaw) in enumerate(poses):

        ns    = f'robot{i}'                  # namespace del robot (robot0, robot1, ...)
        retardo = 3.0 + i * 1.5               # robot0 a 3 s, robot1 a 4.5 s, ..., robot7 a 13.5 s

        rsp_node = IncludeLaunchDescription(                    # publica robot_description en /{ns}/robot_description
            PythonLaunchDescriptionSource(rsp_launch),
            launch_arguments={
                'namespace':    ns,
                'use_sim_time': 'false'
            }.items()
        )

        spawn_node = Node(                                       # inserta el modelo URDF en Gazebo
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', f'/{ns}/robot_description',           # lee el URDF desde el topic
                '-entity', ns,                                  # nombre de la entidad en Gazebo
                '-x', str(round(x0, 4)),                        # posición inicial X
                '-y', str(round(y0, 4)),                        # posición inicial Y
                '-z', '0.1',                                    # altura sobre el suelo
                '-Y', str(round(yaw, 4)),                       # orientación inicial (yaw)
            ],
            output='screen'
        )

        control_node = Node(                                     # nodo de consenso para este robot
            package='control_nodes',
            executable='consenso_node',
            name='consenso',
            namespace=ns,
            parameters=[{
                'tipo_consenso': 'prom_err',                   # tipo: consenso por promedio de errores
                # Ganancias y topes reducidos para este experimento: los
                # robots se reunían demasiado rápido para apreciar el
                # movimiento de cámara. Con esto la convergencia tarda ~2x.
                'k1':             0.4,                          # ganancia lineal (era 0.8)
                'k2':             0.6,                          # ganancia angular (era 1.0)
                'vmax':           0.5,                          # velocidad lineal máx m/s (era 1.0)
                'wmax':           0.8,                          # velocidad angular máx rad/s (era 1.0)
            }],
            output='screen'
        )

        actions.append(TimerAction(period=retardo,       actions=[rsp_node]))      # publica URDF
        actions.append(TimerAction(period=retardo + 0.5, actions=[spawn_node]))    # spawn en Gazebo
        actions.append(TimerAction(period=retardo + 1.5, actions=[control_node]))  # arranca control

    # Nodos globales: AIRE + plotters (esperan a que todos los robots estén listos) #
    late_delay = 3.0 + n * 1.5 + 2.0                            # margen de 2 s tras el último robot

    actions.append(
        TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='aire',
                name='aire',
                parameters=[{'radio_vecinos': R}],             # publica vecindades dentro del radio R
                output='screen'
            )
        ])
    )

    actions.append(
        TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='states_plotter_v2',
                name='states_plotter_v2',
                parameters=[{
                    'directorio_guardado':          directorio_guardado,   # carpeta de destino de las figuras
                    't_final':           t_final,    # cierra y guarda al llegar a t_final
                    'n_robots_esperados': n,          # espera a tener datos de n robots
                    # Sin líder ni formación: el "ideal" de cada robot es el
                    # centroide instantáneo del grupo, sin offset — todos
                    # deben converger al mismo punto.
                    'referencia_error':   'centroid',
                }],
                output='screen'
            )
        ])
    )

    actions.append(
        TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='pva_plotter',
                name='pva_plotter',
                parameters=[{
                    'directorio_guardado': directorio_guardado,          # carpeta de destino
                    't_final':  t_final,                          # cierra al llegar a t_final
                }],
                output='screen'
            )
        ])
    )

    topicos_odom = [f'/robot{i}/odom' for i in range(n)]
    multicam = RECORD_GIF and CINE_CAMERA and MULTICAM_GIF

    if RECORD_GIF:
        # gif_recorder de la vista cenital/frontal. En modo multicam escribe
        # en su propia subcarpeta (frames_frontal) y NO apaga la simulación
        # (de eso se encarga el gif_recorder de la iso, que arranca 2do y
        # espera a que multi_gif_combiner termine).
        frontal_params = {
            'directorio_guardado': directorio_guardado,
            'gif_name':            'consenso_prom.gif',
            'fps':                 GIF_FPS,
            't_final':             t_final,
            'apagado_automatico':  not multicam,
        }
        if multicam:
            frontal_params['directorio_guardado'] = os.path.join(directorio_guardado, 'frontal')
        actions.append(TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='gif_recorder',
                name='gif_recorder',
                parameters=[frontal_params],
                output='screen'
            )
        ]))

    if RECORD_GIF and CINE_CAMERA:
        # Cámara cenital cinemática (guion por fases). Su reloj interno parte
        # en la primera odometría válida y se sincroniza con t_final.
        actions.append(TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='camera_cine',
                name='camera_cine',
                parameters=[{
                    'nombre_entidad': 'overhead_camera',
                    'topicos_odom':   topicos_odom,
                    't_final':        t_final,
                    # El mosaico 3x3 (paso SEP=5, centrado en el origen)
                    # arranca ocupando ~10x10 m.
                    'z_establishing': 15.0,
                    'z_pushin':        9.0,
                    'z_orbita':        7.5,
                    'z_cierre':        5.0,
                }],
                output='screen'
            )
        ]))

    if multicam:
        iso_dir = os.path.join(directorio_guardado, 'iso')

        # Cámara isométrica orbitando sin parar alrededor del centroide, con
        # un push-in de ~4 s superpuesto (se acerca mientras sigue girando).
        # Radio 'amplio' grande porque el mosaico 3x3 arranca muy disperso.
        actions.append(TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='camera_orbit',
                name='camera_orbit',
                parameters=[{
                    'nombre_entidad': 'isometric_camera',
                    'topicos_odom':   topicos_odom,
                    't_final':        t_final,
                    'radio':          13.0,   # vista amplia inicial
                    'altura':         10.0,
                    'vueltas':        1.0,
                    'zoom_inicio':    0.0,    # push-in desde el primer frame
                    'zoom_duracion':  4.0,    # dura ~4 s mientras la cámara gira
                    'radio_zoom':     4.5,    # bien cerca, tras el push-in
                    'altura_zoom':    3.9,
                }],
                output='screen'
            )
        ]))

        # Segundo gif_recorder: captura la vista isométrica. Apaga la
        # simulación al terminar, con retardo mayor que el del combinador.
        actions.append(TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='gif_recorder',
                name='gif_recorder_iso',
                parameters=[{
                    'directorio_guardado': iso_dir,
                    'topico_imagen':       '/isometric_camera/image_raw',
                    'gif_name':            'consenso_prom_iso.gif',
                    'fps':                 GIF_FPS,
                    't_final':             t_final,
                    'retardo_parada':      3.0,
                    'apagado_automatico':  True,
                }],
                output='screen'
            )
        ]))

        # Fusiona ambas carpetas de frames en el super GIF, sincronizadas
        # por índice. retardo_parada < el del gif_recorder_iso para terminar
        # de escribir antes del pkill -9.
        actions.append(TimerAction(period=late_delay, actions=[
            Node(
                package='simulador',
                executable='multi_gif_combiner',
                name='multi_gif_combiner',
                parameters=[{
                    'directorio_guardado': directorio_guardado,
                    'fuentes_dirs':        [
                        os.path.join(directorio_guardado, 'frontal', 'frames'),
                        os.path.join(iso_dir, 'frames'),
                    ],
                    'fuentes_prefijos':    ['frame'],
                    'gif_name':            'consenso_prom_multicam.gif',
                    'fps':                 GIF_FPS,
                    'layout':              MULTICAM_LAYOUT,
                    'gif_max_frames':      MULTICAM_MAX_FRAMES,
                    't_final':             t_final,
                    'retardo_parada':      1.5,
                }],
                output='screen'
            )
        ]))

    return actions


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'n_robots',
            default_value='8',
            description='Número de robots (máx 8)'
        ),
        DeclareLaunchArgument(
            'radio_vecinos',
            # Con el mosaico 3x3 de paso SEP=5 m, los vecinos ortogonales
            # están a 5 m y los diagonales a ~7.07 m. 7.5 m mantiene el
            # grafo conexo (incluye diagonales) sin volverlo casi completo.
            default_value='7.5',
            description='Radio de percepción AIRE (metros)'
        ),
        DeclareLaunchArgument(
            't_final',
            default_value='60.0',
            description='Duración de la simulación en segundos'
        ),
        DeclareLaunchArgument(
            'directorio_guardado',
            default_value='figuras/consenso_prom',
            description='Directorio donde guardar figuras (relativo al cwd)'
        ),
        OpaqueFunction(function=launch_setup)
    ])
