import math
import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity, SetEntityState
from multi_robot_interfaces.msg import RobotState
from std_msgs.msg import Bool, Int32
from sensor_msgs.msg import Joy

from simulador.vs_trayectoria import TrayectoriaVS
from simulador.vs_centroide_joystick import CentroideJoystick
from simulador.config_panel import leer_n_robots as _leer_n_robots_panel

# T-284: tabla de formaciones (V/hexágono/línea) compartida con
# control_nodes (consensus_formation.py / consenso_bordeo_node.py), para
# que las esferas Gazebo que dibuja este nodo sigan la MISMA formación
# que los robots están persiguiendo. Import aislado en try/except: si el
# paquete control_nodes no está instalado en algún entorno, vs_node sigue
# funcionando con la V de siempre (_compute_offsets local, sin cambios).
try:
    from control_nodes.algorithms.formaciones import compute_offsets as _formaciones_offsets
except ImportError:
    _formaciones_offsets = None


# ------------------------------------------------------------------
# Helpers de visualización Gazebo
# ------------------------------------------------------------------

BLUE  = '0.0 0.4 1.0 1.0'
GREEN = '0.0 0.85 0.2 1.0'
GOLD  = '1.0 0.65 0.0 1.0'


def _make_sdf(name, color, radius=0.18, transparency=0.65):
    # Colisión de 1 mm: evita que Gazebo genere un bounding-box automático
    # a partir del visual (que sí sería detectado por el lidar).
    # Un cubo de 1 mm nunca es golpeado por ningún rayo en la práctica.
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <link name="link">
      <kinematic>true</kinematic>
      <visual name="visual">
        <transparency>{transparency}</transparency>
        <geometry><sphere><radius>{radius}</radius></sphere></geometry>
        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


def _make_sdf_diamond(name, color, size=0.35, transparency=0.65):
    # Rombo: cubo rotado 45° sobre Z, aplanado en Z para que se lea como
    # marcador en el piso visto desde la cámara cenital.
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <pose>0 0 0 0 0 0.7854</pose>
        <transparency>{transparency}</transparency>
        <geometry><box><size>{size} {size} 0.02</size></box></geometry>
        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


def _compute_offsets(n_robots, theta_v, angulo_v, d):
    n_followers = n_robots - 1
    n_left  = n_followers // 2
    n_right = n_followers - n_left

    def rot(theta, vx, vy):
        c, s = math.cos(theta), math.sin(theta)
        return c*vx - s*vy, s*vx + c*vy

    offs = {0: (0.0, 0.0)}
    for k in range(1, n_left + 1):
        offs[k] = rot(theta_v + angulo_v, -k*d, 0.0)
    for k in range(1, n_right + 1):
        offs[n_left + k] = rot(theta_v - angulo_v, -k*d, 0.0)
    return offs


# ------------------------------------------------------------------
# Nodo de estructura virtual
# ------------------------------------------------------------------

class VirtualStructureNode(Node):

    DT     = 0.1
    RADIUS = 0.18
    Z      = RADIUS + 0.02

    WP_SIZE = 0.35   # rombo de los waypoints reales (puntos de control)
    WP_Z    = 0.03

    def __init__(self):
        super().__init__('vs_node')

        # --- Parámetros de la formación ---
        # T-285: n_robots por defecto viene del YAML del panel de control
        # si existe (panel_config.yaml, escrito por panel_control_node
        # ANTES de lanzar); si no existe o está corrupto, 5 como siempre.
        # Sigue siendo un parámetro ROS normal: un launch que pase
        # n_robots explícito lo sobreescribe igual que antes.
        self.declare_parameter('n_robots', _leer_n_robots_panel())
        self.declare_parameter('angulo_v',  0.7854)
        self.declare_parameter('d',        1.0)

        # --- Parámetros de la trayectoria ---
        # waypoints[0] es la posición inicial del centroide virtual
        self.declare_parameter('waypoints',   [3.0, 0.0,  3.0, 4.0,
                                               0.0, 7.0, -4.0, 5.0,
                                               -4.0, 0.0, -1.0, -3.0,
                                               3.0, 0.0])
        self.declare_parameter('v_max',       0.25)
        self.declare_parameter('retardo_inicio', 12.0)
        # Bucle: al cerrar la trayectoria, reinicia desde 'wp_arranque' en
        # vez de detenerse — cada cierre publica 'meta_final_alcanzada'
        # (antes solo se publicaba una vez, al llegar al final).
        self.declare_parameter('en_bucle',      False)
        self.declare_parameter('wp_arranque',   0)

        # --- Modo del centroide (T-272) ---
        # 'trayectoria' (default, comportamiento de siempre): TrayectoriaVS
        # sigue la spline de 'waypoints'. 'joystick': el centroide se mueve
        # con el modelo de uniciclo a partir de /joy (mando Xbox vía el
        # puente de T-269), reusando las mismas constantes/zona
        # muerta/timeout que esfera_joystick_node.
        self.declare_parameter('modo_centroide', 'trayectoria')
        self.declare_parameter('joy_v_max', 0.4)
        self.declare_parameter('joy_w_max', 0.3)
        self.declare_parameter('joy_zona_muerta', 0.12)
        self.declare_parameter('joy_eje_avance', 1)
        self.declare_parameter('joy_eje_giro', 3)
        self.declare_parameter('joy_invertir_avance', False)
        self.declare_parameter('joy_invertir_giro', True)
        self.declare_parameter('joy_timeout', 0.5)
        # T-277: acelerador por gatillos (ver CentroideJoystick). 0.0 en
        # v_max_base/v_max_tope significa "usar el default de la clase"
        # (mitad de joy_v_max / joy_v_max), para no romper nada si algún
        # launch viejo no los fija.
        self.declare_parameter('joy_v_max_base', 0.0)
        self.declare_parameter('joy_v_max_tope', 0.0)
        self.declare_parameter('joy_rampa_v_max', 2.5)
        self.declare_parameter('joy_eje_lt', 4)
        self.declare_parameter('joy_eje_rt', 5)

        # Prefijo de las entidades Gazebo spawneadas (esferas 'vs_i' y
        # diamantes 'waypoint_i') y tópicos propios, configurables para
        # correr DOS estructuras virtuales independientes en el mismo
        # mundo (cruce de formaciones) sin que sus nombres/tópicos
        # choquen entre sí. Por defecto son los de siempre.
        self.declare_parameter('prefijo_entidad', '')
        self.declare_parameter('topico_estructura_virtual',       '/estructura_virtual')
        self.declare_parameter('topico_estructura_virtual_lista', '/estructura_virtual_lista')

        # T-284: formación activa (0=V, 1=hexágono, 2=línea) para dibujar
        # las esferas. Vacío por defecto (deshabilitado): self._formacion_idx
        # se queda en 0 (V) igual que siempre si no se fija este tópico.
        self.declare_parameter('topico_formacion_index', '')
        self.declare_parameter('radio_formacion', 0.0)   # 0.0 -> usar 'd' como radio

        self.n           = self.get_parameter('n_robots').value
        self.av          = self.get_parameter('angulo_v').value
        self.d_form      = self.get_parameter('d').value
        self.retardo_inicio = self.get_parameter('retardo_inicio').value
        self.prefijo_entidad = str(self.get_parameter('prefijo_entidad').value)

        self._formacion_idx = 0
        self._radio_formacion = (self.get_parameter('radio_formacion').value or None)
        topico_formacion = str(self.get_parameter('topico_formacion_index').value)
        if topico_formacion and _formaciones_offsets is not None:
            self.create_subscription(Int32, topico_formacion, self._on_formacion_index, 10)

        wp_flat        = list(self.get_parameter('waypoints').value)
        self.waypoints = [(wp_flat[i], wp_flat[i+1]) for i in range(0, len(wp_flat), 2)]

        self.modo_centroide = str(self.get_parameter('modo_centroide').value)
        if self.modo_centroide not in ('trayectoria', 'joystick'):
            raise ValueError(
                f"modo_centroide debe ser 'trayectoria' o 'joystick', "
                f"recibido: {self.modo_centroide!r}")

        if self.modo_centroide == 'joystick':
            x0, y0 = self.waypoints[0]
            self.tray = CentroideJoystick(
                x0=x0, y0=y0, theta0=0.0,
                v_max=self.get_parameter('joy_v_max').value,
                w_max=self.get_parameter('joy_w_max').value,
                zona_muerta=self.get_parameter('joy_zona_muerta').value,
                eje_avance=int(self.get_parameter('joy_eje_avance').value),
                eje_giro=int(self.get_parameter('joy_eje_giro').value),
                invertir_avance=bool(self.get_parameter('joy_invertir_avance').value),
                invertir_giro=bool(self.get_parameter('joy_invertir_giro').value),
                timeout=self.get_parameter('joy_timeout').value,
                v_max_base=(self.get_parameter('joy_v_max_base').value or None),
                v_max_tope=(self.get_parameter('joy_v_max_tope').value or None),
                rampa_v_max=self.get_parameter('joy_rampa_v_max').value,
                eje_lt=int(self.get_parameter('joy_eje_lt').value),
                eje_rt=int(self.get_parameter('joy_eje_rt').value),
            )
            self.create_subscription(Joy, '/joy', self._on_joy, 10)
        else:
            self.tray = TrayectoriaVS(
                waypoints = self.waypoints,
                v_max     = self.get_parameter('v_max').value,
                en_bucle   = bool(self.get_parameter('en_bucle').value),
                wp_arranque = int(self.get_parameter('wp_arranque').value),
            )

        self._spawn_queue      = self._build_spawn_queue()
        self._spawns_pending   = len(self._spawn_queue)
        self._spawn_inflight   = False   # hay una llamada call_async esperando respuesta
        self._spawned          = False   # TODAS las entidades ya confirmadas por Gazebo
        self._ticks_waited     = 0
        self._done_published   = False

        # --- Clientes Gazebo ---
        self.spawn_cli = self.create_client(SpawnEntity,    '/spawn_entity')
        self.move_cli  = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        # --- Publicador de la estructura virtual ---
        topico_vs        = self.get_parameter('topico_estructura_virtual').value
        topico_vs_lista   = self.get_parameter('topico_estructura_virtual_lista').value
        self.vs_pub    = self.create_publisher(RobotState, topico_vs, 10)
        self.ready_pub = self.create_publisher(Bool, topico_vs_lista, 10)
        self.done_pub  = self.create_publisher(Bool, 'meta_final_alcanzada', 10)

        # T-285: solo en modo joystick existe v_max_efectivo (acelerador de
        # T-277/T-281); se publica para que el panel de control lo monitoree,
        # sin tocar la lógica de CentroideJoystick.
        if self.modo_centroide == 'joystick':
            from std_msgs.msg import Float32 as _Float32
            self.vmax_centroide_pub = self.create_publisher(
                _Float32, '/vmax_centroide_efectivo', 10)

        self.create_timer(self.DT, self.tick)
        self.get_logger().info(
            f'VirtualStructure | n={self.n}  d={self.d_form}  '
            f'retardo_inicio={self.retardo_inicio}s  wps={self.tray.n_waypoints}'
        )

    # --- Construye la cola de entidades a spawnear (sin disparar nada) ---
    def _build_spawn_queue(self):
        queue = []

        offs = self._offsets()
        for i in range(self.n):
            name   = f'{self.prefijo_entidad}vs_{i}'
            color  = BLUE if i == 0 else GREEN
            ox, oy = offs.get(i, (0.0, 0.0))
            queue.append((
                name, _make_sdf(name, color, self.RADIUS),
                self.tray.x + ox, self.tray.y + oy, self.Z,
            ))

        for i, (wx, wy) in enumerate(self.waypoints):
            name = f'{self.prefijo_entidad}waypoint_{i}'
            queue.append((
                name, _make_sdf_diamond(name, GOLD, self.WP_SIZE),
                wx, wy, self.WP_Z,
            ))

        return queue

    # --- Dispara UNA entidad de la cola por tick, para no saturar
    # /spawn_entity con decenas de llamadas call_async simultáneas
    # (el servicio pierde respuestas bajo esa carga). No se marca
    # self._spawned = True al DISPARAR la última — se espera la
    # respuesta real de Gazebo (_on_spawn_response) para cada una,
    # así la formación nunca empieza a avanzar con un spawn a medias. ---
    def _spawn_next(self):
        name, xml, x, y, z = self._spawn_queue.pop(0)
        req = SpawnEntity.Request()
        req.name                       = name
        req.xml                        = xml
        req.initial_pose.position.x    = x
        req.initial_pose.position.y    = y
        req.initial_pose.position.z    = z
        req.initial_pose.orientation.w = 1.0
        req.reference_frame            = 'world'
        self._spawn_inflight = True
        future = self.spawn_cli.call_async(req)
        future.add_done_callback(self._on_spawn_response)

    def _on_spawn_response(self, future):
        self._spawn_inflight  = False
        self._spawns_pending -= 1
        if self._spawns_pending <= 0:
            self._spawned = True
            self.get_logger().info(
                f'Esferas y {len(self.waypoints)} waypoints spawneados y '
                f'CONFIRMADOS por Gazebo. Esperando {self.retardo_inicio}s...'
            )

    # --- Mover esferas a posiciones actuales ---
    def _move_spheres(self):
        offs = self._offsets()
        for i, (ox, oy) in offs.items():
            req = SetEntityState.Request()
            req.state.name               = f'{self.prefijo_entidad}vs_{i}'
            req.state.pose.position.x    = self.tray.x + ox
            req.state.pose.position.y    = self.tray.y + oy
            req.state.pose.position.z    = self.Z
            req.state.pose.orientation.w = 1.0
            req.state.reference_frame    = 'world'
            self.move_cli.call_async(req)

    # --- Mando (solo modo_centroide='joystick') ---
    def _on_joy(self, msg):
        self.tray.actualizar_mando(msg, self.get_clock().now())

    # --- Formación activa (T-284) ---
    def _on_formacion_index(self, msg):
        self._formacion_idx = int(msg.data)

    def _offsets(self):
        """Offsets de la formación activa. Usa la tabla compartida si está
        disponible (T-284); si no (import falló o nadie publica el índice,
        self._formacion_idx se queda en 0), cae en _compute_offsets local
        — produce exactamente los mismos valores que antes para la V."""
        if _formaciones_offsets is not None:
            return _formaciones_offsets(
                self._formacion_idx, self.n, self.tray.theta, self.av,
                self.d_form, self._radio_formacion)
        return _compute_offsets(self.n, self.tray.theta, self.av, self.d_form)

    # --- Publicar centroide en /estructura_virtual ---
    def _publish_state(self):
        msg = RobotState()
        msg.id_robot = 'estructura_virtual'
        msg.x        = float(self.tray.x)
        msg.y        = float(self.tray.y)
        msg.theta    = float(self.tray.theta)
        self.vs_pub.publish(msg)

        # T-285: monitoreo de v_max_efectivo (solo modo joystick).
        if self.modo_centroide == 'joystick' and hasattr(self, 'vmax_centroide_pub'):
            from std_msgs.msg import Float32 as _Float32
            self.vmax_centroide_pub.publish(
                _Float32(data=float(self.tray.v_max_efectivo)))

    # --- Loop principal ---
    def tick(self):
        # 1. Spawn en cuanto /spawn_entity esté disponible. No avanza a la
        # formación hasta que TODAS las entidades fueron confirmadas por
        # Gazebo (self._spawned, fijado en _on_spawn_response) — nunca con
        # spawns solo "disparados" (call_async no espera respuesta).
        if not self._spawned:
            if (not self._spawn_inflight and self._spawn_queue
                    and self.spawn_cli.service_is_ready()):
                self._spawn_next()
            return

        # Se republica en cada tick (no solo una vez) porque los tópicos
        # ROS2 no son "latched" por defecto: consenso_node de cada robot
        # puede arrancar en cualquier momento y necesita recibir esta señal
        # sin importar cuándo se suscribió respecto al spawn de la VS.
        self.ready_pub.publish(Bool(data=True))

        # 2. Publicar posición inicial mientras se espera retardo_inicio
        if self._ticks_waited * self.DT < self.retardo_inicio:
            self._ticks_waited += 1
            self._publish_state()
            return

        # 3. Avanzar, publicar y mover esferas
        if not self.move_cli.service_is_ready():
            return

        if self.modo_centroide == 'joystick':
            self.tray.step(self.DT, ahora=self.get_clock().now())
        else:
            self.tray.step(self.DT)
        self._publish_state()
        self._move_spheres()

        if self.tray.done and not self._done_published:
            self._done_published = True
            self.done_pub.publish(Bool(data=True))
            self.get_logger().info('Trayectoria de la estructura virtual completada')
        elif self.tray.vuelta_completada:
            # Modo bucle: se publica en CADA cierre de vuelta (no solo una
            # vez), para que camera_lap_switch pueda cambiar de modo.
            self.done_pub.publish(Bool(data=True))
            self.get_logger().info('Vuelta de la estructura virtual completada')


def main(args=None):
    rclpy.init(args=args)
    node = VirtualStructureNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
