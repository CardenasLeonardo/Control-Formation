import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from gazebo_msgs.srv import SetEntityState


def _lerp(a, b, s):
    return a + (b - a) * s


def _smoothstep(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


class CameraLapSwitch(Node):
    """
    Cámara con un modo de encuadre por vuelta, cambiando de modo cada vez
    que el líder cierra el circuito.

    Modos de encuadre:
      - 'aerea'   : cenital, alta y QUIETA sobre un punto fijo (centro del
                    mosaico), encuadra todo el circuito.
      - 'orbital' : vista isométrica cercana que ORBITA el centroide del
                    grupo en vivo mientras recorre el circuito.

    'modos_por_vuelta' es la lista de modos: el i-ésimo se usa durante la
    (i+1)-ésima vuelta. Cada Bool True recibido en 'topico_evento' (el líder
    lo publica al cerrar el circuito) avanza al siguiente modo de la lista,
    con una transición suave de 'transicion' s. Si hay más vueltas que
    entradas en la lista, se mantiene el último modo.

    Mueve la entidad vía /gazebo/set_entity_state.
    """

    def __init__(self):

        super().__init__('camera_lap_switch')

        self.declare_parameter('nombre_entidad', 'isometric_camera')
        self.declare_parameter('topicos_odom', ['/robot0/odom'])
        self.declare_parameter('topico_evento', '/robot0/meta_final_alcanzada')
        self.declare_parameter('tasa_actualizacion', 15.0)
        self.declare_parameter('suavizado_centroide', 0.9)
        # A qué apunta el modo orbital: 'centroide' del grupo, o 'primero'
        # (el 1er tópico de topicos_odom — normalmente el líder). Con
        # formación en V el líder va por delante, así que apuntar al líder
        # lo mantiene centrado en el encuadre.
        self.declare_parameter('objetivo_orbital', 'centroide')

        # Un modo por vuelta ('orbital' | 'aerea'). Default: seguidora en la
        # 1a, aérea en la 2a, seguidora de nuevo en la 3a en adelante.
        self.declare_parameter('modos_por_vuelta', ['orbital', 'aerea', 'orbital'])

        # --- Modo AÉREA FIJA ---
        self.declare_parameter('centro_x', 0.0)
        self.declare_parameter('centro_y', 0.0)
        self.declare_parameter('usar_centroide_inicial', False)
        self.declare_parameter('altura_aerea', 16.0)

        # --- Transición entre modos ---
        self.declare_parameter('transicion', 4.0)   # s

        # --- Modo SEGUIMIENTO ORBITAL ---
        self.declare_parameter('radio_orbita',   8.5)
        self.declare_parameter('altura_orbita',  6.5)
        self.declare_parameter('azimut_inicial', 45.0)   # grados
        self.declare_parameter('grados_por_seg', 12.0)   # velocidad de giro

        self.nombre_entidad = str(self.get_parameter('nombre_entidad').value)
        self.topicos_odom   = list(self.get_parameter('topicos_odom').value)
        self.topico_evento  = str(self.get_parameter('topico_evento').value)
        self.alpha_c        = float(self.get_parameter('suavizado_centroide').value)
        self.objetivo_orbital = str(self.get_parameter('objetivo_orbital').value).lower()

        modos = [str(m).lower() for m in self.get_parameter('modos_por_vuelta').value]
        modos = [m for m in modos if m in ('orbital', 'aerea')]
        self.modos = modos or ['orbital']

        self.centro_x = float(self.get_parameter('centro_x').value)
        self.centro_y = float(self.get_parameter('centro_y').value)
        self.usar_centroide_inicial = bool(self.get_parameter('usar_centroide_inicial').value)
        self.altura_aerea = float(self.get_parameter('altura_aerea').value)

        self.transicion = float(self.get_parameter('transicion').value)

        self.radio_orb  = float(self.get_parameter('radio_orbita').value)
        self.altura_orb = float(self.get_parameter('altura_orbita').value)
        self.az0        = math.radians(float(self.get_parameter('azimut_inicial').value))
        self.vel_az     = math.radians(float(self.get_parameter('grados_por_seg').value))

        self._pos = {}
        self._cx = None
        self._cy = None
        self._centro_fijo = None
        self._last_state = None

        # Índice del modo actual en self.modos y datos de la transición.
        self._modo_idx = 0
        self._t_switch = None          # instante del último cambio de modo
        self._modo_prev = None         # modo del que se está saliendo
        # Origen de tiempo del modo orbital (para el azimut). Arranca en 0 si
        # la 1a vuelta es orbital; se re-ancla en cada entrada a 'orbital'.
        self._t_orb0 = 0.0
        # _t_orb0 que tenía el tramo orbital saliente (para congelar su
        # azimut durante la transición).
        self._t_orb0_saliente = 0.0

        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        for top in self.topicos_odom:
            self.create_subscription(
                Odometry, top,
                lambda msg, t=top: self._odom_cb(t, msg), 10)
        self.create_subscription(Bool, self.topico_evento, self._evento_cb, 10)

        rate = float(self.get_parameter('tasa_actualizacion').value)
        self.create_timer(1.0 / rate, self._update)

        self.get_logger().info(
            f"Camera Lap Switch — modos por vuelta: {self.modos} "
            f"(cambia con cada '{self.topico_evento}')")

    # ---------------------------------------------------------------------
    def _odom_cb(self, topico, msg):
        self._pos[topico] = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _evento_cb(self, msg):
        if not msg.data:
            return
        if self._modo_idx >= len(self.modos) - 1:
            return  # ya en el último modo, no hay más cambios
        now = self.get_clock().now().nanoseconds / 1e9
        self._modo_prev = self.modos[self._modo_idx]
        self._t_orb0_saliente = self._t_orb0
        self._modo_idx += 1
        self._t_switch = now
        nuevo = self.modos[self._modo_idx]
        if nuevo == 'orbital':
            self._t_orb0 = now
        self.get_logger().info(
            f"Camera Lap Switch — vuelta completada: '{self._modo_prev}' -> "
            f"'{nuevo}' (vuelta {self._modo_idx + 1})")

    def _objetivo(self):
        """Punto que la cámara orbital mantiene centrado: el centroide del
        grupo, o la posición del primer tópico de odom (el líder)."""
        if not self._pos:
            return None
        if self.objetivo_orbital == 'primero' and self.topicos_odom:
            p = self._pos.get(self.topicos_odom[0])
            if p is not None:
                return p
        xs = [p[0] for p in self._pos.values()]
        ys = [p[1] for p in self._pos.values()]
        return sum(xs) / len(xs), sum(ys) / len(ys)

    # ---------------------------------------------------------------------
    def _pose_aerea(self):
        fx, fy = self._centro_fijo
        return fx, fy, self.altura_aerea, math.radians(90.0), 0.0

    def _pose_orbital(self, t_orb):
        az = self.az0 + self.vel_az * max(0.0, t_orb)
        ox = self.radio_orb * math.cos(az)
        oy = self.radio_orb * math.sin(az)
        x = self._cx + ox
        y = self._cy + oy
        z = self.altura_orb
        yaw = math.atan2(self._cy - y, self._cx - x)
        dist_h = math.hypot(self._cx - x, self._cy - y)
        pitch = math.atan2(z, dist_h)
        return x, y, z, pitch, yaw

    def _pose_de(self, modo, now):
        if modo == 'orbital':
            return self._pose_orbital(now - self._t_orb0)
        return self._pose_aerea()

    # ---------------------------------------------------------------------
    def _update(self):
        c = self._objetivo()
        if c is None:
            self.get_logger().warn("Camera Lap Switch — sin odometría todavía",
                                   throttle_duration_sec=2.0)
            return
        if not self.cli.service_is_ready():
            self.get_logger().warn(
                "Camera Lap Switch — servicio /gazebo/set_entity_state no listo",
                throttle_duration_sec=2.0)
            return

        if self._cx is None:
            self._cx, self._cy = c
        else:
            self._cx = _lerp(c[0], self._cx, self.alpha_c)
            self._cy = _lerp(c[1], self._cy, self.alpha_c)

        if self._centro_fijo is None:
            self._centro_fijo = ((self._cx, self._cy)
                                 if self.usar_centroide_inicial
                                 else (self.centro_x, self.centro_y))

        now = self.get_clock().now().nanoseconds / 1e9
        modo_actual = self.modos[self._modo_idx]

        # ¿En transición?
        s = 1.0
        if self._t_switch is not None and self.transicion > 0:
            s = _smoothstep((now - self._t_switch) / self.transicion)

        if s >= 1.0 or self._modo_prev is None:
            x, y, z, pitch, yaw = self._pose_de(modo_actual, now)
        else:
            # Pose saliente: si era orbital, congelada en el instante del
            # switch; si era aérea, es fija de todos modos.
            if self._modo_prev == 'orbital':
                pose_prev = self._pose_orbital(self._t_switch - self._t_orb0_saliente)
            else:
                pose_prev = self._pose_aerea()
            pose_new = self._pose_de(modo_actual, now)
            x     = _lerp(pose_prev[0], pose_new[0], s)
            y     = _lerp(pose_prev[1], pose_new[1], s)
            z     = _lerp(pose_prev[2], pose_new[2], s)
            pitch = _lerp(pose_prev[3], pose_new[3], s)
            yaw   = _lerp(pose_prev[4], pose_new[4], s)

        state = (round(x, 3), round(y, 3), round(z, 3),
                 round(pitch, 4), round(yaw, 4))
        if state == self._last_state:
            return
        self._last_state = state

        qx, qy, qz, qw = self._quat_from_pitch_yaw(pitch, yaw)

        req = SetEntityState.Request()
        req.state.name = self.nombre_entidad
        req.state.pose.position.x = x
        req.state.pose.position.y = y
        req.state.pose.position.z = z
        req.state.pose.orientation.x = qx
        req.state.pose.orientation.y = qy
        req.state.pose.orientation.z = qz
        req.state.pose.orientation.w = qw
        req.state.reference_frame = 'world'

        future = self.cli.call_async(req)
        future.add_done_callback(self._on_response)

    # ---------------------------------------------------------------------
    @staticmethod
    def _quat_from_pitch_yaw(pitch, yaw):
        roll = 0.0
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        return qx, qy, qz, qw

    def _on_response(self, future):
        try:
            res = future.result()
            if not res.success:
                self.get_logger().warn(
                    "Camera Lap Switch — SetEntityState devolvió success=False",
                    throttle_duration_sec=2.0)
        except Exception as e:
            self.get_logger().error(
                f"Camera Lap Switch — falló la llamada al servicio: {e!r}",
                throttle_duration_sec=2.0)


def main(args=None):

    rclpy.init(args=args)
    node = CameraLapSwitch()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
