import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from gazebo_msgs.srv import SetEntityState


def _lerp(a, b, s):
    return a + (b - a) * s


def _smoothstep(t):
    """Interpolación suave 3t^2-2t^3, recortada a [0,1]."""
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


class CameraOrbit(Node):
    """
    Órbita isométrica continua alrededor del centroide del grupo.

    A diferencia de camera_cine (guion por fases sobre la cámara cenital),
    este nodo hace UNA cosa: gira la cámara isométrica alrededor del
    centroide instantáneo a velocidad angular constante durante toda la
    simulación, manteniendo distancia, altura y pitch fijos. Efecto
    "showreel": la escena se ve en perspectiva 3D girando sin parar.

    Se combina con camera_cine vía dos instancias de gif_recorder (una por
    cámara) + gif_combiner, para un super GIF multi-cámara sincronizado por
    índice de frame.
    """

    def __init__(self):

        super().__init__('camera_orbit')

        self.declare_parameter('nombre_entidad', 'isometric_camera')
        self.declare_parameter('topicos_odom', ['/robot0/odom'])
        self.declare_parameter('t_final', 60.0)
        self.declare_parameter('tasa_actualizacion', 15.0)
        self.declare_parameter('suavizado_centroide', 0.9)

        # Geometría de la órbita.
        self.declare_parameter('radio', 9.0)          # distancia horizontal al centroide (m)
        self.declare_parameter('altura', 7.0)         # z de la cámara (m)
        self.declare_parameter('azimut_inicial', 45.0)  # grados
        # Vueltas completas a lo largo de toda la simulación (puede ser
        # fraccionario: 0.75 = tres cuartos de vuelta).
        self.declare_parameter('vueltas', 1.0)
        # Si se prefiere fijar la velocidad en grados/seg en vez de vueltas,
        # poner un valor > 0 aquí (tiene prioridad sobre 'vueltas').
        self.declare_parameter('grados_por_seg', 0.0)

        # Zoom (push-in) superpuesto a la órbita: durante una ventana de
        # 'zoom_duracion' segundos que empieza en 'zoom_inicio' (s desde el
        # arranque del guion), el radio y la altura interpolan suavemente de
        # sus valores 'amplio' a sus valores 'zoom'. Antes de la ventana se
        # usa el valor amplio; después, el valor zoom (la cámara se queda
        # cerca el resto de la simulación).
        self.declare_parameter('zoom_inicio',     6.0)
        self.declare_parameter('zoom_duracion',   4.0)
        self.declare_parameter('radio_zoom',      5.5)   # radio al final del push-in
        self.declare_parameter('altura_zoom',     4.5)   # altura al final del push-in
        # Al terminar el push-in, ¿congelar el azimut (toma fija sobre el
        # grupo, útil si el grupo se detiene) o seguir girando? Para grupos
        # que se trasladan (p. ej. seguimiento de líder), False.
        self.declare_parameter('congelar_al_zoom', True)

        self.nombre_entidad = str(self.get_parameter('nombre_entidad').value)
        self.topicos_odom   = list(self.get_parameter('topicos_odom').value)
        self.t_final        = float(self.get_parameter('t_final').value)
        self.alpha_c        = float(self.get_parameter('suavizado_centroide').value)

        self.radio   = float(self.get_parameter('radio').value)
        self.altura  = float(self.get_parameter('altura').value)
        self.az0     = math.radians(float(self.get_parameter('azimut_inicial').value))
        vueltas      = float(self.get_parameter('vueltas').value)
        gps          = float(self.get_parameter('grados_por_seg').value)

        self.zoom_ini  = float(self.get_parameter('zoom_inicio').value)
        self.zoom_dur  = float(self.get_parameter('zoom_duracion').value)
        self.radio_zm  = float(self.get_parameter('radio_zoom').value)
        self.altura_zm = float(self.get_parameter('altura_zoom').value)
        self.congelar_al_zoom = bool(self.get_parameter('congelar_al_zoom').value)

        if gps > 0.0:
            self.vel_az = math.radians(gps)                     # rad/s
        elif self.t_final > 0.0:
            self.vel_az = (2.0 * math.pi * vueltas) / self.t_final
        else:
            self.vel_az = 0.0

        self._pos = {}
        self._cx = None
        self._cy = None
        self._last_state = None
        self._az_congelado = None
        self.start_time = None

        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        for top in self.topicos_odom:
            self.create_subscription(
                Odometry, top,
                lambda msg, t=top: self._odom_cb(t, msg), 10)

        rate = float(self.get_parameter('tasa_actualizacion').value)
        self.create_timer(1.0 / rate, self._update)

        self.get_logger().info(
            f"Camera Orbit — {self.nombre_entidad} orbitando "
            f"{len(self.topicos_odom)} robots, radio {self.radio} m, "
            f"altura {self.altura} m, {math.degrees(self.vel_az):.1f} grados/s"
        )

    # ---------------------------------------------------------------------
    def _odom_cb(self, topico, msg):
        self._pos[topico] = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _centroide(self):
        if not self._pos:
            return None
        xs = [p[0] for p in self._pos.values()]
        ys = [p[1] for p in self._pos.values()]
        return sum(xs) / len(xs), sum(ys) / len(ys)

    # ---------------------------------------------------------------------
    def _update(self):
        c = self._centroide()
        if c is None:
            self.get_logger().warn("Camera Orbit — sin odometría todavía",
                                   throttle_duration_sec=2.0)
            return
        if not self.cli.service_is_ready():
            self.get_logger().warn(
                "Camera Orbit — servicio /gazebo/set_entity_state no listo",
                throttle_duration_sec=2.0)
            return

        if self.start_time is None:
            self.start_time = self.get_clock().now().nanoseconds / 1e9

        if self._cx is None:
            self._cx, self._cy = c
        else:
            self._cx = _lerp(c[0], self._cx, self.alpha_c)
            self._cy = _lerp(c[1], self._cy, self.alpha_c)

        now = self.get_clock().now().nanoseconds / 1e9 - self.start_time

        # Push-in: radio y altura interpolan de 'amplio' a 'zoom' durante la
        # ventana [zoom_ini, zoom_ini + zoom_dur], con smoothstep. Fuera de
        # la ventana quedan en el valor del extremo correspondiente.
        if self.zoom_dur > 0.0:
            s = _smoothstep((now - self.zoom_ini) / self.zoom_dur)
        else:
            s = 1.0 if now >= self.zoom_ini else 0.0
        radio_now  = _lerp(self.radio,  self.radio_zm,  s)
        altura_now = _lerp(self.altura, self.altura_zm, s)

        # Con congelar_al_zoom=True, la cámara gira solo mientras dura el
        # push-in; alcanzado el zoom final (s == 1) se congela el azimut y la
        # toma queda fija sobre el grupo. Con False, sigue orbitando siempre.
        if self.congelar_al_zoom and s >= 1.0:
            if self._az_congelado is None:
                self._az_congelado = self.az0 + self.vel_az * (self.zoom_ini + self.zoom_dur)
            az = self._az_congelado
        else:
            az = self.az0 + self.vel_az * now

        # Posición de la cámara sobre el círculo de la órbita.
        x = self._cx + radio_now * math.cos(az)
        y = self._cy + radio_now * math.sin(az)
        z = altura_now

        # Orientación: mirar del punto de cámara hacia el centroide.
        dx = self._cx - x
        dy = self._cy - y
        dz = 0.0 - z
        dist_horiz = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx)
        pitch = math.atan2(-dz, dist_horiz)   # hacia abajo -> pitch positivo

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
        """Cuaternión roll=0, pitch hacia abajo positivo, yaw en world."""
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
                    "Camera Orbit — SetEntityState devolvió success=False",
                    throttle_duration_sec=2.0)
        except Exception as e:
            self.get_logger().error(
                f"Camera Orbit — falló la llamada al servicio: {e!r}",
                throttle_duration_sec=2.0)


def main(args=None):

    rclpy.init(args=args)
    node = CameraOrbit()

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
