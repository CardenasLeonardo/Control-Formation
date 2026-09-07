import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from gazebo_msgs.srv import SetEntityState


def _smoothstep(t):
    """Interpolación suave 3t^2-2t^3 en [0,1] — sin tirones en los extremos."""
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def _lerp(a, b, s):
    return a + (b - a) * s


class CameraCine(Node):
    """
    Cámara "cinematográfica" para la simulación de consenso promedio.

    A diferencia de camera_zoom (que reacciona a obstáculos), esta sigue un
    guion por tiempo dividido en cuatro fases, expresadas como fracción de
    t_final:

      0)  establishing  : vista alta y cenital, encuadre del grupo disperso.
      1)  push-in       : desciende y se acerca al centroide instantáneo
                          (que se va cerrando conforme los robots convergen).
      2)  órbita        : gira en azimut alrededor del centroide manteniendo
                          un pitch casi cenital (se conserva la lectura de
                          trayectorias, giro sutil).
      3)  cierre        : vuelve a pitch cenital, baja un poco más y se
                          centra en el punto de convergencia.

    Entre keyframes se interpola la posición con smoothstep y la orientación
    (yaw/pitch) también, convirtiendo a cuaternión al final. La cámara sigue
    el centroide en vivo (suscrita a los /robotN/odom), así que el encuadre
    se ajusta a dónde se reúnen de verdad.
    """

    def __init__(self):

        super().__init__('camera_cine')

        # --- Parámetros generales -------------------------------------------
        self.declare_parameter('nombre_entidad', 'overhead_camera')
        self.declare_parameter('topicos_odom', ['/robot0/odom'])
        self.declare_parameter('t_final', 60.0)
        self.declare_parameter('tasa_actualizacion', 15.0)
        # Suavizado extra del centroide seguido (0 = sigue crudo, 1 = congelado).
        self.declare_parameter('suavizado_centroide', 0.9)

        # --- Fracciones de tiempo (fin de cada fase, en [0,1]) -------------
        self.declare_parameter('fin_establishing', 0.15)
        self.declare_parameter('fin_pushin',       0.45)
        self.declare_parameter('fin_orbita',       0.80)
        # la fase de cierre ocupa de fin_orbita a 1.0

        # --- Alturas de cámara por fase (m) -------------------------------
        self.declare_parameter('z_establishing', 12.0)
        self.declare_parameter('z_pushin',        7.0)
        self.declare_parameter('z_orbita',        6.0)
        self.declare_parameter('z_cierre',        5.0)

        # --- Órbita: barrido de azimut (grados) y pitch (grados desde
        #     horizontal; 90 = mirando recto hacia abajo) --------------------
        self.declare_parameter('orbita_azimut_ini',  0.0)
        self.declare_parameter('orbita_azimut_fin', 90.0)
        self.declare_parameter('orbita_pitch_grados', 78.0)
        # Radio horizontal de la órbita respecto al centroide (m).
        self.declare_parameter('orbita_radio', 3.0)

        self.nombre_entidad = str(self.get_parameter('nombre_entidad').value)
        self.topicos_odom   = list(self.get_parameter('topicos_odom').value)
        self.t_final        = float(self.get_parameter('t_final').value)
        self.alpha_c        = float(self.get_parameter('suavizado_centroide').value)

        self.f_est = float(self.get_parameter('fin_establishing').value)
        self.f_pin = float(self.get_parameter('fin_pushin').value)
        self.f_orb = float(self.get_parameter('fin_orbita').value)

        self.z_est = float(self.get_parameter('z_establishing').value)
        self.z_pin = float(self.get_parameter('z_pushin').value)
        self.z_orb = float(self.get_parameter('z_orbita').value)
        self.z_cie = float(self.get_parameter('z_cierre').value)

        self.orb_az0 = math.radians(float(self.get_parameter('orbita_azimut_ini').value))
        self.orb_az1 = math.radians(float(self.get_parameter('orbita_azimut_fin').value))
        self.orb_pitch = math.radians(float(self.get_parameter('orbita_pitch_grados').value))
        self.orb_radio = float(self.get_parameter('orbita_radio').value)

        # Posición de cada robot: {topico: (x, y)}
        self._pos = {}
        self._cx = None
        self._cy = None
        self._last_state = None
        self.start_time = None

        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        for top in self.topicos_odom:
            self.create_subscription(
                Odometry, top,
                lambda msg, t=top: self._odom_cb(t, msg), 10)

        rate = float(self.get_parameter('tasa_actualizacion').value)
        self.create_timer(1.0 / rate, self._update)

        self.get_logger().info(
            f"Camera Cine — guion de {self.t_final:.0f}s, siguiendo "
            f"{len(self.topicos_odom)} robots, fases "
            f"[{self.f_est:.2f}, {self.f_pin:.2f}, {self.f_orb:.2f}, 1.00]"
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
            self.get_logger().warn("Camera Cine — sin odometría todavía",
                                   throttle_duration_sec=2.0)
            return
        if not self.cli.service_is_ready():
            self.get_logger().warn(
                "Camera Cine — servicio /gazebo/set_entity_state no listo",
                throttle_duration_sec=2.0)
            return

        # Arrancar el reloj del guion en la primera odometría válida, no en
        # el constructor (Gazebo puede tardar en publicar).
        if self.start_time is None:
            self.start_time = self.get_clock().now().nanoseconds / 1e9

        # Centroide suavizado (evita micro-jitter del encuadre).
        if self._cx is None:
            self._cx, self._cy = c
        else:
            self._cx = _lerp(c[0], self._cx, self.alpha_c)
            self._cy = _lerp(c[1], self._cy, self.alpha_c)

        now = self.get_clock().now().nanoseconds / 1e9 - self.start_time
        f = max(0.0, min(1.0, now / self.t_final)) if self.t_final > 0 else 1.0

        cx, cy, cz, pitch, yaw = self._guion(f)

        state = (round(cx, 3), round(cy, 3), round(cz, 3),
                 round(pitch, 4), round(yaw, 4))
        if state == self._last_state:
            return
        self._last_state = state

        qx, qy, qz, qw = self._quat_from_pitch_yaw(pitch, yaw)

        req = SetEntityState.Request()
        req.state.name = self.nombre_entidad
        req.state.pose.position.x = cx
        req.state.pose.position.y = cy
        req.state.pose.position.z = cz
        req.state.pose.orientation.x = qx
        req.state.pose.orientation.y = qy
        req.state.pose.orientation.z = qz
        req.state.pose.orientation.w = qw
        req.state.reference_frame = 'world'

        future = self.cli.call_async(req)
        future.add_done_callback(self._on_response)

    # ---------------------------------------------------------------------
    def _guion(self, f):
        """Devuelve (x, y, z, pitch, yaw) de la cámara para la fracción f."""
        cx, cy = self._cx, self._cy
        pitch_cenital = math.radians(90.0)   # mirando recto hacia abajo

        if f <= self.f_est:
            # Fase 0: establishing — cenital, alta, quieta sobre el grupo.
            return cx, cy, self.z_est, pitch_cenital, 0.0

        if f <= self.f_pin:
            # Fase 1: push-in — desciende z_est -> z_pin, sigue cenital.
            s = _smoothstep((f - self.f_est) / (self.f_pin - self.f_est))
            z = _lerp(self.z_est, self.z_pin, s)
            return cx, cy, z, pitch_cenital, 0.0

        if f <= self.f_orb:
            # Fase 2: órbita — azimut az0 -> az1, pitch casi cenital, cámara
            # desplazada un radio del centroide y mirándolo.
            s = _smoothstep((f - self.f_pin) / (self.f_orb - self.f_pin))
            z = _lerp(self.z_pin, self.z_orb, s)
            az = _lerp(self.orb_az0, self.orb_az1, s)
            pitch = _lerp(pitch_cenital, self.orb_pitch, s)
            # offset horizontal: la cámara orbita a orb_radio del centroide.
            ox = self.orb_radio * math.cos(az)
            oy = self.orb_radio * math.sin(az)
            x = cx + ox
            y = cy + oy
            # yaw: mirar del punto de cámara hacia el centroide.
            yaw = math.atan2(cy - y, cx - x)
            return x, y, z, pitch, yaw

        # Fase 3: cierre — vuelve a cenital y centrado, baja a z_cierre.
        s = _smoothstep((f - self.f_orb) / (1.0 - self.f_orb))
        z = _lerp(self.z_orb, self.z_cie, s)
        az = self.orb_az1
        ox = self.orb_radio * math.cos(az)
        oy = self.orb_radio * math.sin(az)
        x = _lerp(cx + ox, cx, s)
        y = _lerp(cy + oy, cy, s)
        pitch = _lerp(self.orb_pitch, pitch_cenital, s)
        yaw_orbita = math.atan2(cy - (cy + oy), cx - (cx + ox))
        yaw = _lerp(yaw_orbita, 0.0, s)
        return x, y, z, pitch, yaw

    # ---------------------------------------------------------------------
    @staticmethod
    def _quat_from_pitch_yaw(pitch, yaw):
        """
        Cuaternión de una cámara Gazebo con roll=0. Pitch se mide desde la
        horizontal hacia abajo (90 grados = mirando recto hacia el suelo),
        que es la convención del spawn original ('-P 1.5708').
        """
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
                    "Camera Cine — SetEntityState devolvió success=False",
                    throttle_duration_sec=2.0)
        except Exception as e:
            self.get_logger().error(
                f"Camera Cine — falló la llamada al servicio: {e!r}",
                throttle_duration_sec=2.0)


def main(args=None):

    rclpy.init(args=args)
    node = CameraCine()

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
