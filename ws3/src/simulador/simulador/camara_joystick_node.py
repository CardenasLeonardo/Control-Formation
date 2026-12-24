"""Cámara isométrica controlada por mando (T-277, remapeada en T-281).

Reusa el patrón de camera_orbit.py (SetEntityState sobre 'isometric_camera',
mirando siempre hacia un centroide), pero en vez de centrarla en el
centroide de los robots (promedio de sus odometrías) y hacerla girar sola a
velocidad constante, aquí:
  - se centra en el centroide de la ESTRUCTURA VIRTUAL (/estructura_virtual),
    no en los robots;
  - el STICK DERECHO orbita la cámara como un gimbal: horizontal = azimut,
    vertical = elevación/pitch, con tope para no pasar del cenit ni ir bajo
    el piso;
  - el D-PAD hace zoom in/out (T-281; antes en LB/RB, movidos a T-281 para
    controlar el tope de velocidad de los robots): flecha arriba acerca el
    radio al centroide, flecha abajo lo aleja, con tope mínimo y máximo.
    El D-pad llega en /joy como eje (ver puente_mando_node), no como botón.

Todo con suavizado (primer orden) para que los movimientos del gimbal y el
zoom no se vean a saltos frente a la actualización discreta de /joy.
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from multi_robot_interfaces.msg import RobotState
from gazebo_msgs.srv import SetEntityState


def _lerp(a, b, s):
    return a + (b - a) * s


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def quat_from_pitch_yaw(pitch, yaw):
    """Cuaternión roll=0, pitch hacia abajo positivo, yaw en world.

    Idéntica a CameraOrbit._quat_from_pitch_yaw; se extrae aquí como función
    libre para reusarla sin duplicar la fórmula ni depender de camera_orbit.
    """
    roll = 0.0
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


def aplicar_zona_muerta(valor, zm):
    """Idéntica a esfera_joystick_node.aplicar_zona_muerta; se reimplementa
    aquí (una línea) para no acoplar este nodo a ese módulo por un detalle
    tan pequeño; el comportamiento es el mismo."""
    if abs(valor) <= zm:
        return 0.0
    signo = 1.0 if valor > 0 else -1.0
    return signo * (abs(valor) - zm) / (1.0 - zm)


class CamaraJoystick(Node):
    def __init__(self):
        super().__init__('camara_joystick')

        self.declare_parameter('nombre_entidad', 'isometric_camera')
        self.declare_parameter('topico_estructura_virtual', '/estructura_virtual')
        self.declare_parameter('tasa_actualizacion', 20.0)

        # --- Orbit (stick derecho) ---
        self.declare_parameter('eje_azimut', 2)     # rx: stick derecho horizontal
        self.declare_parameter('eje_elevacion', 3)  # ry: stick derecho vertical
        self.declare_parameter('zona_muerta', 0.12)
        self.declare_parameter('vel_azimut', 1.2)        # rad/s a fondo de stick
        self.declare_parameter('vel_elevacion', 0.8)     # rad/s a fondo de stick
        # Tope de elevación: 0 = horizonte, pi/2 = cenit (mirando hacia
        # abajo desde arriba). Se deja margen para no tocar el cenit exacto
        # (gimbal lock) ni ir bajo el piso (elevación <= 0).
        self.declare_parameter('elevacion_min', 0.15)    # rad (~8.6°)
        self.declare_parameter('elevacion_max', 1.45)    # rad (~83°)
        self.declare_parameter('azimut_inicial', 0.785)  # rad (45°)
        self.declare_parameter('elevacion_inicial', 0.6)  # rad (~34°)

        # --- Zoom (D-pad, T-281: antes en LB/RB, movido para dejarlos
        # libres para el tope de velocidad de los robots). El D-pad llega
        # como eje (ver puente_mando_node), no como botón: eje 7 es el
        # vertical, +1 = flecha arriba, -1 = flecha abajo.
        self.declare_parameter('eje_zoom', 7)        # dpad_y
        self.declare_parameter('vel_zoom', 3.0)      # m/s de radio a fondo
        self.declare_parameter('radio_min', 2.5)
        self.declare_parameter('radio_max', 20.0)
        self.declare_parameter('radio_inicial', 9.0)

        # --- Suavizado (primer orden, por tick) ---
        self.declare_parameter('suavizado_camara', 0.85)
        self.declare_parameter('suavizado_centroide', 0.9)

        g = lambda n: self.get_parameter(n).value
        self.nombre_entidad = str(g('nombre_entidad'))
        self.eje_az = int(g('eje_azimut'))
        self.eje_el = int(g('eje_elevacion'))
        self.zm = float(g('zona_muerta'))
        self.vel_az = float(g('vel_azimut'))
        self.vel_el = float(g('vel_elevacion'))
        self.el_min = float(g('elevacion_min'))
        self.el_max = float(g('elevacion_max'))
        self.eje_zoom = int(g('eje_zoom'))
        self.vel_zoom = float(g('vel_zoom'))
        self.radio_min = float(g('radio_min'))
        self.radio_max = float(g('radio_max'))
        self.alpha_cam = float(g('suavizado_camara'))
        self.alpha_c = float(g('suavizado_centroide'))

        # Estado "comandado" (objetivo instantáneo según el mando) y estado
        # "suavizado" (el que de verdad se envía a Gazebo), para que soltar
        # el stick de golpe no produzca un frenazo visual.
        self.azimut = float(g('azimut_inicial'))
        self.elevacion = _clamp(float(g('elevacion_inicial')), self.el_min, self.el_max)
        self.radio = _clamp(float(g('radio_inicial')), self.radio_min, self.radio_max)
        self._azimut_suave = self.azimut
        self._elevacion_suave = self.elevacion
        self._radio_suave = self.radio

        self._az_stick = 0.0
        self._el_stick = 0.0
        self._zoom_dpad = 0.0   # eje del D-pad vertical: +1 arriba, -1 abajo

        self._cx = None
        self._cy = None
        self._tiene_centroide = False
        self._last_state = None

        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.create_subscription(
            RobotState, str(g('topico_estructura_virtual')), self._on_vs, 10)

        rate = float(g('tasa_actualizacion'))
        self.create_timer(1.0 / rate, self._update)

        self.get_logger().info(
            f"Camara Joystick — orbitando la estructura virtual, "
            f"radio inicial {self.radio} m "
            f"[{self.radio_min}, {self.radio_max}], "
            f"elevación [{self.el_min:.2f}, {self.el_max:.2f}] rad"
        )

    # ------------------------------------------------------------------
    def _on_vs(self, msg):
        self._cx, self._cy = msg.x, msg.y
        self._tiene_centroide = True

    def _on_joy(self, msg):
        axes = msg.axes
        a_az = axes[self.eje_az] if len(axes) > self.eje_az else 0.0
        a_el = axes[self.eje_el] if len(axes) > self.eje_el else 0.0
        self._az_stick = aplicar_zona_muerta(a_az, self.zm)
        self._el_stick = aplicar_zona_muerta(a_el, self.zm)
        # D-pad digital: no hace falta zona muerta, ya viene en {-1,0,1}.
        self._zoom_dpad = axes[self.eje_zoom] if len(axes) > self.eje_zoom else 0.0

    # ------------------------------------------------------------------
    def _update(self):
        dt = 1.0 / float(self.get_parameter('tasa_actualizacion').value)

        # Orbit: azimut libre (se normaliza al final); elevación con tope
        # para no cruzar el cenit ni ir bajo el piso.
        self.azimut += self._az_stick * self.vel_az * dt
        self.azimut = (self.azimut + math.pi) % (2.0 * math.pi) - math.pi
        self.elevacion = _clamp(
            self.elevacion + self._el_stick * self.vel_el * dt,
            self.el_min, self.el_max)

        # Zoom (T-281, D-pad): flecha arriba (dpad_y=+1) acerca, es decir
        # el radio DECRECE; flecha abajo (dpad_y=-1) aleja (radio crece).
        dz = -self._zoom_dpad * self.vel_zoom * dt
        self.radio = _clamp(self.radio + dz, self.radio_min, self.radio_max)

        # Suavizado de primer orden hacia los valores comandados.
        self._azimut_suave = self._lerp_angular(self._azimut_suave, self.azimut, self.alpha_cam)
        self._elevacion_suave = _lerp(self.elevacion, self._elevacion_suave, self.alpha_cam)
        self._radio_suave = _lerp(self.radio, self._radio_suave, self.alpha_cam)

        if not self._tiene_centroide:
            self.get_logger().warn(
                "Camara Joystick — sin /estructura_virtual todavía",
                throttle_duration_sec=2.0)
            return
        if not self.cli.service_is_ready():
            self.get_logger().warn(
                "Camara Joystick — servicio /gazebo/set_entity_state no listo",
                throttle_duration_sec=2.0)
            return

        # Suaviza también el centroide (igual que camera_orbit), para que un
        # salto puntual del centroide no sacuda la cámara.
        if not hasattr(self, '_cx_suave') or self._cx_suave is None:
            self._cx_suave, self._cy_suave = self._cx, self._cy
        else:
            self._cx_suave = _lerp(self._cx, self._cx_suave, self.alpha_c)
            self._cy_suave = _lerp(self._cy, self._cy_suave, self.alpha_c)

        radio_horiz = self._radio_suave * math.cos(self._elevacion_suave)
        altura = self._radio_suave * math.sin(self._elevacion_suave)
        x = self._cx_suave + radio_horiz * math.cos(self._azimut_suave)
        y = self._cy_suave + radio_horiz * math.sin(self._azimut_suave)
        z = altura

        dx = self._cx_suave - x
        dy = self._cy_suave - y
        dz_ = 0.0 - z
        dist_horiz = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx)
        pitch = math.atan2(-dz_, dist_horiz)

        state = (round(x, 3), round(y, 3), round(z, 3), round(pitch, 4), round(yaw, 4))
        if state == self._last_state:
            return
        self._last_state = state

        qx, qy, qz, qw = quat_from_pitch_yaw(pitch, yaw)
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
        self.cli.call_async(req)

    @staticmethod
    def _lerp_angular(actual, objetivo, alpha):
        """Interpola el ángulo por el camino corto (evita el salto de
        +-pi al cruzar la discontinuidad de atan2/normalización)."""
        diff = (objetivo - actual + math.pi) % (2.0 * math.pi) - math.pi
        return actual + diff * (1.0 - alpha)


def main(args=None):
    rclpy.init(args=args)
    nodo = CamaraJoystick()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
