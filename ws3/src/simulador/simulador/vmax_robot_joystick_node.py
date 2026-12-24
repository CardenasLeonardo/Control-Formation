"""Tope de velocidad lineal de los ROBOTS, controlable con LB/RB (T-281).

Distinto del acelerador del centroide de la Estructura Virtual (T-277,
RT/LT en vs_centroide_joystick.py): este nodo publica un Float32 con el
vmax que cada consenso_bordeo_node debe usar para su propio robot (su
'topico_vmax_robot' debe apuntar al mismo tópico que aquí se publica).

Misma lógica de rampa que el acelerador del centroide: RB sube el tope
gradualmente hacia vmax_tope, LB lo baja hacia vmax_base, con una rampa en
segundos; si no se presiona ningún gatillo, el valor se queda donde esté.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


class VmaxRobotJoystick(Node):
    def __init__(self):
        super().__init__('vmax_robot_joystick')

        self.declare_parameter('topico_vmax_robot', '/vmax_robot')
        self.declare_parameter('boton_subir', 5)    # RB
        self.declare_parameter('boton_bajar', 4)    # LB
        self.declare_parameter('vmax_base', 1.0)    # tope en reposo (= VMAX_ROBOT del launch)
        self.declare_parameter('vmax_tope', 2.0)    # tope máximo con RB a fondo
        self.declare_parameter('rampa', 2.5)        # s de base a tope con el botón sostenido
        self.declare_parameter('tasa_publicacion', 20.0)

        g = lambda n: self.get_parameter(n).value
        self.b_subir = int(g('boton_subir'))
        self.b_bajar = int(g('boton_bajar'))
        self.vmax_base = float(g('vmax_base'))
        self.vmax_tope = float(g('vmax_tope'))
        self.rampa = float(g('rampa'))

        self.vmax_efectivo = self.vmax_base
        self._subir = 0
        self._bajar = 0

        self.pub = self.create_publisher(Float32, str(g('topico_vmax_robot')), 10)
        self.create_subscription(Joy, '/joy', self._on_joy, 10)

        rate = float(g('tasa_publicacion'))
        self.dt = 1.0 / rate
        self.create_timer(self.dt, self._tick)

        self.get_logger().info(
            f"vmax_robot_joystick — vmax entre [{self.vmax_base}, {self.vmax_tope}] "
            f"m/s, rampa {self.rampa} s, botones subir={self.b_subir} bajar={self.b_bajar}"
        )

    def _on_joy(self, msg):
        botones = msg.buttons
        self._subir = botones[self.b_subir] if len(botones) > self.b_subir else 0
        self._bajar = botones[self.b_bajar] if len(botones) > self.b_bajar else 0

    def actualizar_rampa(self, dt):
        """Lógica pura (sin ROS) para poder probarla directamente."""
        if not self._subir and not self._bajar:
            return
        if self.rampa <= 0.0:
            if self._subir:
                self.vmax_efectivo = self.vmax_tope
            elif self._bajar:
                self.vmax_efectivo = self.vmax_base
            return
        tasa = (self.vmax_tope - self.vmax_base) / self.rampa
        delta = (self._subir - self._bajar) * tasa * dt
        self.vmax_efectivo = _clamp(self.vmax_efectivo + delta,
                                    self.vmax_base, self.vmax_tope)

    def _tick(self):
        self.actualizar_rampa(self.dt)
        self.pub.publish(Float32(data=self.vmax_efectivo))


def main(args=None):
    rclpy.init(args=args)
    nodo = VmaxRobotJoystick()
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
