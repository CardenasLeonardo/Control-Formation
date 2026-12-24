#!/usr/bin/env python3
"""Controla el robot intruso (T-306) con un segundo mando Xbox.

A diferencia de esfera_joystick_node.py (esfera cinematica, se mueve con
SetEntityState), el intruso es un robot diferencial REAL de Gazebo
(articubot_one, escalado via el arg 'escala' de robot.urdf.xacro) con el
plugin libgazebo_ros_diff_drive.so: este nodo solo traduce /joy2 a un
Twist publicado en cmd_vel, igual que un teleop. El movimiento real, y por
lo tanto la deteccion por el LiDAR/PVA de los robots de la formacion como
obstaculo movil, lo hace Gazebo/el plugin, no este nodo.

Stick izquierdo vertical  -> avanzar/retroceder (v).
Stick izquierdo horizontal -> girar (w). invertir_giro=True por defecto
(T-309): igual que se encontro para la Estructura Virtual en T-280, el
signo del eje horizontal del stick, tal como lo entrega mando_xinput.ps1/
puente_mando, produce un giro contrario al que se espera visualmente sin
invertir.

v_max/w_max bajos por defecto: el intruso debe ser notablemente mas lento
que los robots de la formacion (VMAX_ROBOT=1.0 m/s en vs_formacion_*).

T-309: ademas del stick, los gatillos del SEGUNDO mando (independientes
de los del primero, que ya controlan la Estructura Virtual/los robots de
la formacion) actuan como topes de velocidad con rampa, mismo mecanismo
que vs_centroide_joystick.py (RT/LT) y vmax_robot_joystick_node.py
(LB/RB), reusado aqui en las dos funciones puras _actualizar_v_max_rampa/
_actualizar_w_max_rampa:
  - RT/LT (gatillos grandes, ejes 4/5): tope de velocidad LINEAL
    (v_max_efectivo) entre v_max_base y v_max_tope.
  - LB/RB (gatillos chicos, botones 4/5): tope de velocidad ANGULAR
    (w_max_efectivo) entre w_max_base y w_max_tope.
Si no se toca ningun gatillo/boton, el tope efectivo se queda donde esta
(no regresa solo).
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32

from simulador.esfera_joystick_node import aplicar_zona_muerta


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


class IntrusoJoystick(Node):
    def __init__(self):
        super().__init__('intruso_joystick')

        self.declare_parameter('zona_muerta', 0.12)
        self.declare_parameter('eje_avance', 1)    # stick izq vertical
        self.declare_parameter('eje_giro', 0)      # stick izq horizontal
        self.declare_parameter('invertir_avance', False)
        self.declare_parameter('invertir_giro', True)   # T-309: giro invertido por defecto
        self.declare_parameter('timeout', 0.5)     # s sin /joy2 -> detener
        self.declare_parameter('topico_joy', '/joy2')
        self.declare_parameter('rate', 50.0)       # Hz de publicacion
        # T-310: publica v_max_efectivo/w_max_efectivo para que el panel de
        # control pueda mostrarlos en la pantalla de indicadores (solo
        # cuando el escenario incluye al intruso); no afecta la lógica de
        # control, solo expone en vivo lo que T-309 ya calcula.
        self.declare_parameter('topico_vmax_intruso', '/vmax_intruso')
        self.declare_parameter('topico_wmax_intruso', '/wmax_intruso')

        # --- Tope de velocidad LINEAL con RT/LT (T-309) ---
        # Rango deliberadamente bajo: el intruso debe seguir siendo "muy
        # lento" frente a los robots de la formacion (VMAX_ROBOT=1.0 m/s)
        # incluso a tope con RT a fondo, pero con margen para notarse mas
        # agresivo que el valor base de reposo.
        self.declare_parameter('v_max_base', 0.15)   # tope en reposo (= v_max de T-306)
        self.declare_parameter('v_max_tope', 0.5)    # tope maximo con RT a fondo
        self.declare_parameter('rampa_v_max', 2.5)   # s de base a tope a fondo
        self.declare_parameter('eje_lt', 4)
        self.declare_parameter('eje_rt', 5)

        # --- Tope de velocidad ANGULAR con LB/RB (T-309) ---
        self.declare_parameter('w_max_base', 0.3)    # tope en reposo (= w_max de T-306)
        self.declare_parameter('w_max_tope', 1.0)    # tope maximo con RB sostenido
        self.declare_parameter('rampa_w_max', 2.5)   # s de base a tope sostenido
        self.declare_parameter('boton_rb', 5)
        self.declare_parameter('boton_lb', 4)

        g = lambda n: self.get_parameter(n).value
        self.zm = float(g('zona_muerta'))
        self.eje_avance = int(g('eje_avance'))
        self.eje_giro = int(g('eje_giro'))
        self.sa = -1.0 if g('invertir_avance') else 1.0
        self.sg = -1.0 if g('invertir_giro') else 1.0
        self.timeout = float(g('timeout'))
        self.rate = float(g('rate'))

        self.v_max_base = float(g('v_max_base'))
        self.v_max_tope = float(g('v_max_tope'))
        self.rampa_v_max = float(g('rampa_v_max'))
        self.eje_lt = int(g('eje_lt'))
        self.eje_rt = int(g('eje_rt'))
        self.v_max_efectivo = self.v_max_base

        self.w_max_base = float(g('w_max_base'))
        self.w_max_tope = float(g('w_max_tope'))
        self.rampa_w_max = float(g('rampa_w_max'))
        self.b_rb = int(g('boton_rb'))
        self.b_lb = int(g('boton_lb'))
        self.w_max_efectivo = self.w_max_base

        self._av_bruto = 0.0
        self._gi_bruto = 0.0
        self._lt = 0.0
        self._rt = 0.0
        self._rb = 0
        self._lb = 0
        self.v = 0.0
        self.w = 0.0
        self.t_ultimo_joy = None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.vmax_pub = self.create_publisher(
            Float32, str(g('topico_vmax_intruso')), 10)
        self.wmax_pub = self.create_publisher(
            Float32, str(g('topico_wmax_intruso')), 10)
        self.create_subscription(Joy, g('topico_joy'), self._on_joy, 10)

        self.dt = 1.0 / self.rate
        self.timer = self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f'intruso_joystick: v_max en [{self.v_max_base}, {self.v_max_tope}] '
            f'm/s (RT/LT), w_max en [{self.w_max_base}, {self.w_max_tope}] '
            f'rad/s (RB/LB), escuchando {g("topico_joy")}'
        )

    def _on_joy(self, msg):
        self.t_ultimo_joy = self.get_clock().now()
        axes = msg.axes
        botones = msg.buttons
        a_av = axes[self.eje_avance] if len(axes) > self.eje_avance else 0.0
        a_gi = axes[self.eje_giro] if len(axes) > self.eje_giro else 0.0
        self._av_bruto = self.sa * aplicar_zona_muerta(a_av, self.zm)
        self._gi_bruto = self.sg * aplicar_zona_muerta(a_gi, self.zm)
        self._lt = axes[self.eje_lt] if len(axes) > self.eje_lt else 0.0
        self._rt = axes[self.eje_rt] if len(axes) > self.eje_rt else 0.0
        self._rb = botones[self.b_rb] if len(botones) > self.b_rb else 0
        self._lb = botones[self.b_lb] if len(botones) > self.b_lb else 0

    def _actualizar_v_max_rampa(self, dt):
        """Rampa de v_max_efectivo con RT (sube) / LT (baja). Funcion pura
        (solo lee/escribe atributos de self) para poder probarla sin ROS,
        igual patron que CentroideJoystick._actualizar_v_max_efectivo."""
        zm_gatillo = 0.05
        rt = self._rt if self._rt > zm_gatillo else 0.0
        lt = self._lt if self._lt > zm_gatillo else 0.0
        if rt <= 0.0 and lt <= 0.0:
            return
        if self.rampa_v_max <= 0.0:
            if rt > lt:
                self.v_max_efectivo = self.v_max_base + rt * (self.v_max_tope - self.v_max_base)
            else:
                self.v_max_efectivo = self.v_max_base + (1.0 - lt) * (self.v_max_tope - self.v_max_base)
            return
        tasa = (self.v_max_tope - self.v_max_base) / self.rampa_v_max
        delta = (rt - lt) * tasa * dt
        self.v_max_efectivo = _clamp(self.v_max_efectivo + delta,
                                     self.v_max_base, self.v_max_tope)

    def _actualizar_w_max_rampa(self, dt):
        """Rampa de w_max_efectivo con RB (sube) / LB (baja). Funcion pura,
        mismo patron que vmax_robot_joystick_node.actualizar_rampa."""
        if not self._rb and not self._lb:
            return
        if self.rampa_w_max <= 0.0:
            if self._rb:
                self.w_max_efectivo = self.w_max_tope
            elif self._lb:
                self.w_max_efectivo = self.w_max_base
            return
        tasa = (self.w_max_tope - self.w_max_base) / self.rampa_w_max
        delta = (self._rb - self._lb) * tasa * dt
        self.w_max_efectivo = _clamp(self.w_max_efectivo + delta,
                                     self.w_max_base, self.w_max_tope)

    def _joy_vigente(self):
        if self.t_ultimo_joy is None:
            return False
        dt = (self.get_clock().now() - self.t_ultimo_joy).nanoseconds / 1e9
        return dt <= self.timeout

    def _tick(self):
        if self._joy_vigente():
            self._actualizar_v_max_rampa(self.dt)
            self._actualizar_w_max_rampa(self.dt)
            self.v = self._av_bruto * self.v_max_efectivo
            self.w = self._gi_bruto * self.w_max_efectivo
        else:
            self.v = 0.0
            self.w = 0.0
        msg = Twist()
        msg.linear.x = self.v
        msg.angular.z = self.w
        self.cmd_pub.publish(msg)
        self.vmax_pub.publish(Float32(data=self.v_max_efectivo))
        self.wmax_pub.publish(Float32(data=self.w_max_efectivo))


def main(args=None):
    rclpy.init(args=args)
    nodo = IntrusoJoystick()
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
