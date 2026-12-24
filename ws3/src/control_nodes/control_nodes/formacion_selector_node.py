"""T-284: selector de formación en vivo (V / hexágono / línea) con el
D-pad izquierda/derecha del mando.

El D-pad llega en /joy como EJE (ver puente_mando_node.py), igual que el
D-pad vertical que ya usa camara_joystick_node para zoom (T-281): eje 6
es el D-pad horizontal, -1=izquierda, 0=centro, +1=derecha. D-pad
arriba/abajo (eje 7, zoom de cámara) no se toca aquí.

Publica el ÍNDICE de formación activa (std_msgs/Int32) en
'/formacion_index', en cada tick (los tópicos ROS2 no son latched por
defecto — igual que 'estructura_virtual_lista' en vs_node.py, se
republica para que un suscriptor que arranque tarde lo reciba sin
depender de la sincronización exacta con el publicador). Índice con
wraparound en ambos sentidos: derecha avanza (0->1->2->0), izquierda
retrocede (0->2->1->0).

Flanco, no nivel: un toque del D-pad avanza/retrocede UNA formación; hay
que soltar y volver a tocar para seguir moviendo el índice (si no, a
30 Hz un solo toque recorrería las 3 formaciones en una fracción de
segundo). Se detecta el flanco 0->±1 del eje, igual en espíritu a como
vmax_robot_joystick_node usa el estado de los botones, pero aquí
indexando en vez de integrar una rampa continua.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Int32

from control_nodes.algorithms.formaciones import N_FORMACIONES


class FormacionSelector(Node):
    def __init__(self):
        super().__init__('formacion_selector')

        self.declare_parameter('eje_dpad_x', 6)   # dpad horizontal (ver puente_mando_node)
        self.declare_parameter('topico_formacion_index', '/formacion_index')
        self.declare_parameter('formacion_inicial', 0)
        self.declare_parameter('tasa_publicacion', 20.0)

        g = lambda n: self.get_parameter(n).value
        self.eje_dpad_x = int(g('eje_dpad_x'))
        self.indice = int(g('formacion_inicial')) % N_FORMACIONES
        self._dpad_x_anterior = 0.0

        self.pub = self.create_publisher(Int32, str(g('topico_formacion_index')), 10)
        self.create_subscription(Joy, '/joy', self._on_joy, 10)

        rate = float(g('tasa_publicacion'))
        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f"formacion_selector — formación inicial={self.indice} "
            f"(0=V, 1=hexágono, 2=línea), eje D-pad x={self.eje_dpad_x}"
        )

    def _on_joy(self, msg):
        axes = msg.axes
        dpad_x = axes[self.eje_dpad_x] if len(axes) > self.eje_dpad_x else 0.0
        self.actualizar_indice(dpad_x)

    def actualizar_indice(self, dpad_x):
        """Lógica pura (sin ROS) para poder probarla directamente. Detecta
        el flanco de subida de |dpad_x| (de 0 a ±1) y avanza/retrocede el
        índice con wraparound; no hace nada mientras el D-pad se mantiene
        presionado o en reposo."""
        anterior = self._dpad_x_anterior
        self._dpad_x_anterior = dpad_x

        flanco = (abs(anterior) < 0.5) and (abs(dpad_x) >= 0.5)
        if not flanco:
            return
        if dpad_x > 0.0:
            self.indice = (self.indice + 1) % N_FORMACIONES
        else:
            self.indice = (self.indice - 1) % N_FORMACIONES
        nombres = {0: 'V', 1: 'hexágono', 2: 'línea'}
        self.get_logger().info(f"Formación -> {self.indice} ({nombres[self.indice]})")

    def _tick(self):
        self.pub.publish(Int32(data=self.indice))


def main(args=None):
    rclpy.init(args=args)
    nodo = FormacionSelector()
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
