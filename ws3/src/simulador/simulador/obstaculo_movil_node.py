"""Mueve obstáculos ya spawneados en Gazebo con un vaivén senoidal sobre
un eje (x o y), usando /gazebo/set_entity_state.

No crea las entidades (eso lo hace el launch con spawn_entity.py, igual
que los obstáculos estáticos) — solo las reposiciona en cada tick. Así
el mismo _obstacle_sdf() de siempre sirve tanto para obstáculos fijos
como móviles; lo único que cambia es si algo llama a este nodo con su
nombre en la lista.

Trayectoria: x(t) = x_centro + amplitud * sin(2*pi*t/periodo) (o en y,
según 'eje'). Vaivén simple, acotado, predecible — no física real (el
obstáculo no empuja al robot ni es empujado), pero es suficiente para
que el LIDAR de cada robot lo vea moverse y el PVA reaccione en vivo.
"""

import math

import rclpy
from rclpy.node import Node

from gazebo_msgs.srv import SetEntityState


class ObstaculoMovilNode(Node):

    def __init__(self):
        super().__init__('obstaculo_movil')

        # 'nombre:x_centro:y_centro:z:amplitud:eje:periodo' separados por ';'
        # eje = 'x' o 'y' -- sobre qué eje oscila. z se mantiene fija (la
        # altura de spawn del obstáculo, no 0 -- si no, cae al piso).
        self.declare_parameter('obstaculos', '')
        self.declare_parameter('tasa_actualizacion', 20.0)

        obstaculos_str = str(self.get_parameter('obstaculos').value)
        self.tasa = float(self.get_parameter('tasa_actualizacion').value)

        self.obstaculos = []
        for item in obstaculos_str.split(';'):
            item = item.strip()
            if not item:
                continue
            nombre, cx, cy, z, amp, eje, periodo = item.split(':')
            self.obstaculos.append({
                'nombre':   nombre,
                'cx':       float(cx),
                'cy':       float(cy),
                'z':        float(z),
                'amplitud': float(amp),
                'eje':      eje.strip().lower(),
                'periodo':  float(periodo),
            })

        if not self.obstaculos:
            self.get_logger().warn(
                "obstaculo_movil sin obstáculos configurados — nada que mover")

        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self._t0 = self.get_clock().now().nanoseconds / 1e9

        self.create_timer(1.0 / self.tasa, self._tick)

        self.get_logger().info(
            f"obstaculo_movil — {len(self.obstaculos)} obstáculo(s) móvil(es) "
            f"a {self.tasa} Hz")

    def _tick(self):
        if not self.obstaculos:
            return
        if not self.cli.service_is_ready():
            return

        t = (self.get_clock().now().nanoseconds / 1e9) - self._t0

        for obs in self.obstaculos:
            fase = 2.0 * math.pi * t / obs['periodo']
            offset = obs['amplitud'] * math.sin(fase)

            x = obs['cx'] + (offset if obs['eje'] == 'x' else 0.0)
            y = obs['cy'] + (offset if obs['eje'] == 'y' else 0.0)

            req = SetEntityState.Request()
            req.state.name = obs['nombre']
            req.state.pose.position.x = x
            req.state.pose.position.y = y
            req.state.pose.position.z = obs['z']
            req.state.pose.orientation.w = 1.0
            req.state.reference_frame = 'world'

            self.cli.call_async(req)


def main(args=None):
    rclpy.init(args=args)
    node = ObstaculoMovilNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
