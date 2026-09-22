import math

import rclpy
from rclpy.node import Node

from multi_robot_interfaces.msg import RobotState


class Aire(Node):

    def __init__(self):

        super().__init__('aire')

        self.declare_parameter('radio_vecinos', 3.0)
        # Segundos que un robot puede pasar SIN publicar su estado antes de
        # que AIRE lo OLVIDE (lo saca del grafo de vecindad). Un robot que
        # se inhabilita — p. ej. entra en bordeo y deja de publicar a
        # /estados_robots_tx — deja de aparecer como vecino de los demás
        # tras este tiempo: el consenso de la formación simplemente lo
        # excluye, sin esperarlo, sin frenarse por él. Cuando vuelve a
        # publicar, se reincorpora al grafo solo.
        self.declare_parameter('timeout_vecino', 0.5)
        # Tópico de entrada configurable: permite correr DOS instancias de
        # AIRE independientes en el mismo mundo (una por formación, en un
        # cruce de formaciones) sin que sus mensajes se mezclen. Cada
        # consenso_bordeo_node de esa formación debe publicar su estado en
        # este mismo tópico ('topico_estados_robots_tx' allá). Los IDs de
        # robot de cada formación deben ser únicos entre sí (p. ej.
        # 'formA_robot0'), porque el tópico de salida de cada vecino se
        # deriva del id_robot, no de esta instancia de AIRE.
        self.declare_parameter('topico_estados_robots_tx', '/estados_robots_tx')

        self.R       = float(self.get_parameter('radio_vecinos').value)
        self.timeout = float(self.get_parameter('timeout_vecino').value)
        topico_estados_tx = self.get_parameter('topico_estados_robots_tx').value

        self.states = {}              # { id_robot: (x, y, theta, t_last) }
        self._neighbor_pubs = {}      # { id_robot: Publisher }

        self.sub = self.create_subscription(
            RobotState,
            topico_estados_tx,
            self.state_callback,
            10
        )

        self.get_logger().info(
            f"Nodo AIRE iniciado con R={self.R} m, "
            f"timeout_vecino={self.timeout} s")

    # --------------------------------------------------

    def get_publisher(self, id_robot):
        """Crea el publisher para un robot si no existe todavía."""

        if id_robot not in self._neighbor_pubs:
            topic = f'/{id_robot}/vecinos_rx'

            self._neighbor_pubs[id_robot] = self.create_publisher(
                RobotState,
                topic,
                10
            )

            self.get_logger().info(f"Publisher creado: {topic}")

        return self._neighbor_pubs[id_robot]

    # --------------------------------------------------

    def _vivos(self, now):
        """Robots que han publicado dentro de la ventana de timeout — los
        que un robot inhabilitado deja de estar es lo que hace que el
        consenso lo omita."""
        return {
            rid: (x, y, th)
            for rid, (x, y, th, t) in self.states.items()
            if (now - t) < self.timeout
        }

    def state_callback(self, msg):

        now = self.get_clock().now().nanoseconds / 1e9

        # Actualizar estado (con timestamp) del robot emisor
        self.states[msg.id_robot] = (msg.x, msg.y, msg.theta, now)

        # Purgar robots que llevan demasiado sin publicar
        self.states = {
            rid: v for rid, v in self.states.items()
            if (now - v[3]) < self.timeout
        }

        vivos = self._vivos(now)

        # Asegurar publisher para el emisor
        self.get_publisher(msg.id_robot)

        # Para cada robot VIVO, recalcular y publicar sus vecinos VIVOS
        for id_robot, (xi, yi, ti) in vivos.items():

            pub = self.get_publisher(id_robot)

            for neighbor_id, (xj, yj, tj) in vivos.items():

                if neighbor_id == id_robot:
                    continue

                dist = math.sqrt((xj - xi) ** 2 + (yj - yi) ** 2)

                if dist <= self.R:

                    neighbor_msg = RobotState()
                    neighbor_msg.id_robot = neighbor_id
                    neighbor_msg.x = xj
                    neighbor_msg.y = yj
                    neighbor_msg.theta = tj

                    pub.publish(neighbor_msg)


def main(args=None):

    rclpy.init(args=args)

    node = Aire()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()
