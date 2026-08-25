import math

import rclpy
from rclpy.node import Node

from multi_robot_interfaces.msg import RobotState


class Aire(Node):

    def __init__(self):

        super().__init__('aire')

        self.declare_parameter('radio_vecinos', 3.0)
        self.R = float(self.get_parameter('radio_vecinos').value)
        self.states = {}              # { id_robot: (x, y, theta) }
        self._neighbor_pubs = {}      # { id_robot: Publisher }

        self.sub = self.create_subscription(
            RobotState,
            '/estados_robots_tx',
            self.state_callback,
            10
        )

        self.get_logger().info(f"Nodo AIRE iniciado con R={self.R} m")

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

    def state_callback(self, msg):

        # Actualizar estado del robot emisor
        self.states[msg.id_robot] = (msg.x, msg.y, msg.theta)

        # Asegurar publisher para este robot
        self.get_publisher(msg.id_robot)

        # Para cada robot conocido, recalcular y publicar sus vecinos
        for id_robot, (xi, yi, ti) in self.states.items():

            pub = self.get_publisher(id_robot)

            for neighbor_id, (xj, yj, tj) in self.states.items():

                if neighbor_id == id_robot:
                    continue

                dist = math.sqrt((xj - xi)**2 + (yj - yi)**2)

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