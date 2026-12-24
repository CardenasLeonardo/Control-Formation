import math
import rclpy
from rclpy.node import Node
from multi_robot_interfaces.msg import RobotState, VirtualStructureState
from std_msgs.msg import Bool


class SVLocalNode(Node):
    """
    Cada robot publica su PROPIA estructura virtual en mente.

    Cada robot tiene su propio OFFSET de formación (diferente para cada
    robot según su posición en la V). Su SV privada = centroide + offset.

    Esto es lo que cada robot cree que debería ser la estructura virtual.
    El sv_consenso_node hace consenso entre las SVs privadas de los vecinos
    para obtener la SV consensuada.

    El visualizador (sv_visualizer_overlay) dibuja:
    - VS real (dorado) — la estructura virtual real del vs_node
    - SV privada de cada robot (color del robot) — lo que cada robot cree
    - SV consensuada de cada robot (borde más grueso) — el consenso entre todos

    No hay cambio en el consenso_bordeo_node existente: este nodo es
    PURAMENTE informativo/visual.
    """

    def __init__(self):
        super().__init__('sv_local')

        # --- Identidad ---
        ns_completo = self.get_namespace().strip('/')
        self.id_robot = ns_completo.split('/')[-1]

        # Extraer índice numérico del id (soporta formA_robot3, robot3, etc.)
        import re
        m = re.search(r'(\d+)$', self.id_robot)
        self.robot_index = int(m.group(1)) if m else 0

        # --- Color del robot (para el visualizador, se pasa como param) ---
        self.declare_parameter('color_robot', 'gris')
        self.color_robot = str(self.get_parameter('color_robot').value)

        # --- Parámetros de formación ---
        self.declare_parameter('n_robots', 5)
        self.declare_parameter('angulo_v', 0.7854)  # pi/4
        self.declare_parameter('d_formacion', 1.0)
        self.declare_parameter('offset_x', 0.0)  # offset adicional del robot
        self.declare_parameter('offset_y', 0.0)

        self.n_robots = self.get_parameter('n_robots').value
        self.angulo_v = self.get_parameter('angulo_v').value
        self.d_formacion = self.get_parameter('d_formacion').value
        self.offset_x_extra = self.get_parameter('offset_x').value
        self.offset_y_extra = self.get_parameter('offset_y').value

        # --- Tópicos configurables ---
        self.declare_parameter('topico_estructura_virtual', '/estructura_virtual')
        self.declare_parameter('topico_estructura_virtual_lista', '/estructura_virtual_lista')

        topico_vs = self.get_parameter('topico_estructura_virtual').value
        topico_vs_lista = self.get_parameter('topico_estructura_virtual_lista').value

        # --- Suscripciones ---
        self.create_subscription(RobotState, topico_vs,
                                 self.cb_vs_real, 10)
        self.create_subscription(Bool, topico_vs_lista,
                                 self.cb_vs_ready, 10)

        # --- Publicaciones ---
        # SV privada de este robot
        self.sv_pub = self.create_publisher(
            VirtualStructureState, f'/sv_local_{self.id_robot}', 10)

        self.vs_real = None
        self.vs_ready = False

        self.get_logger().info(
            f'{self.id_robot} | SV local — color={self.color_robot}, '
            f'robot_index={self.robot_index}, n_robots={self.n_robots}, '
            f'angulo_v={self.angulo_v}, d={self.d_formacion}, '
            f'suscrito a {topico_vs}')

    def _compute_offset(self, theta_v):
        """Calcula el offset de este robot según su posición en la formación V."""
        n_followers = self.n_robots - 1
        n_left = n_followers // 2
        n_right = n_followers - n_left

        def rot(theta, vx, vy):
            c, s = math.cos(theta), math.sin(theta)
            return c*vx - s*vy, s*vx + c*vy

        if self.robot_index == 0:
            # Líder: no tiene offset (o tiene su offset adicional)
            return (self.offset_x_extra, self.offset_y_extra)

        if self.robot_index <= n_left:
            # Lado izquierdo
            k = self.robot_index
            ox, oy = rot(theta_v + self.angulo_v, -k * self.d_formacion, 0.0)
        else:
            # Lado derecho
            k = self.robot_index - n_left
            ox, oy = rot(theta_v - self.angulo_v, -k * self.d_formacion, 0.0)

        return (ox + self.offset_x_extra, oy + self.offset_y_extra)

    def cb_vs_real(self, msg):
        self.vs_real = (msg.x, msg.y, msg.theta)
        self._publicar_sv_local()

    def cb_vs_ready(self, msg):
        if msg.data:
            self.vs_ready = True
            self.get_logger().info(f'{self.id_robot} — VS lista')

    def _publicar_sv_local(self):
        if self.vs_real is None:
            return
        x_v, y_v, theta_v = self.vs_real

        # Calcular offset de este robot
        offset_x, offset_y = self._compute_offset(theta_v)

        # SV privada = centroide + offset
        sv_x = x_v + offset_x
        sv_y = y_v + offset_y
        sv_theta = theta_v  # La orientación es la misma para todos

        print(f"[{self.get_name()}] {self.id_robot} | SV privada: offset=({offset_x:.2f}, {offset_y:.2f}), SV=({sv_x:.2f}, {sv_y:.2f}, theta={sv_theta:.2f})", flush=True)

        msg = VirtualStructureState()
        msg.id_robot = self.id_robot
        msg.x = sv_x
        msg.y = sv_y
        msg.theta = sv_theta
        msg.confianza = 1.0   # confianza inicial en la SV real
        self.sv_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SVLocalNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
