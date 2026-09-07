import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
import math

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from multi_robot_interfaces.msg import RobotState, PVAConstraints

from control_nodes.algorithms.consensus_prom_err  import ConsensusPromErr
from control_nodes.algorithms.consensus_lider     import ConsensusLeader
from control_nodes.algorithms.consensus_formation import ConsensusFormation
from control_nodes.algorithms.control_law         import PolarControlLaw
from control_nodes.algorithms.pva                 import PVA


class ConsensoNode(Node):

    def __init__(self):
        super().__init__('consenso')

        self.id_robot = self.get_namespace().strip('/')

        # --- Parámetros comunes ---
        self.declare_parameter('tipo_consenso', 'prom_err')
        self.declare_parameter('k1',   0.8)
        self.declare_parameter('k2',   1.0)
        self.declare_parameter('vmax', 1.0)
        self.declare_parameter('wmax', 1.0)

        # --- Parámetros de formación ---
        self.declare_parameter('id_lider', 'robot0')
        self.declare_parameter('k_lider',  1.0)
        self.declare_parameter('n_robots',  5)
        self.declare_parameter('angulo_v',   0.785398)
        self.declare_parameter('d',         1.5)
        self.declare_parameter('beta',      2.0)
        # Estrategia previa (histórica) de mantenimiento de formación: la
        # referencia de la V es el líder físico real (su pose llega por AIRE
        # en 'vecinos_rx', igual que cualquier vecino) en vez de un centroide
        # de Estructura Virtual publicado en /estructura_virtual. Con esto no
        # hace falta lanzar vs_node — el mismo criterio que usa
        # states_plotter_v2 con referencia_error='leader_robot'.
        self.declare_parameter('usar_lider_fisico', False)

        # --- Parámetros PVA (evasión de obstáculos) ---
        self.declare_parameter('d_seguro',      0.85)
        self.declare_parameter('d_influencia', 3.0)
        self.declare_parameter('n_rayos_usados', 0)

        # --- Lectura de parámetros ---
        self.tipo_consenso = self.get_parameter('tipo_consenso').value
        k1   = self.get_parameter('k1').value
        k2   = self.get_parameter('k2').value
        vmax = self.get_parameter('vmax').value
        wmax = self.get_parameter('wmax').value

        # --- Selección de algoritmo de consenso ---
        if self.tipo_consenso == 'prom_err':
            self.consensus = ConsensusPromErr()

        elif self.tipo_consenso == 'lider':
            self.id_lider = self.get_parameter('id_lider').value
            self.k_lider  = self.get_parameter('k_lider').value
            self.consensus = ConsensusLeader()

        elif self.tipo_consenso == 'formacion':
            self.n_robots    = self.get_parameter('n_robots').value
            self.angulo_v     = self.get_parameter('angulo_v').value
            self.d           = self.get_parameter('d').value
            self.beta        = self.get_parameter('beta').value
            self.id_lider   = self.get_parameter('id_lider').value
            self.usar_lider_fisico = self.get_parameter('usar_lider_fisico').value
            try:
                self.follower_index = int(self.id_robot.replace('robot', ''))
            except ValueError:
                self.follower_index = 0
            self.virtual_state  = None   # (x_v, y_v, theta_v) — llega de /estructura_virtual
            self.virtual_ready  = False  # confirmado por vs_node vía /estructura_virtual_lista
            self.consensus = ConsensusFormation()

        else:
            raise ValueError(f"tipo_consenso desconocido: '{self.tipo_consenso}'")

        # --- Ley de control y evasión de obstáculos ---
        self.control_law = PolarControlLaw(k1=k1, k2=k2, vmax=vmax, wmax=wmax)
        d_seguro      = self.get_parameter('d_seguro').value
        d_influencia = self.get_parameter('d_influencia').value
        n_rayos_usados = int(self.get_parameter('n_rayos_usados').value) or None
        self.pva    = PVA(d_seguro=d_seguro, d_influencia=d_influencia, xi=1.0,
                          rp=0.25, v_max=vmax, w_max=wmax, n_rayos_usados=n_rayos_usados)

        # --- Estado del robot ---
        self.x         = 0.0
        self.y         = 0.0
        self.theta     = 0.0
        self.neighbors = {}
        self.ranges    = []

        # --- Suscripciones ---
        self.create_subscription(Odometry,   'odom',         self.odom_callback,     10)
        self.create_subscription(RobotState, 'vecinos_rx', self.neighbor_callback, 10)
        self.create_subscription(LaserScan,  'scan',         self.scan_callback,     10)
        if self.tipo_consenso == 'formacion' and not self.usar_lider_fisico:
            self.create_subscription(RobotState, '/estructura_virtual',
                                     self.virtual_callback, 10)
            self.create_subscription(Bool, '/estructura_virtual_lista',
                                     self.virtual_ready_callback, 10)

        # --- Publicadores ---
        self.state_pub = self.create_publisher(RobotState,     '/estados_robots_tx',   10)
        self.cmd_pub   = self.create_publisher(Twist,          'cmd_vel',            10)
        self.pva_pub   = self.create_publisher(PVAConstraints, '/restricciones_pva',   10)
        self.plot_pub  = self.create_publisher(RobotState,     '/estados_robots_grafica', 10)

        self.create_timer(0.1, self.control_loop)
        self.get_logger().info(f"{self.id_robot} | consenso: {self.tipo_consenso}")

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.theta = math.atan2(siny_cosp, cosy_cosp)

        state = RobotState()
        state.id_robot = self.id_robot
        state.x        = self.x
        state.y        = self.y
        state.theta    = self.theta
        self.state_pub.publish(state)   # hacia AIRE
        self.plot_pub.publish(state)    # hacia plotter

    def neighbor_callback(self, msg):
        self.neighbors[msg.id_robot] = (msg.x, msg.y, msg.theta, self.get_clock().now())

    def scan_callback(self, msg):
        self.ranges = list(msg.ranges)

    def virtual_callback(self, msg):
        self.virtual_state = (msg.x, msg.y, msg.theta)
        self.get_logger().info(f"VS recibida: x={msg.x:.2f} y={msg.y:.2f} th={msg.theta:.2f}")

    def virtual_ready_callback(self, msg):
        if msg.data and not self.virtual_ready:
            self.virtual_ready = True
            self.get_logger().info("VS confirmada lista (spawn completo) — habilitando movimiento")

    # ------------------------------------------------------------------
    # Pipeline: consenso → ley de control → PVA → cmd_vel
    # ------------------------------------------------------------------

    _NEIGHBOR_TIMEOUT = Duration(seconds=0.5)

    def _active_neighbors(self):
        now = self.get_clock().now()
        return {
            rid: (x, y, th)
            for rid, (x, y, th, t) in self.neighbors.items()
            if (now - t) < self._NEIGHBOR_TIMEOUT
        }

    def control_loop(self):
        s         = (self.x, self.y, self.theta)
        neighbors = self._active_neighbors()

        if self.tipo_consenso == 'prom_err':
            result = self.consensus.step(s, neighbors)
        elif self.tipo_consenso == 'lider':
            result = self.consensus.step(s, neighbors,
                                         self.id_robot, self.id_lider, self.k_lider)
        elif self.tipo_consenso == 'formacion':
            if self.usar_lider_fisico:
                # Estrategia previa: la referencia de la V es la pose real
                # del líder físico, recibida por AIRE como cualquier vecino
                # (no depende de vs_node ni de /estructura_virtual).
                lider = neighbors.get(self.id_lider)
                if lider is None:
                    self.cmd_pub.publish(Twist())
                    return
                virtual_state = lider  # (x, y, theta) del líder
            else:
                if not self.virtual_ready or self.virtual_state is None:
                    # vs_node todavía no confirmó spawn completo (todas las
                    # esferas + waypoints creados en Gazebo) o aún no llegó su
                    # primer estado. No hay fallback: moverse antes de esa
                    # confirmación es exactamente el bug que se busca evitar
                    # (robots arrancando con datos a medias).
                    self.cmd_pub.publish(Twist())
                    return
                virtual_state = self.virtual_state
            result = self.consensus.step(s, neighbors,
                                         virtual_state, self.follower_index,
                                         self.n_robots, self.angulo_v, self.d, self.beta)

        if result is None:
            self.cmd_pub.publish(Twist())
            return

        a, alpha         = result
        v_ref, w_ref     = self.control_law.compute(a, alpha)
        u_star, constrs, _vertices = self.pva.apply((v_ref, w_ref), self.ranges)
        v, w = float(u_star[0]), float(u_star[1])
        self._pub_pva_debug(v_ref, w_ref, v, w, constrs)

        twist = Twist()
        twist.linear.x  = float(v)
        twist.angular.z = float(w)
        self.cmd_pub.publish(twist)

    def _pub_pva_debug(self, v_ref, w_ref, v, w, constraints):
        msg = PVAConstraints()
        msg.id_robot = self.id_robot
        msg.a      = [float(c[0]) for c in constraints]
        msg.b      = [float(c[1]) for c in constraints]
        msg.c      = [float(c[2]) for c in constraints]
        msg.v_meta = float(v_ref)
        msg.w_meta = float(w_ref)
        msg.v_estrella = float(v)
        msg.w_estrella = float(w)
        self.pva_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ConsensoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
