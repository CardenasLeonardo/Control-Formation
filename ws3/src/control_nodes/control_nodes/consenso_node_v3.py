"""Nodo de consenso/formación v3 — mismo pipeline que consenso_node,
pero con la estrategia completa del paper de Ramírez & Zeghloul
(Robotica 2001) en la etapa de evasión:

    consenso → ley de control (u_goal) → PVA v2 (QP sobre el FVP)
             → boundary following v2 (con salida por V(z) < V_block)
             → cmd_vel

Cada robot sigue la referencia de SU slot en la estructura virtual; si
queda bloqueado (pared u otro robot), bordea el contorno del bloqueo y
vuelve a la referencia cuando encuentra un punto más cercano a su slot
que el punto de bloqueo. Como el slot se mueve con la estructura,
V(z) también baja cuando la estructura avanza — eso ayuda a salir del
bordeo y reincorporarse a la formación.

consenso_node (v1) queda intacto.
"""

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
from control_nodes.algorithms.pva_v2              import PVAv2
from control_nodes.algorithms.deadlock_v2         import DeadlockV2


class ConsensoNodeV3(Node):

    def __init__(self):
        super().__init__('consenso_v3')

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

        # --- Parámetros PVA v2 / boundary following ---
        self.declare_parameter('d_seguro',      0.85)
        self.declare_parameter('d_influencia', 3.0)
        self.declare_parameter('n_rayos_usados', 0)
        self.declare_parameter('xi',            1.0)
        self.declare_parameter('rp',            0.25)
        # Deadlock (boundary following, sección 5.2 del paper):
        self.declare_parameter('umbral_velocidad', 0.05)
        self.declare_parameter('tol_distancia',    0.30)
        self.declare_parameter('margen_v_z',       0.05)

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
            self.angulo_v    = self.get_parameter('angulo_v').value
            self.d           = self.get_parameter('d').value
            self.beta        = self.get_parameter('beta').value
            self.id_lider    = self.get_parameter('id_lider').value
            try:
                self.follower_index = int(self.id_robot.replace('robot', ''))
            except ValueError:
                self.follower_index = 0
            self.virtual_state  = None
            self.virtual_ready  = False
            self.consensus = ConsensusFormation()

        else:
            raise ValueError(f"tipo_consenso desconocido: '{self.tipo_consenso}'")

        # --- Ley de control + PVA v2 + boundary following ---
        self.control_law = PolarControlLaw(k1=k1, k2=k2, vmax=vmax, wmax=wmax)

        d_seguro       = self.get_parameter('d_seguro').value
        d_influencia   = self.get_parameter('d_influencia').value
        n_rayos_usados = int(self.get_parameter('n_rayos_usados').value) or None
        xi             = float(self.get_parameter('xi').value)
        rp             = float(self.get_parameter('rp').value)

        self.pva = PVAv2(
            d_seguro=d_seguro,
            d_influencia=d_influencia,
            xi=xi,
            rp=rp,
            v_max=vmax,
            w_max=wmax,
            n_rayos_usados=n_rayos_usados,
        )

        self.deadlock = DeadlockV2(
            umbral_velocidad=float(self.get_parameter('umbral_velocidad').value),
            tol_distancia=float(self.get_parameter('tol_distancia').value),
            margen_v_z=float(self.get_parameter('margen_v_z').value),
            salida_habilitada=True,
            pva=self.pva,
        )

        self.vmax = vmax
        self.wmax = wmax

        # --- Estado del robot ---
        self.x         = 0.0
        self.y         = 0.0
        self.theta     = 0.0
        self.neighbors = {}
        self.ranges    = []

        # --- Suscripciones ---
        self.create_subscription(Odometry,   'odom',       self.odom_callback,     10)
        self.create_subscription(RobotState, 'vecinos_rx', self.neighbor_callback, 10)
        self.create_subscription(LaserScan,  'scan',       self.scan_callback,     10)
        if self.tipo_consenso == 'formacion':
            self.create_subscription(RobotState, '/estructura_virtual',
                                     self.virtual_callback, 10)
            self.create_subscription(Bool, '/estructura_virtual_lista',
                                     self.virtual_ready_callback, 10)

        # --- Publicadores ---
        self.state_pub = self.create_publisher(RobotState,     '/estados_robots_tx',      10)
        self.cmd_pub   = self.create_publisher(Twist,          'cmd_vel',                 10)
        self.pva_pub   = self.create_publisher(PVAConstraints, '/restricciones_pva',      10)
        self.plot_pub  = self.create_publisher(RobotState,     '/estados_robots_grafica', 10)

        self.create_timer(0.1, self.control_loop)
        self.get_logger().info(
            f"{self.id_robot} | consenso v3: {self.tipo_consenso} "
            f"(PVA paper + boundary following con salida)"
        )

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

    def virtual_ready_callback(self, msg):
        if msg.data and not self.virtual_ready:
            self.virtual_ready = True
            self.get_logger().info("VS confirmada lista — habilitando movimiento")

    # ------------------------------------------------------------------
    # Pipeline: consenso → ley de control → PVA v2 → BF v2 → cmd_vel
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
            if not self.virtual_ready or self.virtual_state is None:
                self.cmd_pub.publish(Twist())
                return
            result = self.consensus.step(s, neighbors,
                                         self.virtual_state, self.follower_index,
                                         self.n_robots, self.angulo_v, self.d, self.beta)

        if result is None:
            self.cmd_pub.publish(Twist())
            return

        # (a, alpha): error polar hacia el slot propio en la formación —
        # es la "meta" de este robot para la ley de control Y para el
        # V(z) del boundary following (el slot se mueve con la
        # estructura virtual).
        a, alpha     = result
        v_ref, w_ref = self.control_law.compute(a, alpha)

        # Módulo 1 — QP sobre el FVP.
        u_star, constrs, vertices = self.pva.apply((v_ref, w_ref), self.ranges)

        # Módulo 2 — boundary following con salida (V(z) < V_block).
        estaba = self.deadlock.en_deadlock
        u_final, en_deadlock = self.deadlock.apply(
            u_star, self.ranges, vertices,
            distancia=a, alpha=alpha,
        )
        v = max(-self.vmax, min(self.vmax, float(u_final[0])))
        w = max(-self.wmax, min(self.wmax, float(u_final[1])))

        if en_deadlock != estaba:
            modo = "BF" if en_deadlock else "RG"
            self.get_logger().info(
                f"[V3] {self.id_robot} -> {modo} | V(z)={self.deadlock.v_z:.3f} "
                f"V_block={self.deadlock.v_block:.3f}"
            )

        self._pub_pva_debug(v_ref, w_ref, v, w, constrs, en_deadlock)

        twist = Twist()
        twist.linear.x  = float(v)
        twist.angular.z = float(w)
        self.cmd_pub.publish(twist)

    def _pub_pva_debug(self, v_ref, w_ref, v, w, constraints, en_deadlock):
        msg = PVAConstraints()
        msg.id_robot = self.id_robot
        msg.a      = [float(c[0]) for c in constraints]
        msg.b      = [float(c[1]) for c in constraints]
        msg.c      = [float(c[2]) for c in constraints]
        msg.v_meta = float(v_ref)
        msg.w_meta = float(w_ref)
        msg.v_estrella = float(v)
        msg.w_estrella = float(w)

        msg.en_deadlock  = bool(en_deadlock)
        msg.dir_busqueda = int(self.deadlock.selected_direction)

        edge_sel   = self.deadlock.selected_vertex
        edge_other = self.deadlock.other_vertex
        msg.tiene_arista = edge_sel is not None
        if msg.tiene_arista:
            msg.arista_v_sel  = float(edge_sel[0])
            msg.arista_w_sel  = float(edge_sel[1])
            otro = edge_other if edge_other is not None else edge_sel
            msg.arista_v_otro = float(otro[0])
            msg.arista_w_otro = float(otro[1])

        msg.v_z          = float(self.deadlock.v_z)
        msg.v_z_anterior = float(self.deadlock.v_block)

        seguida = self.deadlock.selected_constraint
        if seguida is not None:
            msg.restriccion_a = float(seguida[0])
            msg.restriccion_b = float(seguida[1])
            msg.restriccion_c = float(seguida[2])

        rayos_distancia, rayos_angulo = self.pva.sampled_rays(self.ranges)
        msg.rayos_distancia = [float(d) for d in rayos_distancia]
        msg.rayos_angulo    = [float(a) for a in rayos_angulo]
        msg.d_seguro        = float(self.pva.d_seguro)
        msg.d_influencia    = float(self.pva.d_influencia)

        self.pva_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ConsensoNodeV3()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
