import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from multi_robot_interfaces.msg import RobotState
from multi_robot_interfaces.msg import PVAConstraints

from control_nodes.algorithms.control_law import NavControlador
from control_nodes.algorithms.pva import PVA
from control_nodes.algorithms.deadlock import Deadlock

import math
import numpy as np


class NavigateTeleopPVA(Node):
    """Nodo de depuración/observación: corre el pipeline completo
    PVA + Deadlock igual que navigate_waypoints_pva.py — incluyendo una
    META declarada (parámetro 'meta') y el control nominal real
    (NavControlador.ley_control) para calcular u_ref y la distancia a
    la meta, exactamente como en el nodo real — pero NO publica en
    cmd_vel: el robot se mueve exclusivamente por lo que un nodo de
    teleop (ej. teleop_twist_keyboard) le mande directo. Con una meta
    real, distance_to_goal deja de ser None, así que
    detect_deadlock_in/out ya no confunden "robot detenido porque nadie
    le pidió moverse" con un atasco genuino."""

    def __init__(self):

        super().__init__('navigate_teleop_pva')

        self.id_robot = self.get_namespace().strip('/')

        # --------------------------------------------------
        # PARÁMETROS
        # --------------------------------------------------

        self.declare_parameter('vmax',     1.0)
        self.declare_parameter('wmax',     1.0)
        self.declare_parameter('n_rayos_usados', 0)
        self.declare_parameter('d_seguro',      0.85)
        self.declare_parameter('d_influencia', 3.0)
        self.declare_parameter('xi',            1.0)
        self.declare_parameter('rp',            0.25)
        self.declare_parameter('meta',     [0.0, 0.0])
        self.declare_parameter('tolerancia_meta', 0.20)

        vmax        = float(self.get_parameter('vmax').value)
        wmax        = float(self.get_parameter('wmax').value)
        n_rayos_usados = int(self.get_parameter('n_rayos_usados').value) or None
        d_seguro      = float(self.get_parameter('d_seguro').value)
        d_influencia = float(self.get_parameter('d_influencia').value)
        xi            = float(self.get_parameter('xi').value)
        rp            = float(self.get_parameter('rp').value)
        meta_raw     = list(self.get_parameter('meta').value)
        self.tolerancia_meta = float(self.get_parameter('tolerancia_meta').value)

        self.meta_x, self.meta_y = (meta_raw + [0.0, 0.0])[:2]

        self.vmax = vmax
        self.wmax = wmax

        # --------------------------------------------------
        # CONTROLADOR + PVA + DEADLOCK — mismo pipeline que el nodo de
        # control real, salvo que u_final NO se publica a cmd_vel.
        # --------------------------------------------------

        self.controller = NavControlador()

        self.pva = PVA(
            d_seguro=d_seguro,
            d_influencia=d_influencia,
            xi=xi,
            rp=rp,
            v_max=vmax,
            w_max=wmax,
            n_rayos_usados=n_rayos_usados,
        )

        self.deadlock = Deadlock(
            umbral_velocidad=0.05, tol_distancia=self.tolerancia_meta, pva=self.pva
        )

        # --------------------------------------------------
        # ESTADO ROBOT
        # --------------------------------------------------

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.ranges = []

        # --------------------------------------------------
        # SUBSCRIBERS
        # --------------------------------------------------

        self.odom_sub = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            'scan',
            self.scan_callback,
            10
        )

        # --------------------------------------------------
        # PUBLISHERS — igual que el nodo real, salvo cmd_vel (no existe)
        # --------------------------------------------------

        self.state_pub = self.create_publisher(
            RobotState,
            '/estados_robots_tx',
            10
        )

        self.plot_pub = self.create_publisher(
            RobotState,
            '/estados_robots_grafica',
            10
        )

        self.pva_pub = self.create_publisher(
            PVAConstraints,
            '/restricciones_pva',
            10
        )

        # --------------------------------------------------
        # TIMER
        # --------------------------------------------------

        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            f"{self.id_robot} navigate_teleop_pva iniciado — observando "
            f"PVA/Deadlock sin inyectar comando. Maneje con teleop."
        )

    # --------------------------------------------------
    # ODOM
    # --------------------------------------------------

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.theta = math.atan2(siny_cosp, cosy_cosp)

        state = RobotState()
        state.id_robot = self.id_robot
        state.x = self.x
        state.y = self.y
        state.theta = self.theta

        self.state_pub.publish(state)
        self.plot_pub.publish(state)

        self.controller.x = self.x
        self.controller.y = self.y
        self.controller.theta = self.theta

    # --------------------------------------------------
    # LIDAR
    # --------------------------------------------------

    def scan_callback(self, msg):

        self.ranges = list(msg.ranges)

    # --------------------------------------------------
    # CONTROL LOOP (sin publicar cmd_vel)
    # --------------------------------------------------

    def control_loop(self):

        if not self.ranges:
            return

        distance_to_goal = math.sqrt(
            (self.meta_x - self.x) ** 2 +
            (self.meta_y - self.y) ** 2
        )

        # --------------------------------------------------
        # CONTROL NOMINAL — mismo cálculo que navigate_waypoints_pva.py,
        # a partir de la meta declarada por parámetro.
        # --------------------------------------------------

        v_meta, w_meta = self.controller.ley_control(
            self.meta_x,
            self.meta_y
        )
        v_meta = max(-self.vmax, min(self.vmax, v_meta))
        w_meta = max(-self.wmax, min(self.wmax, w_meta))

        # --------------------------------------------------
        # PVA — evasión instantánea (QP sobre las restricciones)
        # --------------------------------------------------

        u_star, constraints, vertices = self.pva.apply(
            (v_meta, w_meta), self.ranges
        )

        # --------------------------------------------------
        # DEADLOCK — mismo cálculo que el nodo real, con distancia a la
        # meta declarada (ya no confunde "quieto sin querer moverse"
        # con un atasco real).
        # --------------------------------------------------

        u_final, en_deadlock = self.deadlock.apply(
            (v_meta, w_meta), u_star, constraints, vertices,
            distancia=distance_to_goal, alpha=self.controller.alpha,
        )
        v_safe = max(-self.vmax, min(self.vmax, float(u_final[0])))
        w_safe = max(-self.wmax, min(self.wmax, float(u_final[1])))

        # --------------------------------------------------
        # PUBLICAR PVA (para pva_plotter) — NO se publica cmd_vel
        # --------------------------------------------------

        pva_msg = PVAConstraints()

        pva_msg.id_robot = self.id_robot

        pva_msg.a = [float(c[0]) for c in constraints]
        pva_msg.b = [float(c[1]) for c in constraints]
        pva_msg.c = [float(c[2]) for c in constraints]

        pva_msg.v_meta = float(v_meta)
        pva_msg.w_meta = float(w_meta)

        pva_msg.v_estrella = float(v_safe)
        pva_msg.w_estrella = float(w_safe)

        pva_msg.en_deadlock = bool(en_deadlock)
        pva_msg.dir_busqueda = int(self.deadlock.selected_direction)

        edge_sel   = self.deadlock.selected_vertex
        edge_other = self.deadlock.other_vertex
        pva_msg.tiene_arista = edge_sel is not None
        if pva_msg.tiene_arista:
            pva_msg.arista_v_sel  = float(edge_sel[0])
            pva_msg.arista_w_sel  = float(edge_sel[1])
            otro = edge_other if edge_other is not None else edge_sel
            pva_msg.arista_v_otro = float(otro[0])
            pva_msg.arista_w_otro = float(otro[1])

        pva_msg.v_z          = float(self.deadlock.v_z)
        pva_msg.v_z_anterior = float(self.deadlock.v_z_anterior)

        tracked = self.deadlock.selected_constraint
        if tracked is not None:
            pva_msg.restriccion_a = float(tracked[0])
            pva_msg.restriccion_b = float(tracked[1])
            pva_msg.restriccion_c = float(tracked[2])

        rayos_distancia, rayos_angulo = self.pva.sampled_rays(self.ranges)
        pva_msg.rayos_distancia = [float(d) for d in rayos_distancia]
        pva_msg.rayos_angulo    = [float(a) for a in rayos_angulo]
        pva_msg.d_seguro        = float(self.pva.d_seguro)
        pva_msg.d_influencia    = float(self.pva.d_influencia)

        self.pva_pub.publish(pva_msg)

        # NOTA: a propósito no hay publisher de cmd_vel — el robot se
        # mueve solo por lo que el nodo de teleop le mande directo.


def main(args=None):

    rclpy.init(args=args)

    node = NavigateTeleopPVA()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
