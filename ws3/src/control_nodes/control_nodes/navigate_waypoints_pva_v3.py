"""Nodo de navegación v3 — pipeline del paper COMPLETO, incluyendo la
salida del deadlock (Ramírez & Zeghloul, Robotica 2001, sección 5.2):

    RG (reaching the goal)  ->  deadlock (u* ~ 0)  ->  BF (boundary
    following)  ->  V(z) < V_block - margen  ->  RG de nuevo ...

Reutiliza los módulos v2 (PVAv2 + DeadlockV2) tal cual — v3 solo
habilita el criterio de salida (salida_habilitada=True) y expone el
margen de histéresis anti-rebote como parámetro ROS (margen_v_z).
"""

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from multi_robot_interfaces.msg import RobotState
from multi_robot_interfaces.msg import PVAConstraints

from control_nodes.algorithms.control_law import NavControlador
from control_nodes.algorithms.pva_v2 import PVAv2
from control_nodes.algorithms.deadlock_v2 import DeadlockV2

import math
import numpy as np


class NavigateWaypointsV3(Node):

    def __init__(self):

        super().__init__('navigate_waypoints_v3')

        self.id_robot = self.get_namespace().strip('/')

        # --------------------------------------------------
        # PARÁMETROS
        # --------------------------------------------------

        self.declare_parameter('waypoints', [0.0, 0.0, 5.0, 0.0])
        self.declare_parameter('vmax',     1.0)
        self.declare_parameter('wmax',     1.0)
        self.declare_parameter('n_rayos_usados', 0)
        self.declare_parameter('en_bucle',     True)
        self.declare_parameter('d_seguro',      0.85)
        self.declare_parameter('d_influencia', 3.0)
        self.declare_parameter('xi',            1.0)
        self.declare_parameter('rp',            0.25)
        # Histéresis de la salida del deadlock: V(z) debe bajar de
        # V_block por MÁS que este margen para volver a "reaching the
        # goal" (anti-rebote).
        self.declare_parameter('margen_v_z',    0.05)

        vmax           = float(self.get_parameter('vmax').value)
        wmax           = float(self.get_parameter('wmax').value)
        n_rayos_usados = int(self.get_parameter('n_rayos_usados').value) or None
        d_seguro       = float(self.get_parameter('d_seguro').value)
        d_influencia   = float(self.get_parameter('d_influencia').value)
        xi             = float(self.get_parameter('xi').value)
        rp             = float(self.get_parameter('rp').value)
        margen_v_z     = float(self.get_parameter('margen_v_z').value)

        raw = list(self.get_parameter('waypoints').value)

        self.waypoints = [
            (raw[i], raw[i + 1])
            for i in range(0, len(raw) - 1, 2)
        ]

        if not self.waypoints:
            self.waypoints = [(0.0, 0.0)]

        self.wp_index = 0
        self.tolerance = 2   # mismo valor que la experimentación previa

        self.meta_x, self.meta_y = self.waypoints[self.wp_index]

        # --------------------------------------------------
        # CONTROLADOR + PVA v2 + BOUNDARY FOLLOWING (salida ACTIVA)
        # --------------------------------------------------

        self.controller = NavControlador()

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
            umbral_velocidad=0.05,
            tol_distancia=self.tolerance,
            margen_v_z=margen_v_z,
            salida_habilitada=True,   # <- v3: criterio de salida del paper
            pva=self.pva,
        )

        self.vmax = vmax
        self.wmax = wmax

        # --------------------------------------------------
        # ESTADO ROBOT
        # --------------------------------------------------

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.ranges      = []
        self.constraints = []
        self.vertices    = np.empty((0, 2))

        # --------------------------------------------------
        # SUBSCRIBERS
        # --------------------------------------------------

        self.odom_sub = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10
        )

        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, 10
        )

        # --------------------------------------------------
        # PUBLISHERS
        # --------------------------------------------------

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.state_pub = self.create_publisher(
            RobotState, '/estados_robots_tx', 10
        )

        self.plot_pub = self.create_publisher(
            RobotState, '/estados_robots_grafica', 10
        )

        self.pva_pub = self.create_publisher(
            PVAConstraints, '/restricciones_pva', 10
        )

        self.goal_reached_pub = self.create_publisher(
            Bool, 'meta_final_alcanzada', 10
        )

        # --------------------------------------------------
        # TIMER
        # --------------------------------------------------

        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            f"{self.id_robot} navegación v3 (paper completo, con salida "
            f"de deadlock, margen_v_z={margen_v_z}) iniciada. "
            f"Waypoints: {len(self.waypoints)}. "
            f"Primer objetivo: {self.waypoints[self.wp_index]}"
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
    # AVANZAR AL SIGUIENTE WAYPOINT
    # --------------------------------------------------

    def next_waypoint(self):

        if self.wp_index == len(self.waypoints) - 1:
            self.goal_reached_pub.publish(Bool(data=True))

        self.wp_index = (self.wp_index + 1) % len(self.waypoints)
        self.meta_x, self.meta_y = self.waypoints[self.wp_index]

        self.get_logger().info(
            f"{self.id_robot} waypoint alcanzado. "
            f"Siguiente: {self.waypoints[self.wp_index]}"
        )

    # --------------------------------------------------
    # CONTROL LOOP
    # --------------------------------------------------

    def control_loop(self):

        if not self.ranges:
            return

        distance_to_goal = math.sqrt(
            (self.meta_x - self.x) ** 2 +
            (self.meta_y - self.y) ** 2
        )

        if distance_to_goal < self.tolerance:
            self.next_waypoint()

        # --------------------------------------------------
        # CONTROL NOMINAL (ley exponencial, sección 3 del paper)
        # --------------------------------------------------

        v_meta, w_meta = self.controller.ley_control(
            self.meta_x, self.meta_y
        )
        v_meta = max(-self.vmax, min(self.vmax, v_meta))
        w_meta = max(-self.wmax, min(self.wmax, w_meta))

        # --------------------------------------------------
        # MÓDULO 1 — "reaching the goal": QP sobre el FVP
        # --------------------------------------------------

        u_star, self.constraints, self.vertices = self.pva.apply(
            (v_meta, w_meta), self.ranges
        )

        # --------------------------------------------------
        # MÓDULO 2 — "boundary following" (con salida activa)
        # --------------------------------------------------

        estaba = self.deadlock.en_deadlock

        u_final, en_deadlock = self.deadlock.apply(
            u_star, self.ranges, self.vertices,
            distancia=distance_to_goal, alpha=self.controller.alpha,
        )
        v_safe = max(-self.vmax, min(self.vmax, float(u_final[0])))
        w_safe = max(-self.wmax, min(self.wmax, float(u_final[1])))

        # DEBUG temporal — transiciones RG <-> BF y estado del bordeo.
        if en_deadlock != estaba:
            modo = "BF (boundary following)" if en_deadlock else "RG (reaching the goal)"
            self.get_logger().info(
                f"[V3] transición -> {modo} | V(z)={self.deadlock.v_z:.3f} "
                f"V_block={self.deadlock.v_block:.3f} "
                f"pos=({self.x:.3f},{self.y:.3f})"
            )
        if en_deadlock:
            self.get_logger().info(
                f"[BF-V3] dir={self.deadlock.selected_direction} "
                f"seguida={self.deadlock.selected_constraint} "
                f"vertex={self.deadlock.selected_vertex} "
                f"V(z)={self.deadlock.v_z:.3f} V_block={self.deadlock.v_block:.3f} "
                f"pos=({self.x:.3f},{self.y:.3f}) theta={math.degrees(self.theta):.1f} "
                f"cmd=(v={v_safe:.3f},w={w_safe:.3f})"
            )

        # --------------------------------------------------
        # PUBLICAR PVA (para pva_plotter)
        # --------------------------------------------------

        pva_msg = PVAConstraints()

        pva_msg.id_robot = self.id_robot

        pva_msg.a = [float(c[0]) for c in self.constraints]
        pva_msg.b = [float(c[1]) for c in self.constraints]
        pva_msg.c = [float(c[2]) for c in self.constraints]

        pva_msg.v_meta = float(v_meta)
        pva_msg.w_meta = float(w_meta)

        pva_msg.v_estrella = float(v_safe)
        pva_msg.w_estrella = float(w_safe)

        pva_msg.en_deadlock  = bool(en_deadlock)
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
        pva_msg.v_z_anterior = float(self.deadlock.v_block)

        seguida = self.deadlock.selected_constraint
        if seguida is not None:
            pva_msg.restriccion_a = float(seguida[0])
            pva_msg.restriccion_b = float(seguida[1])
            pva_msg.restriccion_c = float(seguida[2])

        rayos_distancia, rayos_angulo = self.pva.sampled_rays(self.ranges)
        pva_msg.rayos_distancia = [float(d) for d in rayos_distancia]
        pva_msg.rayos_angulo    = [float(a) for a in rayos_angulo]
        pva_msg.d_seguro        = float(self.pva.d_seguro)
        pva_msg.d_influencia    = float(self.pva.d_influencia)

        self.pva_pub.publish(pva_msg)

        # --------------------------------------------------
        # PUBLICAR VELOCIDADES
        # --------------------------------------------------

        twist = Twist()
        twist.linear.x  = float(v_safe)
        twist.angular.z = float(w_safe)

        self.cmd_pub.publish(twist)


def main(args=None):

    rclpy.init(args=args)

    node = NavigateWaypointsV3()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
