import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from multi_robot_interfaces.msg import RobotState
from multi_robot_interfaces.msg import PVAConstraints

from control_nodes.algorithms.control_law import NavControlador
from control_nodes.algorithms.pva import PVA
from control_nodes.algorithms.deadlock import Deadlock

import math
import numpy as np


class NavigateWaypoints(Node):

    def __init__(self):

        super().__init__('navigate_waypoints')

        self.id_robot = self.get_namespace().strip('/')

        # --------------------------------------------------
        # WAYPOINTS — lista de (x, y) a recorrer en ciclo
        # --------------------------------------------------

        self.declare_parameter('waypoints', [0.0, 0.0, 5.0, 0.0])
        self.declare_parameter('vmax',     1.0)
        self.declare_parameter('wmax',     1.0)
        # Radio (m) para dar un waypoint por alcanzado. Antes fijo en 2.0,
        # lo que hacía que el líder cortara las esquinas y se quedara ~medio
        # a dos metros corto de cada punto.
        self.declare_parameter('tol_waypoint', 0.4)
        self.declare_parameter('n_rayos_usados', 0)
        self.declare_parameter('en_bucle',     True)
        # Nº de waypoints iniciales que solo se recorren en la PRIMERA
        # pasada; en las vueltas siguientes el ciclo arranca desde el índice
        # 'wp_arranque'. Útil cuando el circuito parte del origen (0,0) y no
        # se quiere volver a pasar por ahí en cada vuelta: con wp_arranque=1
        # el (0,0) inicial se recorre una sola vez.
        self.declare_parameter('wp_arranque', 0)
        self.declare_parameter('d_seguro',      0.85)
        self.declare_parameter('d_influencia', 3.0)
        self.declare_parameter('xi',            2.0)
        self.declare_parameter('rp',            0.25)

        vmax        = float(self.get_parameter('vmax').value)
        wmax        = float(self.get_parameter('wmax').value)
        n_rayos_usados = int(self.get_parameter('n_rayos_usados').value) or None
        d_seguro      = float(self.get_parameter('d_seguro').value)
        d_influencia = float(self.get_parameter('d_influencia').value)
        xi            = float(self.get_parameter('xi').value)
        rp            = float(self.get_parameter('rp').value)

        raw = list(self.get_parameter('waypoints').value)

        self.waypoints = [
            (raw[i], raw[i + 1])
            for i in range(0, len(raw) - 1, 2)
        ]

        if not self.waypoints:
            self.waypoints = [(0.0, 0.0)]

        self.wp_index = 0
        self.wp_arranque = max(0, min(
            int(self.get_parameter('wp_arranque').value),
            len(self.waypoints) - 1))
        self.tolerance = float(self.get_parameter('tol_waypoint').value)

        self.meta_x, self.meta_y = self.waypoints[self.wp_index]

        # --------------------------------------------------
        # CONTROLADOR
        # --------------------------------------------------

        self.controller = NavControlador()

        # --------------------------------------------------
        # PVA — evasión instantánea, sin bordeo de obstáculos
        # --------------------------------------------------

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
            umbral_velocidad=0.05, tol_distancia=self.tolerance, pva=self.pva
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
        # PUBLISHERS
        # --------------------------------------------------

        self.cmd_pub = self.create_publisher(
            Twist,
            'cmd_vel',
            10
        )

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

        self.goal_reached_pub = self.create_publisher(
            Bool,
            'meta_final_alcanzada',
            10
        )

        # --------------------------------------------------
        # TIMER
        # --------------------------------------------------

        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            f"{self.id_robot} navegación por waypoints iniciada. "
            f"Total waypoints: {len(self.waypoints)}. "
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
            # Cerrada una vuelta: en las siguientes se omiten los primeros
            # 'wp_arranque' waypoints (tramo de entrada, p. ej. el (0,0)
            # inicial) y el ciclo continúa desde ese índice.
            self.wp_index = self.wp_arranque
        else:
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

        distance_to_goal = math.sqrt(
            (self.meta_x - self.x) ** 2 +
            (self.meta_y - self.y) ** 2
        )

        if distance_to_goal < self.tolerance:
            self.next_waypoint()

        # --------------------------------------------------
        # CONTROL NOMINAL
        # --------------------------------------------------

        v_meta, w_meta = self.controller.ley_control(
            self.meta_x,
            self.meta_y
        )

        # Saturar según vmax/wmax configurado
        v_meta = max(-self.vmax, min(self.vmax, v_meta))
        w_meta = max(-self.wmax, min(self.wmax, w_meta))

        # --------------------------------------------------
        # PVA — evasión instantánea (QP sobre las restricciones)
        # --------------------------------------------------

        u_star, self.constraints, self.vertices = self.pva.apply(
            (v_meta, w_meta), self.ranges
        )

        # --------------------------------------------------
        # DEADLOCK — detección de atasco + bordeo por tangente
        # --------------------------------------------------

        u_final, en_deadlock = self.deadlock.apply(
            (v_meta, w_meta), u_star, self.constraints, self.vertices,
            distancia=distance_to_goal, alpha=self.controller.alpha,
        )
        v_safe = max(-self.vmax, min(self.vmax, float(u_final[0])))
        w_safe = max(-self.wmax, min(self.wmax, float(u_final[1])))

        # DEBUG temporal — trazar el estado del deadlock tick a tick,
        # junto con la posición/orientación REAL del robot (odom), el
        # comando efectivamente enviado, y la restricción "más
        # bloqueante" REAL de este tick (recalculada desde cero, no la
        # rastreada) — para comparar contra selected_constraint y ver si
        # el tracking se está "clavando" mientras el polígono real
        # cambia hacia otra restricción distinta.
        if en_deadlock:
            real_best = self.deadlock.select_constraint(self.constraints, self.vertices)
            same_as_tracked = (
                self.deadlock.selected_constraint is not None and real_best is not None
                and all(
                    abs(a - b) < 1e-6
                    for a, b in zip(self.deadlock.selected_constraint, real_best)
                )
            )

            def _close(c1, c2, atol=1e-6):
                return all(abs(a - b) < atol for a, b in zip(c1, c2))

            active_now = [
                c for c in self.deadlock.active_constraints(self.constraints, self.vertices)
                if not self.deadlock.is_box_limit(c)
            ]
            real_best_is_active = (
                real_best is not None
                and any(_close(real_best, c) for c in active_now)
            )
            tracked_still_present = (
                self.deadlock.selected_constraint is not None
                and any(_close(self.deadlock.selected_constraint, c) for c in self.constraints)
            )

            self.get_logger().info(
                f"[DEADLOCK-DEBUG] en_deadlock={en_deadlock} "
                f"dir={self.deadlock.selected_direction} "
                f"tracked={self.deadlock.selected_constraint} "
                f"real_best={real_best} same={same_as_tracked} "
                f"real_best_active={real_best_is_active} "
                f"tracked_present={tracked_still_present} "
                f"n_active={len(active_now)} "
                f"vertex={self.deadlock.selected_vertex} "
                f"n_constraints={len(self.constraints)} "
                f"n_vertices={len(self.vertices)} "
                f"pos=({self.x:.4f},{self.y:.4f}) theta={math.degrees(self.theta):.2f} "
                f"cmd=(v={v_safe:.4f},w={w_safe:.4f})"
            )

        # --------------------------------------------------
        # PUBLICAR PVA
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

        pva_msg.en_deadlock = bool(en_deadlock)
        pva_msg.dir_busqueda  = int(self.deadlock.selected_direction)

        edge_sel   = self.deadlock.selected_vertex
        edge_other = self.deadlock.other_vertex
        # Solo se grafica el vértice seleccionado — desde T(1) (select_vertex
        # por intersección) no hay "otro extremo de arista" real; se repite
        # el mismo punto en ese campo del mensaje.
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

        # --------------------------------------------------
        # PUBLICAR VELOCIDADES
        # --------------------------------------------------

        twist = Twist()
        twist.linear.x = float(v_safe)
        twist.angular.z = float(w_safe)

        self.cmd_pub.publish(twist)


def main(args=None):

    rclpy.init(args=args)

    node = NavigateWaypoints()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()