"""Variante de NavigateWaypointsV3 (single_robot_pva_deadlock_v3) para
el robot con 4 LiDARs de 180° en los laterales (ver lidar_4x.xacro) en
vez del LiDAR único de 360° centrado.

Reutiliza TODO el pipeline de NavigateWaypointsV3 (ley de control
exponencial + PVAv2 QP + DeadlockV2 boundary-following con salida)
sin tocarlo — solo sobreescribe la percepción: se suscribe a los 4
topics scan_frontal/trasero/izq/der en vez de a 'scan', y usa
pva.apply_multi(u_ref, sensores) en vez de pva.apply(u_ref, ranges),
donde cada sensor aporta su propio (ranges, rp_x, rp_y, yaw) — el
brazo de palanca RP_i real de su montaje en el chassis (mismos
valores que lidar_4x.xacro).

No modifica navigate_waypoints_pva_v3.py — el robot de 1 LiDAR 360°
sigue funcionando exactamente igual que antes.
"""

import math

import rclpy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from multi_robot_interfaces.msg import PVAConstraints

from control_nodes.navigate_waypoints_pva_v3 import NavigateWaypointsV3


class NavigateWaypointsV3_4Lidar(NavigateWaypointsV3):

    # RP_i = (rp_x, rp_y, yaw) de cada sensor respecto al origen del
    # robot (base_link) — deben coincidir EXACTO con lidar_4x.xacro
    # (rp_x/rp_y ya incluyen lidar_offset+lidar_r, el margen que separa
    # el sensor del volumen del chassis para evitar auto-detección; ver
    # comentario en ese xacro). yaw es la orientación del eje x del
    # sensor respecto al eje x del robot.
    _SENSORES_RP = {
        'frontal': (0.29,  0.0,   0.0),
        'trasero': (-0.19, 0.0,   math.pi),
        'izq':     (0.05,  0.24,  math.pi / 2),
        'der':     (0.05, -0.24, -math.pi / 2),
    }

    def __init__(self):
        # NavigateWaypointsV3.__init__ crea la suscripción a 'scan'
        # (LiDAR único), que aquí no se usa — queda huérfana sin
        # publicador, sin efecto.
        super().__init__()

        self._scans_4x = {nombre: [] for nombre in self._SENSORES_RP}

        for nombre in self._SENSORES_RP:
            topic = f'scan_{nombre}'
            self.create_subscription(
                LaserScan, topic,
                self._make_cb_scan_lateral(nombre), 10)

        self.get_logger().info(
            f"{self.id_robot} navegación v3 (4 LiDARs de 180°: "
            f"{', '.join(self._SENSORES_RP)}) iniciada."
        )

    def _make_cb_scan_lateral(self, nombre):
        def _cb(msg):
            self._scans_4x[nombre] = list(msg.ranges)
        return _cb

    def _sensores_actuales(self):
        return [
            (self._scans_4x[nombre], rp_x, rp_y, yaw)
            for nombre, (rp_x, rp_y, yaw) in self._SENSORES_RP.items()
        ]

    # ------------------------------------------------------------------
    # control_loop reimplementado: idéntico a NavigateWaypointsV3 salvo
    # dónde toma los rayos (4 sensores fundidos vía apply_multi, en vez
    # de self.ranges de un solo scan).
    # ------------------------------------------------------------------

    def control_loop(self):

        sensores = self._sensores_actuales()
        if not any(len(r) > 0 for r, _, _, _ in sensores):
            return

        distance_to_goal = math.sqrt(
            (self.meta_x - self.x) ** 2 +
            (self.meta_y - self.y) ** 2
        )

        if distance_to_goal < self.tolerance:
            self.next_waypoint()

        v_meta, w_meta = self.controller.ley_control(
            self.meta_x, self.meta_y
        )
        v_meta = max(-self.vmax, min(self.vmax, v_meta))
        w_meta = max(-self.wmax, min(self.wmax, w_meta))

        # --- Módulo 1: QP sobre el FVP fusionando los 4 sensores ---
        u_star, self.constraints, self.vertices = self.pva.apply_multi(
            (v_meta, w_meta), sensores
        )

        # --- Módulo 2: boundary following. El rayo más cercano (y su
        # restricción A,B,C) se calcula con closest_ray_multi, que usa
        # el RP_i REAL del sensor dueño de ese rayo — closest_ray()
        # sobre una lista concatenada usaría siempre self.pva.rp (el
        # brazo de palanca del sensor único/frontal), dando una
        # restricción mal orientada para cualquier rayo que venga de
        # trasero/izq/der (causa del bordeo "raro"). ---
        cercano = self.pva.closest_ray_multi(sensores)

        estaba = self.deadlock.en_deadlock

        u_final, en_deadlock = self.deadlock.apply(
            u_star, None, self.vertices,
            distancia=distance_to_goal, alpha=self.controller.alpha,
            cercano=cercano,
        )
        v_safe = max(-self.vmax, min(self.vmax, float(u_final[0])))
        w_safe = max(-self.wmax, min(self.wmax, float(u_final[1])))

        if en_deadlock != estaba:
            modo = "BF (boundary following)" if en_deadlock else "RG (reaching the goal)"
            self.get_logger().info(
                f"[V3-4LiDAR] transición -> {modo} | V(z)={self.deadlock.v_z:.3f} "
                f"V_block={self.deadlock.v_block:.3f} "
                f"pos=({self.x:.3f},{self.y:.3f})"
            )
        if en_deadlock:
            self.get_logger().info(
                f"[BF-V3-4LiDAR] dir={self.deadlock.selected_direction} "
                f"seguida={self.deadlock.selected_constraint} "
                f"vertex={self.deadlock.selected_vertex} "
                f"V(z)={self.deadlock.v_z:.3f} V_block={self.deadlock.v_block:.3f} "
                f"pos=({self.x:.3f},{self.y:.3f}) theta={math.degrees(self.theta):.1f} "
                f"cmd=(v={v_safe:.3f},w={w_safe:.3f})"
            )

        # --- Publicar PVA (para pva_plotter) ---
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

        # Radar del plotter: rayos de los 4 sensores, ya en el marco
        # del robot (sampled_rays_multi incluye el yaw de cada uno).
        rayos_distancia, rayos_angulo = self.pva.sampled_rays_multi(sensores)
        pva_msg.rayos_distancia = [float(d) for d in rayos_distancia]
        pva_msg.rayos_angulo    = [float(a) for a in rayos_angulo]
        pva_msg.d_seguro        = float(self.pva.d_seguro)
        pva_msg.d_influencia    = float(self.pva.d_influencia)

        self.pva_pub.publish(pva_msg)

        twist = Twist()
        twist.linear.x  = float(v_safe)
        twist.angular.z = float(w_safe)
        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = NavigateWaypointsV3_4Lidar()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
