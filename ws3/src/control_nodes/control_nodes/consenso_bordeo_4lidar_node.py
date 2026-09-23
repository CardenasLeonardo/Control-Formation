import math

import rclpy
from sensor_msgs.msg import LaserScan

from control_nodes.consenso_bordeo_node import ConsensoBordeoNode


class ConsensoBordeo4LidarNode(ConsensoBordeoNode):
    """Variante de ConsensoBordeoNode para el robot con 4 LiDARs de
    180° en los laterales (ver lidar_4x.xacro) en vez del LiDAR único
    de 360° centrado.

    Reutiliza TODO el pipeline de ConsensoBordeoNode (consenso + ley de
    control + DeadlockV2 + bordeo/reincorporación) sin tocarlo — solo
    sobreescribe la parte de percepción:

      - se suscribe a los 4 topics scan_frontal/trasero/izq/der en vez
        de a 'scan'.
      - en vez de pva.apply(u_ref, ranges) usa
        pva.apply_multi(u_ref, sensores), donde cada sensor aporta su
        propio (ranges, rp_x, rp_y, yaw) — el brazo de palanca RP_i
        real de su montaje en el chassis (mismos valores que
        lidar_4x.xacro), no el escalar `rp` único del caso 360°.

    Las restricciones de los 4 sensores actúan sobre el MISMO FVP
    (v, w) del robot — se combinan (unión simple) antes del QP, igual
    que si un solo sensor viera todos esos rayos (ver
    PVAv2.build_constraints_multi).

    No modifica consenso_bordeo_node.py — el robot de 1 LiDAR 360°
    sigue funcionando exactamente igual que antes.
    """

    # RP_i = (rp_x, rp_y, yaw) de cada sensor respecto al origen del
    # robot (base_link) — deben coincidir EXACTO con lidar_4x.xacro
    # (rp_x/rp_y ya incluyen lidar_offset+lidar_r, el margen que separa
    # el sensor del volumen del chassis para evitar auto-detección; ver
    # comentario en ese xacro). yaw es la orientación del eje x del
    # sensor respecto al eje x del robot.
    _SENSORES_RP = {
        'frontal': (0.29,  0.0,  0.0),
        'trasero': (-0.19, 0.0,  math.pi),
        'izq':     (0.05,  0.24,  math.pi / 2),
        'der':     (0.05, -0.24, -math.pi / 2),
    }

    def __init__(self):
        # ConsensoBordeoNode.__init__ crea la suscripción a 'scan' (LiDAR
        # único) que aquí no se usa — queda huérfana sin publicador, sin
        # efecto, y se deja así para no bifurcar el __init__ completo.
        super().__init__()

        self._scans_4x = {nombre: [] for nombre in self._SENSORES_RP}

        for nombre in self._SENSORES_RP:
            topic = f'scan_{nombre}'
            self.create_subscription(
                LaserScan, topic,
                self._make_cb_scan_lateral(nombre), 10)

        self.get_logger().info(
            f"{self.id_robot} | consenso_bordeo_4lidar — "
            f"4 LiDARs de 180° ({', '.join(self._SENSORES_RP)})")

    def _make_cb_scan_lateral(self, nombre):
        def _cb(msg):
            self._scans_4x[nombre] = list(msg.ranges)
        return _cb

    def _sensores_actuales(self):
        """Lista (ranges, rp_x, rp_y, yaw) para pva.apply_multi/
        build_constraints_multi — sensores sin datos aún se omiten
        (build_constraints_multi ya ignora listas vacías)."""
        return [
            (self._scans_4x[nombre], rp_x, rp_y, yaw)
            for nombre, (rp_x, rp_y, yaw) in self._SENSORES_RP.items()
        ]

    # ------------------------------------------------------------------
    # Overrides mínimos: todo punto donde ConsensoBordeoNode usaba
    # self.ranges (LiDAR único) pasa a usar self._sensores_actuales()
    # (los 4 LiDARs). El resto de control_loop se reutiliza tal cual
    # reimplementándolo aquí solo donde cambia.
    # ------------------------------------------------------------------

    def control_loop(self):
        if not self.virtual_ready or self.virtual_state is None:
            self.cmd_pub.publish(self._twist_cero())
            return

        sensores = self._sensores_actuales()
        hay_datos = any(len(r) > 0 for r, _, _, _ in sensores)

        if not self._vs_en_marcha:
            self.cmd_pub.publish(self._twist_cero())
            if hay_datos:
                u_star, cons, _v = self.pva.apply_multi((0.0, 0.0), sensores)
                self._pub_pva_debug(0.0, 0.0, u_star[0], u_star[1], cons, False)
            return

        s = (self.x, self.y, self.theta)
        neighbors = self._active_neighbors()

        beta = self._beta_actual()
        result = self.consensus.step(
            s, neighbors, self.virtual_state, self.follower_index,
            self.n_robots, self.angulo_v, self.d, beta)

        if result is None:
            a, alpha = 0.0, 0.0
            v_ref, w_ref = 0.0, 0.0
        else:
            a, alpha = result
            v_ref, w_ref = self.control_law.compute(a, alpha)

        # --- PVA v2 multi-sensor: u_ref -> u* combinando los 4 LiDARs ---
        u_star, constraints, vertices = self.pva.apply_multi((v_ref, w_ref), sensores)

        slot_x, slot_y = self._mi_slot()
        dist_slot  = math.hypot(slot_x - self.x, slot_y - self.y)
        alpha_slot = math.atan2(slot_y - self.y, slot_x - self.x) - self.theta
        while alpha_slot >  math.pi:
            alpha_slot -= 2 * math.pi
        while alpha_slot < -math.pi:
            alpha_slot += 2 * math.pi

        was_bordeo = self.deadlock.en_deadlock
        # El rayo más cercano (y su restricción A,B,C) se calcula con
        # closest_ray_multi, que usa el RP_i REAL del sensor dueño de
        # ese rayo — closest_ray(ranges_concatenados) usaría siempre
        # self.pva.rp (el brazo de palanca del sensor único/frontal),
        # dando una restricción mal orientada para cualquier rayo que
        # venga de trasero/izq/der. Ese era el motivo del bordeo raro.
        cercano = self.pva.closest_ray_multi(sensores)
        u_final, en_bordeo = self.deadlock.apply(
            u_star, None, vertices,
            distancia=dist_slot, alpha=alpha_slot, cercano=cercano)
        u_final = (
            max(-self.vmax, min(self.vmax, float(u_final[0]))),
            max(-self.wmax, min(self.wmax, float(u_final[1]))),
        )

        if en_bordeo and not was_bordeo:
            self.get_logger().info(
                f"{self.id_robot} ENTRA en bordeo (dist_slot={dist_slot:.2f})")
        elif was_bordeo and not en_bordeo:
            self._t_salio_bordeo = self.get_clock().now().nanoseconds / 1e9
            self.get_logger().info(
                f"{self.id_robot} SALE de bordeo — reincorporando a la V")
        self._en_bordeo = en_bordeo

        self._pub_pva_debug(v_ref, w_ref, u_final[0], u_final[1], constraints, en_bordeo)

        from geometry_msgs.msg import Twist
        tw = Twist()
        tw.linear.x  = float(u_final[0])
        tw.angular.z = float(u_final[1])
        self.cmd_pub.publish(tw)

    @staticmethod
    def _twist_cero():
        from geometry_msgs.msg import Twist
        return Twist()



def main(args=None):
    rclpy.init(args=args)
    node = ConsensoBordeo4LidarNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
