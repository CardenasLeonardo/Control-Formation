import math
import re

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Int32
from multi_robot_interfaces.msg import RobotState, PVAConstraints

from control_nodes.algorithms.consensus_formation import ConsensusFormation
from control_nodes.algorithms.control_law         import PolarControlLaw
from control_nodes.algorithms.pva_v2              import PVAv2
from control_nodes.algorithms.deadlock_v2         import DeadlockV2
from control_nodes.algorithms.formaciones         import compute_offsets as _formaciones_offsets


# ------------------------------------------------------------------
# Geometría de la V — misma fórmula que ConsensusFormation._compute_offsets
# y vs_node._compute_offsets. Se replica aquí para poder calcular el SLOT
# ABSOLUTO del robot (posición meta dentro de la formación), que es lo que
# el módulo de bordeo necesita como "meta" para su V(z) de Lyapunov.
# ------------------------------------------------------------------

def _v_offsets(n_robots, theta_v, angulo_v, d):
    n_followers = n_robots - 1
    n_left  = n_followers // 2
    n_right = n_followers - n_left

    def _rot(theta):
        c, s = math.cos(theta), math.sin(theta)
        return [[c, -s], [s, c]]

    def _apply(R, vx, vy):
        return (R[0][0] * vx + R[0][1] * vy, R[1][0] * vx + R[1][1] * vy)

    R_left  = _rot(theta_v + angulo_v)
    R_right = _rot(theta_v - angulo_v)

    offsets = {0: (0.0, 0.0)}
    for k in range(1, n_left + 1):
        offsets[k] = _apply(R_left,  -k * d, 0.0)
    for k in range(1, n_right + 1):
        offsets[n_left + k] = _apply(R_right, -k * d, 0.0)
    return offsets


class ConsensoBordeoNode(Node):
    """
    Consenso de formación en V + PVA v2 + BORDEO INDIVIDUAL (boundary
    following del paper Ramírez & Zeghloul, sección 5.2) con reincorporación.

    Pipeline v2/v3 de navigate_waypoints_pva_v3, reutilizado tal cual:
    PVAv2 (QP sobre el FVP) + DeadlockV2 (RG <-> BF). La "meta" del
    deadlock es el SLOT del robot en la V (x_v + r_i).

      - Mientras el robot NO está bloqueado: consenso -> ley de control
        -> PVAv2 (QP) -> cmd_vel, y publica su estado a AIRE.

      - Al ENTRAR en bordeo (‖u*‖ ~ 0 y el robot no llegó a su slot):
          * deja de publicar su RobotState a AIRE -> AIRE lo purga por
            timeout y el consenso de los demás lo excluye sin esperarlo.
          * beta (atracción al slot) baja a 0 -> el bordeo manda.
          * cmd_vel sale del vértice s_L/s_R de DeadlockV2.

      - Al SALIR de bordeo: DIRECCIÓN LIBRE hacia el slot (no V(z) <
        V_block — esa condición asume meta ESTÁTICA, y acá el slot se
        mueve con la estructura virtual, así que V(z) puede bajar solo
        porque la meta se acercó, no porque el robot haya bordeado).
        DeadlockV2.direccion_libre() reutiliza la misma fórmula angular
        de build_constraints (A=cos, B=rp*sin) evaluada en el ángulo
        hacia el slot, y compara contra la restricción del obstáculo
        que se está bordeando: si esa dirección ya cae del lado
        permitido (o el robot ya está sobre su slot), sale.
          * vuelve a publicar su estado a AIRE.
          * beta rampa de 0 al valor nominal en 'rampa_reincorporacion' s
            -> la reincorporación al slot (que se movió con la estructura
            virtual) es suave, sin tirón.

    La estructura virtual NO espera al rezagado. El consenso siempre está
    activo; solo cambia el grafo de vecindad (vía AIRE).

    No modifica consenso_node.py ni los algoritmos — solo los reutiliza.
    """

    def __init__(self):
        super().__init__('consenso_bordeo')

        # Con namespace anidado (p. ej. '/formA/robot0', para distinguir
        # dos formaciones en el mismo mundo) solo el ÚLTIMO segmento es
        # el nombre del robot dentro de su propia V — el resto es el
        # prefijo de formación, que no debe colarse en follower_index.
        ns_completo = self.get_namespace().strip('/')
        self.id_robot = ns_completo.split('/')[-1]
        # El índice del robot dentro de SU V es el número al final del
        # id (p. ej. 'robot3' -> 3, 'formA_robot3' -> 3). Un
        # id_robot.replace('robot','') simple falla con cualquier
        # prefijo que no sea exactamente 'robot0'..'robotN' (p. ej.
        # 'formA_robot3' -> 'formA_3', int() lanza ValueError) y el
        # except silencioso mandaba a TODOS los robots al slot 0 —
        # colapsando la V entera en el vértice. re.search toma el
        # último grupo de dígitos del id, sin importar el prefijo.
        m = re.search(r'(\d+)$', self.id_robot)
        self.follower_index = int(m.group(1)) if m else 0

        # --- Parámetros de control / formación (mismos nombres que consenso_node) ---
        self.declare_parameter('k1',   1.0)
        self.declare_parameter('k2',   1.5)
        self.declare_parameter('vmax', 1.0)
        self.declare_parameter('wmax', 1.0)
        self.declare_parameter('n_robots', 5)
        self.declare_parameter('angulo_v', 0.785398)
        self.declare_parameter('d',        1.0)
        self.declare_parameter('beta',     2.0)

        # --- Parámetros PVA v2 (mismos nombres que navigate_waypoints_pva_v3) ---
        self.declare_parameter('d_seguro',      0.45)
        self.declare_parameter('d_influencia',  1.20)
        self.declare_parameter('xi',            1.0)
        self.declare_parameter('rp',            0.25)
        self.declare_parameter('n_rayos_usados', 0)

        # --- Parámetros del bordeo (DeadlockV2) ---
        # Umbral de ‖u*‖ para declarar bloqueo.
        self.declare_parameter('bordeo_umbral_velocidad', 0.05)
        # Radio (m) alrededor del slot para considerar "llegué" — DeadlockV2
        # lo usa como near_goal para la entrada y la salida del bordeo.
        self.declare_parameter('bordeo_tol_slot', 0.30)
        # Histéresis de la salida: V(z) debe bajar de V_block por más que
        # este margen para volver a "reaching the goal" (anti-rebote).
        # (se mantiene declarado por compatibilidad con DeadlockV2, pero
        # el criterio de salida real ahora es direccion_libre, no V(z))
        self.declare_parameter('margen_v_z', 0.05)
        # Histéresis del criterio de salida por DIRECCIÓN LIBRE: margen
        # algebraico exigido antes de aceptar que la dirección hacia el
        # slot ya no está bloqueada por la restricción seguida.
        self.declare_parameter('margen_direccion', 0.0)
        # Segundos de rampa de beta (0 -> nominal) al reincorporarse.
        self.declare_parameter('rampa_reincorporacion', 3.0)

        # T-281: tope de velocidad lineal de los robots controlable en vivo
        # (p. ej. con LB/RB del mando, vía vmax_robot_joystick_node). Vacío
        # por defecto (deshabilitado): el vmax declarado arriba sigue fijo
        # como siempre, igual que en los launches que no fijan este tópico.
        self.declare_parameter('topico_vmax_robot', '')

        k1   = self.get_parameter('k1').value
        k2   = self.get_parameter('k2').value
        self.vmax = self.get_parameter('vmax').value
        self.wmax = self.get_parameter('wmax').value
        self.n_robots  = self.get_parameter('n_robots').value
        self.angulo_v  = self.get_parameter('angulo_v').value
        self.d         = self.get_parameter('d').value
        self.beta_nominal = self.get_parameter('beta').value

        d_seguro     = self.get_parameter('d_seguro').value
        d_influencia = self.get_parameter('d_influencia').value
        xi           = self.get_parameter('xi').value
        rp           = self.get_parameter('rp').value
        n_rayos      = int(self.get_parameter('n_rayos_usados').value) or None

        self.bordeo_umbral   = self.get_parameter('bordeo_umbral_velocidad').value
        self.bordeo_tol_slot = self.get_parameter('bordeo_tol_slot').value
        self.rampa_reinc     = self.get_parameter('rampa_reincorporacion').value

        # --- Algoritmos: MISMO pipeline v2/v3 que navigate_waypoints_pva_v3 ---
        self.consensus   = ConsensusFormation()
        self.control_law = PolarControlLaw(k1=k1, k2=k2, vmax=self.vmax, wmax=self.wmax)
        self.pva = PVAv2(
            d_seguro=d_seguro, d_influencia=d_influencia, xi=xi, rp=rp,
            v_max=self.vmax, w_max=self.wmax, n_rayos_usados=n_rayos)

        # T-281: suscripción opcional para actualizar vmax en vivo.
        topico_vmax = str(self.get_parameter('topico_vmax_robot').value)
        if topico_vmax:
            self.create_subscription(Float32, topico_vmax, self._on_vmax_robot, 10)

        # T-284: formación activa (0=V, 1=hexágono, 2=línea), seleccionable
        # en vivo con el D-pad (formacion_selector_node). Vacío por
        # defecto (deshabilitado): self._formacion_idx se queda en 0 (V)
        # igual que siempre si no se fija este tópico en el launch.
        self.declare_parameter('topico_formacion_index', '')
        self.declare_parameter('radio_formacion', 0.0)   # 0.0 -> usar 'd' como radio
        self._formacion_idx = 0
        self._radio_formacion = (self.get_parameter('radio_formacion').value or None)
        topico_formacion = str(self.get_parameter('topico_formacion_index').value)
        if topico_formacion:
            self.create_subscription(Int32, topico_formacion, self._on_formacion_index, 10)
        self.deadlock = DeadlockV2(
            umbral_velocidad=self.bordeo_umbral,
            tol_distancia=self.bordeo_tol_slot,
            margen_v_z=self.get_parameter('margen_v_z').value,
            margen_direccion=self.get_parameter('margen_direccion').value,
            salida_habilitada=True,   # criterio de salida: dirección libre a la meta
            pva=self.pva,
        )

        # --- Estado ---
        self.x = self.y = self.theta = 0.0
        self.neighbors = {}
        self.ranges    = []
        self.virtual_state = None    # (x_v, y_v, theta_v)
        self.virtual_ready = False

        # Distancia (m) que la estructura virtual debe haberse desplazado
        # desde su primera pose recibida para que los robots empiecen a
        # moverse. Antes de eso los robots se quedan quietos en su slot —
        # sin esto giran sobre su eje al inicio (error de posición ~0 pero
        # error angular no nulo mientras la VS está detenida en retardo_inicio).
        self.declare_parameter('vs_umbral_movimiento', 0.05)
        self.vs_umbral_mov = self.get_parameter('vs_umbral_movimiento').value
        self._vs_pose_inicial = None   # primera (x_v, y_v) recibida
        self._vs_en_marcha    = False  # la VS ya se desplazó > umbral

        # Umbral de ROTACIÓN acumulada (rad), alternativo al de traslación:
        # con el centroide controlado por mando (T-272), un giro puro en
        # el sitio no desplaza (x_v, y_v) y los robots nunca arrancarían.
        # Deshabilitado por defecto (0.0) para no cambiar el comportamiento
        # de los launches existentes, que solo usan el umbral de traslación.
        self.declare_parameter('vs_umbral_rotacion', 0.0)
        self.vs_umbral_rot = self.get_parameter('vs_umbral_rotacion').value
        self._vs_theta_inicial = None   # primer theta_v recibido

        self._en_bordeo      = False
        self._t_salio_bordeo = None   # instante de la última salida de bordeo

        # --- Tópicos de la estructura virtual / consenso, configurables
        # para poder correr DOS formaciones independientes en el mismo
        # mundo (p. ej. cruce de formaciones): cada una con su propio
        # vs_node y su propio grafo AIRE, sin que sus mensajes se mezclen
        # en el mismo tópico absoluto. Por defecto son los de siempre,
        # así los launches existentes (una sola formación) no cambian.
        self.declare_parameter('topico_estructura_virtual',       '/estructura_virtual')
        self.declare_parameter('topico_estructura_virtual_lista', '/estructura_virtual_lista')
        self.declare_parameter('topico_estados_robots_tx',        '/estados_robots_tx')

        topico_vs        = self.get_parameter('topico_estructura_virtual').value
        topico_vs_lista   = self.get_parameter('topico_estructura_virtual_lista').value
        topico_estados_tx = self.get_parameter('topico_estados_robots_tx').value

        # --- ROS ---
        self.create_subscription(Odometry,   'odom',        self.cb_odom,     10)
        self.create_subscription(RobotState, 'vecinos_rx',  self.cb_neighbor, 10)
        self.create_subscription(LaserScan,  'scan',        self.cb_scan,     10)
        self.create_subscription(RobotState, topico_vs,
                                 self.cb_virtual, 10)
        self.create_subscription(Bool, topico_vs_lista,
                                 self.cb_virtual_ready, 10)

        self.state_pub = self.create_publisher(RobotState,     topico_estados_tx,         10)
        self.cmd_pub   = self.create_publisher(Twist,          'cmd_vel',                 10)
        self.pva_pub   = self.create_publisher(PVAConstraints, '/restricciones_pva',      10)
        self.plot_pub  = self.create_publisher(RobotState,     '/estados_robots_grafica', 10)

        self.create_timer(0.1, self.control_loop)
        self.get_logger().info(
            f"{self.id_robot} | consenso_bordeo (V + PVA + bordeo individual)")

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def cb_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2 * (q.w * q.z + q.x * q.y)
        cosy = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.theta = math.atan2(siny, cosy)

        # El estado a AIRE se publica SOLO si el robot no está bordeando
        # (así los vecinos lo pierden por timeout y lo excluyen). El
        # estado al plotter siempre se publica (para ver la trayectoria).
        st = RobotState()
        st.id_robot = self.id_robot
        st.x, st.y, st.theta = self.x, self.y, self.theta
        self.plot_pub.publish(st)
        if not self._en_bordeo:
            self.state_pub.publish(st)

    def cb_neighbor(self, msg):
        self.neighbors[msg.id_robot] = (msg.x, msg.y, msg.theta, self.get_clock().now())

    def cb_scan(self, msg):
        self.ranges = list(msg.ranges)

    def cb_virtual(self, msg):
        self.virtual_state = (msg.x, msg.y, msg.theta)
        if self._vs_pose_inicial is None:
            self._vs_pose_inicial = (msg.x, msg.y)
            self._vs_theta_inicial = msg.theta
        elif not self._vs_en_marcha:
            dx = msg.x - self._vs_pose_inicial[0]
            dy = msg.y - self._vs_pose_inicial[1]
            desplazada = math.hypot(dx, dy) > self.vs_umbral_mov
            # Rotación acumulada respecto del theta inicial, normalizada a
            # (-pi, pi] para que una vuelta completa no se cancele a cero.
            dtheta = (msg.theta - self._vs_theta_inicial + math.pi) % (2 * math.pi) - math.pi
            girada = self.vs_umbral_rot > 0.0 and abs(dtheta) > self.vs_umbral_rot
            if desplazada or girada:
                self._vs_en_marcha = True
                motivo = 'desplazamiento' if desplazada else 'giro'
                self.get_logger().info(
                    f"{self.id_robot} — la estructura virtual arrancó "
                    f"(por {motivo}), habilitando control")

    def cb_virtual_ready(self, msg):
        if msg.data and not self.virtual_ready:
            self.virtual_ready = True
            self.get_logger().info("VS lista — habilitando movimiento")

    def _on_vmax_robot(self, msg):
        """T-281: actualiza en vivo el tope de velocidad lineal del robot
        (control_law, PVA y la saturación final de cmd_vel), sin reconstruir
        ningún algoritmo. wmax no cambia: solo el límite lineal es ajustable."""
        nuevo = float(msg.data)
        self.vmax = nuevo
        self.control_law.vmax = nuevo
        self.pva.v_max = nuevo

    def _on_formacion_index(self, msg):
        """T-284: índice de formación activa, publicado por
        formacion_selector_node a partir del D-pad izquierda/derecha."""
        self._formacion_idx = int(msg.data)

    # ------------------------------------------------------------------
    # Utilidades
    # ------------------------------------------------------------------

    _NEIGHBOR_TIMEOUT = Duration(seconds=0.5)

    def _active_neighbors(self):
        now = self.get_clock().now()
        return {
            rid: (x, y, th)
            for rid, (x, y, th, t) in self.neighbors.items()
            if (now - t) < self._NEIGHBOR_TIMEOUT
        }

    def _mi_slot(self):
        """Posición absoluta (x, y) del slot del robot en la formación
        activa (V por defecto; T-284: hexágono/línea si _formacion_idx
        cambia), dado el estado actual de la estructura virtual."""
        x_v, y_v, th_v = self.virtual_state
        off = _formaciones_offsets(
            self._formacion_idx, self.n_robots, th_v, self.angulo_v, self.d,
            self._radio_formacion)
        rx, ry = off.get(self.follower_index, (0.0, 0.0))
        return x_v + rx, y_v + ry

    def _beta_actual(self):
        """beta con rampa de reincorporación: 0 al salir de bordeo,
        subiendo linealmente al valor nominal en rampa_reinc segundos."""
        if self._en_bordeo:
            return 0.0
        if self._t_salio_bordeo is None or self.rampa_reinc <= 0.0:
            return self.beta_nominal
        dt = (self.get_clock().now().nanoseconds / 1e9) - self._t_salio_bordeo
        if dt >= self.rampa_reinc:
            return self.beta_nominal
        return self.beta_nominal * (dt / self.rampa_reinc)

    # ------------------------------------------------------------------
    # Lazo de control
    # ------------------------------------------------------------------

    def control_loop(self):
        if not self.virtual_ready or self.virtual_state is None:
            self.cmd_pub.publish(Twist())
            return

        # No moverse hasta que la estructura virtual REALMENTE empiece a
        # avanzar (evita el giro sobre el eje mientras la VS está detenida
        # en su retardo_inicio, con los robots ya en su slot). Aun así se
        # publica el estado del PVA — así el pva_plotter tiene datos y
        # levanta su ventana desde el arranque (FVP quieto mientras espera).
        if not self._vs_en_marcha:
            self.cmd_pub.publish(Twist())
            if self.ranges:
                u_star, cons, _v = self.pva.apply((0.0, 0.0), self.ranges)
                self._pub_pva_debug(0.0, 0.0, u_star[0], u_star[1], cons, False)
            return

        s         = (self.x, self.y, self.theta)
        # Vecinos activos: los que AIRE sigue publicando. Un robot que se
        # inhabilita (entra en bordeo, deja de publicar a AIRE) desaparece
        # de aquí solo — AIRE lo purga por timeout y el consenso lo excluye
        # sin esperarlo. El consenso SIEMPRE está activo; solo cambia el
        # grafo de vecindad.
        neighbors = self._active_neighbors()

        # --- Consenso de formación (beta modulado por el estado de bordeo) ---
        beta = self._beta_actual()
        result = self.consensus.step(
            s, neighbors, self.virtual_state, self.follower_index,
            self.n_robots, self.angulo_v, self.d, beta,
            formacion_idx=self._formacion_idx, radio_formacion=self._radio_formacion)

        if result is None:
            a, alpha = 0.0, 0.0
            v_ref, w_ref = 0.0, 0.0
        else:
            a, alpha = result
            v_ref, w_ref = self.control_law.compute(a, alpha)

        # --- PVA v2 (QP sobre el FVP): u_ref -> u* ---
        u_star, constraints, vertices = self.pva.apply((v_ref, w_ref), self.ranges)

        # --- Bordeo v2: la "meta" es el SLOT del robot en la V ---
        slot_x, slot_y = self._mi_slot()
        dist_slot  = math.hypot(slot_x - self.x, slot_y - self.y)
        alpha_slot = math.atan2(slot_y - self.y, slot_x - self.x) - self.theta
        while alpha_slot >  math.pi:
            alpha_slot -= 2 * math.pi
        while alpha_slot < -math.pi:
            alpha_slot += 2 * math.pi

        was_bordeo = self.deadlock.en_deadlock
        # DeadlockV2.apply(u_star, ranges, vertices, distancia, alpha) —
        # ya trae su propio criterio de salida (salida_habilitada=True).
        u_final, en_bordeo = self.deadlock.apply(
            u_star, self.ranges, vertices,
            distancia=dist_slot, alpha=alpha_slot)
        u_final = (
            max(-self.vmax, min(self.vmax, float(u_final[0]))),
            max(-self.wmax, min(self.wmax, float(u_final[1]))),
        )

        # --- Transiciones de estado ---
        if en_bordeo and not was_bordeo:
            self.get_logger().info(
                f"{self.id_robot} ENTRA en bordeo (dist_slot={dist_slot:.2f})")
        elif was_bordeo and not en_bordeo:
            self._t_salio_bordeo = self.get_clock().now().nanoseconds / 1e9
            self.get_logger().info(
                f"{self.id_robot} SALE de bordeo — reincorporando a la V")
        self._en_bordeo = en_bordeo

        # --- Publicar ---
        self._pub_pva_debug(v_ref, w_ref, u_final[0], u_final[1], constraints, en_bordeo)

        tw = Twist()
        tw.linear.x  = float(u_final[0])
        tw.angular.z = float(u_final[1])
        self.cmd_pub.publish(tw)

    def _pub_pva_debug(self, v_ref, w_ref, v, w, constraints, en_bordeo):
        m = PVAConstraints()
        m.id_robot = self.id_robot
        m.a = [float(c[0]) for c in constraints]
        m.b = [float(c[1]) for c in constraints]
        m.c = [float(c[2]) for c in constraints]
        m.v_meta = float(v_ref)
        m.w_meta = float(w_ref)
        m.v_estrella = float(v)
        m.w_estrella = float(w)
        # Campos de deadlock si el .msg los tiene (navigate_waypoints_pva_v3
        # ya los publica); si no, se ignoran silenciosamente.
        for campo, valor in (
            ('en_deadlock', bool(en_bordeo)),
            ('dir_busqueda', int(self.deadlock.selected_direction)),
            ('v_z', float(self.deadlock.v_z)),
            ('v_z_anterior', float(self.deadlock.v_block)),
        ):
            if hasattr(m, campo):
                setattr(m, campo, valor)
        self.pva_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ConsensoBordeoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
