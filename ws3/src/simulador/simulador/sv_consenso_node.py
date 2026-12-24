import math
import time
import rclpy
from rclpy.node import Node
from multi_robot_interfaces.msg import VirtualStructureState
from nav_msgs.msg import Odometry


class SVConsensoNode(Node):
    """
    Meta-consenso de estructuras virtuales entre vecinos.

    Cada robot tiene su SV privada (publicada por sv_local_node). Este nodo
    recibe las SVs de los vecinos (vía AIRE o suscripción directa) y las
    fusiona con la propia mediante consenso simple de posición+orientación,
    produciendo una SV "consensuada" que luego publica como la SV de cada
    robot una vez fusionalada.

    Esto es una CAPA ADICIONAL de consenso encima del consenso de formación
    existente (consenso_bordeo_node). El consenso de formación sigue
    ocurriendo con la SV real del vs_node; este nodo es un segundo nivel
    de consenso donde cada robot comparte su interpretación de la VS con
    sus vecinos.

    Algoritmo simple: promedio ponderado por confianza del estado (x, y, theta)
    de todas las SVs vecinas + la propia. La confianza de cada SV se va
    actualizando según la coherencia con las demás.

    NO toca el consenso_bordeo_node ni los algoritmos existentes.
    """

    def __init__(self):
        super().__init__('sv_consenso')

        ns_completo = self.get_namespace().strip('/')
        self.id_robot = ns_completo.split('/')[-1]

        # Extraer índice numérico del id (soporta formA_robot3, robot3, etc.)
        import re
        m = re.search(r'(\d+)$', self.id_robot)
        self.follower_index = int(m.group(1)) if m else 0

        # --- Parámetros ---
        self.declare_parameter('k_consenso_sv', 0.3)   # ganancia del meta-consenso
        self.declare_parameter('confianza_inicial', 1.0)
        self.declare_parameter('radio_fusion_sv', 5.0)  # radio para fusionar SVs
        self.declare_parameter('mostrar_sv_real', True)
        self.declare_parameter('mostrar_sv_privadas', True)
        self.declare_parameter('mostrar_sv_consensuadas', True)
        self.declare_parameter('radio_sv_real', 0.6)
        self.declare_parameter('radio_sv_privada', 0.4)
        self.declare_parameter('radio_sv_consensuada', 0.5)
        self.declare_parameter('sv_real_color', 'dorado')
        self.declare_parameter('colores_robots', '')

        self.k_consenso = self.get_parameter('k_consenso_sv').value
        self.confianza_inicial = self.get_parameter('confianza_inicial').value
        self.radio_fusion = self.get_parameter('radio_fusion_sv').value

        # --- Tópicos configurables ---
        self.declare_parameter('topico_estructura_virtual', '/estructura_virtual')
        self.declare_parameter('topico_estados_robots_tx', '/estados_robots_tx')
        self.declare_parameter('topico_sv_local_base', '/sv_local')

        topico_vs = self.get_parameter('topico_estructura_virtual').value
        topico_tx = self.get_parameter('topico_estados_robots_tx').value
        self.topicos_sv_local = f'{self.get_parameter("topico_sv_local_base").value}'

        # --- Estado ---
        self.vs_real = None   # (x, y, theta) de la VS real
        self.sv_privada = None  # (x, y, theta, confianza) de mi SV privada
        self.sv_vecinos = {}    # id_robot -> (x, y, theta, confianza)
        self.neighbors_phys = {} # id_robot -> (x, y) físicos (de AIRE)
        self._last_pub = 0.0
        self._last_debug_t = 0.0

        # --- Suscripciones ---
        # La VS real (para tener referencia)
        self.create_subscription(
            __import__('multi_robot_interfaces.msg', fromlist=['RobotState']).RobotState,
            topico_vs, self.cb_vs_real, 10)

        # AIRE: estados físicos de vecinos (para saber quién está cerca)
        self.create_subscription(
            __import__('multi_robot_interfaces.msg', fromlist=['RobotState']).RobotState,
            'vecinos_rx', self.cb_vecino_fisico, 10)

        # SVs locales de todos los robots (se suscribe dinámicamente)
        # Por ahora, suscribimos a los tópicos esperados basados en n_robots
        self.declare_parameter('n_robots', 5)
        self.declare_parameter('angulo_v', 0.7854)  # pi/4
        self.declare_parameter('d_formacion', 1.0)
        self.n_robots = self.get_parameter('n_robots').value
        self.angulo_v = self.get_parameter('angulo_v').value
        self.d_formacion = self.get_parameter('d_formacion').value
        print(f"[{self.get_name()}] {self.id_robot} | n_robots={self.n_robots}, angulo_v={self.angulo_v}, d={self.d_formacion}", flush=True)
        n_robots = self.n_robots
        self.create_subscription(
            VirtualStructureState,
            f'{self.topicos_sv_local}_robot0',
            lambda msg, i=0: self.cb_sv_vecina(msg, f'robot{i}'), 10)
        if n_robots > 1:
            self.create_subscription(
                VirtualStructureState,
                f'{self.topicos_sv_local}_robot1',
                lambda msg, i=1: self.cb_sv_vecina(msg, f'robot{i}'), 10)
        if n_robots > 2:
            self.create_subscription(
                VirtualStructureState,
                f'{self.topicos_sv_local}_robot2',
                lambda msg, i=2: self.cb_sv_vecina(msg, f'robot{i}'), 10)
        if n_robots > 3:
            self.create_subscription(
                VirtualStructureState,
                f'{self.topicos_sv_local}_robot3',
                lambda msg, i=3: self.cb_sv_vecina(msg, f'robot{i}'), 10)
        if n_robots > 4:
            self.create_subscription(
                VirtualStructureState,
                f'{self.topicos_sv_local}_robot4',
                lambda msg, i=4: self.cb_sv_vecina(msg, f'robot{i}'), 10)

        # --- Publicaciones ---
        # SV consensuada final (esta es la que el visualizador usará)
        self.sv_consensuada_pub = self.create_publisher(
            VirtualStructureState, f'/sv_consensuada_{self.id_robot}', 10)

        # SV privada, después de fusionarse con consenso
        self.sv_privada_actualizada_pub = self.create_publisher(
            VirtualStructureState, f'/sv_local_{self.id_robot}', 10)

        self.create_timer(0.1, self.control_loop)
        self.get_logger().info(
            f'{self.id_robot} | SV consenso — k={self.k_consenso}, '
            f'radio_fusion={self.radio_fusion}')
        print(f"[{self.get_name()}] {self.id_robot} | SV consenso — k={self.k_consenso}, radio_fusion={self.radio_fusion}", flush=True)

        # Parsear colores_robots
        self.colores_robots = {}
        for par in str(self.get_parameter('colores_robots').value).split(','):
            par = par.strip()
            if ':' not in par:
                continue
            rid, col = par.split(':', 1)
            self.colores_robots[rid.strip()] = col.strip()

        print(f"[{self.get_name()}] {self.id_robot} | Colores de robots: {self.colores_robots}", flush=True)
        print(f"[{self.get_name()}] {self.id_robot} | Mostrar SV real={self.get_parameter('mostrar_sv_real').value}, privadas={self.get_parameter('mostrar_sv_privadas').value}, consensuadas={self.get_parameter('mostrar_sv_consensuadas').value}", flush=True)

    def cb_vs_real(self, msg):
        self.vs_real = (msg.x, msg.y, msg.theta)

    def cb_vecino_fisico(self, msg):
        self.neighbors_phys[msg.id_robot] = (msg.x, msg.y)

    def _compute_offset(self, theta_v):
        """Calcula el offset de este robot según su posición en la formación V."""
        n_followers = self.n_robots - 1
        n_left = n_followers // 2
        n_right = n_followers - n_left

        def rot(theta, vx, vy):
            c, s = math.cos(theta), math.sin(theta)
            return c*vx - s*vy, s*vx + c*vy

        if self.follower_index == 0:
            # Líder: no tiene offset
            return (0.0, 0.0)

        if self.follower_index <= n_left:
            # Lado izquierdo
            k = self.follower_index
            ox, oy = rot(theta_v + self.angulo_v, -k * self.d_formacion, 0.0)
        else:
            # Lado derecho
            k = self.follower_index - n_left
            ox, oy = rot(theta_v - self.angulo_v, -k * self.d_formacion, 0.0)

        return (ox, oy)

    def cb_sv_vecina(self, msg, id_vecino):
        # Solo considerar vecinos físicos cercanos
        if id_vecino in self.neighbors_phys:
            nx, ny = self.neighbors_phys[id_vecino]
            sx, sy = msg.x, msg.y
            if math.hypot(nx - sx, ny - sy) < self.radio_fusion * 2:
                self.sv_vecinos[id_vecino] = (
                    msg.x, msg.y, msg.theta, msg.confianza)
                print(f"[{self.get_name()}] {self.id_robot} | SV vecina recibida de {id_vecino}: ({msg.x:.2f}, {msg.y:.2f}, theta={msg.theta:.2f}, conf={msg.confianza:.2f})", flush=True)

    def control_loop(self):
        if self.vs_real is None:
            return

        x_v, y_v, theta_v = self.vs_real

        # SV privada inicial = VS real + offset del robot (cada robot tiene
        # su propia idea de la formación basada en su posición en la V)
        if self.sv_privada is None:
            # Calcular offset del robot
            offset_x, offset_y = self._compute_offset(theta_v)
            self.sv_privada = (x_v + offset_x, y_v + offset_y, theta_v, self.confianza_inicial)
            print(f"[{self.get_name()}] {self.id_robot} | SV privada inicializada: offset=({offset_x:.2f}, {offset_y:.2f}), SV=({self.sv_privada[0]:.2f}, {self.sv_privada[1]:.2f}, theta={self.sv_privada[2]:.2f})", flush=True)
            return

        # --- Consenso con vecinos ---
        n_vecinos = len(self.sv_vecinos)
        if self.sv_vecinos:
            # Promedio ponderado por confianza
            total_conf = 0.0
            sum_x, sum_y, sum_sin, sum_cos = 0.0, 0.0, 0.0, 0.0

            # Incluir mi propia SV
            px, py, pth, pconf = self.sv_privada
            total_conf += pconf
            sum_x += px * pconf
            sum_y += py * pconf
            sum_sin += math.sin(pth) * pconf
            sum_cos += math.cos(pth) * pconf

            for (nx, ny, nth, nconf) in self.sv_vecinos.values():
                total_conf += nconf
                sum_x += nx * nconf
                sum_y += ny * nconf
                sum_sin += math.sin(nth) * nconf
                sum_cos += math.cos(nth) * nconf

            if total_conf > 0:
                # Posición consensuada
                cx = sum_x / total_conf
                cy = sum_y / total_conf
                cth = math.atan2(sum_sin, sum_cos)

                # Ajustar mi SV hacia el consenso (con ganancia)
                dx = cx - self.sv_privada[0]
                dy = cy - self.sv_privada[1]
                dth = cth - self.sv_privada[2]
                while dth > math.pi:
                    dth -= 2 * math.pi
                while dth < -math.pi:
                    dth += 2 * math.pi

                k = self.k_consenso
                new_x = self.sv_privada[0] + k * dx
                new_y = self.sv_privada[1] + k * dy
                new_th = self.sv_privada[2] + k * dth
                new_conf = min(1.0, self.sv_privada[3] + 0.01)  # augment confidence

                self.sv_privada = (new_x, new_y, new_th, new_conf)

        print(f"[{self.get_name()}] {self.id_robot} | Publicando SV privada: ({self.sv_privada[0]:.2f}, {self.sv_privada[1]:.2f}, theta={self.sv_privada[2]:.2f}, conf={self.sv_privada[3]:.2f})", flush=True)
        # Publicar SV privada actualizada
        msg = VirtualStructureState()
        msg.id_robot = self.id_robot
        msg.x = self.sv_privada[0]
        msg.y = self.sv_privada[1]
        msg.theta = self.sv_privada[2]
        msg.confianza = self.sv_privada[3]
        self.sv_privada_actualizada_pub.publish(msg)

        # Publicar SV consensuada (la fusión completa con vecinos)
        if self.sv_vecinos:
            # Calcular SV consensuada con todos
            total_conf = 0.0
            sum_x, sum_y, sum_sin, sum_cos = 0.0, 0.0, 0.0, 0.0

            total_conf += self.sv_privada[3]
            sum_x += self.sv_privada[0] * self.sv_privada[3]
            sum_y += self.sv_privada[1] * self.sv_privada[3]
            sum_sin += math.sin(self.sv_privada[2]) * self.sv_privada[3]
            sum_cos += math.cos(self.sv_privada[2]) * self.sv_privada[3]

            for (nx, ny, nth, nconf) in self.sv_vecinos.values():
                total_conf += nconf
                sum_x += nx * nconf
                sum_y += ny * nconf
                sum_sin += math.sin(nth) * nconf
                sum_cos += math.cos(nth) * nconf

            if total_conf > 0:
                cx = sum_x / total_conf
                cy = sum_y / total_conf
                cth = math.atan2(sum_sin, sum_cos)

                msg_c = VirtualStructureState()
                msg_c.id_robot = self.id_robot
                msg_c.x = cx
                msg_c.y = cy
                msg_c.theta = cth
                msg_c.confianza = 1.0
                self.sv_consensuada_pub.publish(msg_c)
                print(f"[{self.get_name()}] {self.id_robot} | Publicando SV consensuada: ({cx:.2f}, {cy:.2f}, theta={cth:.2f})", flush=True)

        # Debug cada 10 ciclos (~1 seg)
        if time.time() - self._last_debug_t > 1.0:
            self._last_debug_t = time.time()
            print(f"[{self.get_name()}] {self.id_robot} | SV privada: ({self.sv_privada[0]:.2f}, {self.sv_privada[1]:.2f}, {self.sv_privada[2]:.2f}) conf={self.sv_privada[3]:.2f} | vecinos: {n_vecinos}", flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = SVConsensoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
