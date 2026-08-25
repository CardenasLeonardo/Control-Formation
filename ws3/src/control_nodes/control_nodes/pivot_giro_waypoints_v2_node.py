import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity, SetEntityState
from multi_robot_interfaces.msg import RobotState
from std_msgs.msg import Bool

from control_nodes.algorithms.pivot_giro import PivotGiroWaypointsV2

BLUE  = '0.0 0.4 1.0 1.0'
GREEN = '0.0 0.85 0.2 1.0'
GOLD  = '1.0 0.65 0.0 1.0'


def _make_sdf_sphere(name, color, radius=0.18, transparency=0.65):
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <link name="link">
      <kinematic>true</kinematic>
      <visual name="visual">
        <transparency>{transparency}</transparency>
        <geometry><sphere><radius>{radius}</radius></sphere></geometry>
        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


def _make_sdf_diamond(name, color, size=0.35, transparency=0.65):
    # Rombo: cubo rotado 45° sobre Z, aplanado en Z para que se lea como
    # marcador en el piso visto desde la cámara cenital.
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <pose>0 0 0 0 0 0.7854</pose>
        <transparency>{transparency}</transparency>
        <geometry><box><size>{size} {size} 0.02</size></box></geometry>
        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


class PivotGiroWaypointsV2Node(Node):
    """
    Igual que PivotGiroWaypointsNode, pero usando PivotGiroWaypointsV2:
    para cada waypoint, el giro (control proporcional del error angular,
    pivote relativo) y el avance en línea recta (v_max constante) ocurren
    A LA PAR en vez de en dos etapas secuenciales — la formación nunca
    se queda quieta girando, avanza mientras se orienta.
    """

    DT       = 0.1
    RADIUS   = 0.18
    Z        = RADIUS + 0.02
    WP_SIZE  = 0.35
    WP_Z     = 0.03

    def __init__(self):
        super().__init__('pivot_giro_waypoints_v2_node')

        self.declare_parameter('n_robots',          0)
        self.declare_parameter('posiciones_iniciales', [0.0, 0.0])
        self.declare_parameter('waypoints',         [0.0, 0.0])
        self.declare_parameter('omega',             0.0)
        self.declare_parameter('v_max',              0.0)
        self.declare_parameter('theta_0',            0.0)
        self.declare_parameter('retardo_inicio',        0.0)

        self.n           = self.get_parameter('n_robots').value
        self.retardo_inicio = self.get_parameter('retardo_inicio').value
        omega            = self.get_parameter('omega').value
        v_max            = self.get_parameter('v_max').value
        theta_0          = self.get_parameter('theta_0').value

        pos_flat = list(self.get_parameter('posiciones_iniciales').value)
        wp_flat  = list(self.get_parameter('waypoints').value)
        if (self.n < 3 or self.n % 2 == 0 or omega <= 0.0 or v_max <= 0.0
                or len(pos_flat) != 2 * self.n or len(wp_flat) < 2
                or len(wp_flat) % 2 != 0):
            raise ValueError(
                "Faltan o son inválidos los parámetros requeridos "
                "(n_robots impar >= 3, omega > 0, v_max > 0, "
                "posiciones_iniciales de longitud 2*n_robots, waypoints pares)"
            )

        posiciones_iniciales = [(pos_flat[i], pos_flat[i + 1]) for i in range(0, len(pos_flat), 2)]
        self.waypoints     = [(wp_flat[i], wp_flat[i + 1]) for i in range(0, len(wp_flat), 2)]

        self.giro = PivotGiroWaypointsV2(
            posiciones_iniciales = posiciones_iniciales,
            waypoints         = self.waypoints,
            omega             = omega,
            v_max             = v_max,
            theta_0           = theta_0,
        )

        self._spawned        = False
        self._ticks_waited   = 0
        self._done_published = False

        self.spawn_cli = self.create_client(SpawnEntity,    '/spawn_entity')
        self.move_cli  = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        self.vs_pub   = self.create_publisher(RobotState, '/estructura_virtual', 10)
        self.plot_pub = self.create_publisher(RobotState, '/estados_robots_grafica', 10)
        self.done_pub = self.create_publisher(Bool, 'meta_final_alcanzada', 10)

        self.create_timer(self.DT, self.tick)
        self.get_logger().info(
            f'PivotGiroWaypointsV2 | n={self.n}  waypoints={len(self.waypoints)}  '
            f'omega={omega}rad/s  v_max={v_max}m/s  retardo_inicio={self.retardo_inicio}s'
        )

    def _spawn_all(self):
        positions = self.giro.positions()
        for i in range(self.n):
            name  = f'vs_{i}'
            color = BLUE if i == 0 else GREEN
            px, py = positions[i]
            req = SpawnEntity.Request()
            req.name                       = name
            req.xml                        = _make_sdf_sphere(name, color, self.RADIUS)
            req.initial_pose.position.x    = px
            req.initial_pose.position.y    = py
            req.initial_pose.position.z    = self.Z
            req.initial_pose.orientation.w = 1.0
            req.reference_frame            = 'world'
            self.spawn_cli.call_async(req)

        for i, (wx, wy) in enumerate(self.waypoints):
            name = f'waypoint_{i}'
            req = SpawnEntity.Request()
            req.name                       = name
            req.xml                        = _make_sdf_diamond(name, GOLD, self.WP_SIZE)
            req.initial_pose.position.x    = wx
            req.initial_pose.position.y    = wy
            req.initial_pose.position.z    = self.WP_Z
            req.initial_pose.orientation.w = 1.0
            req.reference_frame            = 'world'
            self.spawn_cli.call_async(req)

        self.get_logger().info(f'Esferas y waypoints spawneados. Esperando {self.retardo_inicio}s...')

    def _move_spheres(self):
        positions = self.giro.positions()
        for i, (px, py) in positions.items():
            req = SetEntityState.Request()
            req.state.name               = f'vs_{i}'
            req.state.pose.position.x    = px
            req.state.pose.position.y    = py
            req.state.pose.position.z    = self.Z
            req.state.pose.orientation.w = 1.0
            req.state.reference_frame    = 'world'
            self.move_cli.call_async(req)

    def _publish_state(self):
        msg = RobotState()
        msg.id_robot = 'estructura_virtual'
        msg.x        = float(self.giro.x)
        msg.y        = float(self.giro.y)
        msg.theta    = float(self.giro.theta)
        self.vs_pub.publish(msg)

        plot_msg = RobotState()
        plot_msg.id_robot = 'vs'
        plot_msg.x        = float(self.giro.x)
        plot_msg.y        = float(self.giro.y)
        plot_msg.theta    = float(self.giro.theta)
        self.plot_pub.publish(plot_msg)

    def tick(self):
        if not self._spawned:
            if self.spawn_cli.service_is_ready():
                self._spawn_all()
                self._spawned = True
            return

        if self._ticks_waited * self.DT < self.retardo_inicio:
            self._ticks_waited += 1
            self._publish_state()
            return

        if not self.move_cli.service_is_ready():
            return

        self.giro.step(self.DT)
        self._publish_state()
        self._move_spheres()

        if self.giro.done and not self._done_published:
            self._done_published = True
            self.done_pub.publish(Bool(data=True))
            self.get_logger().info('Todos los waypoints alcanzados')


def main(args=None):
    rclpy.init(args=args)
    node = PivotGiroWaypointsV2Node()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
