import rclpy
from rclpy.node import Node

from gazebo_msgs.srv import SpawnEntity
from multi_robot_interfaces.msg import RobotState, PVAConstraints


# ------------------------------------------------------------------
# SDF de una marca en el piso: cilindro plano semitransparente, sin
# colisión (los robots lo atraviesan), estático.
# ------------------------------------------------------------------

def _marca_sdf(nombre, rgba):
    r, g, b, a = rgba
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{nombre}">
    <static>true</static>
    <link name="link">
      <visual name="vis">
        <geometry><cylinder><radius>0.20</radius><length>0.02</length></cylinder></geometry>
        <material>
          <ambient>{r} {g} {b} {a}</ambient>
          <diffuse>{r} {g} {b} {a}</diffuse>
          <specular>0 0 0 1</specular>
        </material>
        <transparency>{1.0 - a}</transparency>
      </visual>
    </link>
  </model>
</sdf>"""


ROJO  = (0.85, 0.10, 0.10, 0.45)   # atrapamiento detectado
VERDE = (0.10, 0.75, 0.20, 0.45)   # robot liberado


class MarcadorBordeoNode(Node):
    """
    Deja un RASTRO en el piso de Gazebo de dónde cada robot entra y sale
    de bordeo (deadlock).

    - Se suscribe a /restricciones_pva (PVAConstraints, campo en_deadlock
      por robot — lo publica consenso_bordeo_node) para detectar las
      transiciones NO->SI (entra) y SI->NO (sale).
    - Se suscribe a /estados_robots_grafica (RobotState) para saber la
      posición del robot en el instante de la transición.
    - En cada ENTRADA spawnea una marca ROJA semitransparente bajo el
      robot; en cada SALIDA una VERDE. Las marcas son estáticas, sin
      colisión y permanecen (rastro acumulado).

    No modifica ningún nodo de control — solo escucha los tópicos que ya
    se publican.
    """

    def __init__(self):
        super().__init__('marcador_bordeo')

        self.declare_parameter('z_marca', 0.01)   # altura sobre el piso
        self.z_marca = float(self.get_parameter('z_marca').value)

        self._en_bordeo = {}   # { id_robot: bool }  estado previo
        self._pos       = {}   # { id_robot: (x, y) } última posición conocida
        self._contador  = 0    # nº de marcas spawneadas (para nombres únicos)

        self.spawn_cli = self.create_client(SpawnEntity, '/spawn_entity')

        self.create_subscription(RobotState, '/estados_robots_grafica',
                                 self._cb_estado, 20)
        self.create_subscription(PVAConstraints, '/restricciones_pva',
                                 self._cb_pva, 20)

        self.get_logger().info(
            "Marcador de bordeo — rastro rojo (entra) / verde (sale) por robot")

    # --------------------------------------------------
    def _cb_estado(self, msg):
        self._pos[msg.id_robot] = (msg.x, msg.y)

    def _cb_pva(self, msg):
        rid = msg.id_robot
        ahora = bool(msg.en_deadlock)
        antes = self._en_bordeo.get(rid, False)
        self._en_bordeo[rid] = ahora

        if ahora == antes:
            return

        pos = self._pos.get(rid)
        if pos is None:
            # Aún no llegó la posición de este robot — se pierde esta marca,
            # no vale la pena bufferear para un caso de arranque.
            return

        if ahora and not antes:
            self._spawn_marca(rid, pos, ROJO, 'entra')
        elif antes and not ahora:
            self._spawn_marca(rid, pos, VERDE, 'sale')

    # --------------------------------------------------
    def _spawn_marca(self, rid, pos, rgba, evento):
        if not self.spawn_cli.service_is_ready():
            self.get_logger().warn(
                f"/spawn_entity no listo — marca '{evento}' de {rid} omitida",
                throttle_duration_sec=2.0)
            return

        self._contador += 1
        nombre = f"marca_{rid}_{evento}_{self._contador}"

        req = SpawnEntity.Request()
        req.name                    = nombre
        req.xml                     = _marca_sdf(nombre, rgba)
        req.initial_pose.position.x = float(pos[0])
        req.initial_pose.position.y = float(pos[1])
        req.initial_pose.position.z = self.z_marca
        req.initial_pose.orientation.w = 1.0
        req.reference_frame         = 'world'

        self.spawn_cli.call_async(req)
        self.get_logger().info(
            f"{rid} {evento.upper()} bordeo -> marca "
            f"{'ROJA' if evento == 'entra' else 'VERDE'} en "
            f"({pos[0]:.2f}, {pos[1]:.2f})")


def main(args=None):
    rclpy.init(args=args)
    node = MarcadorBordeoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
