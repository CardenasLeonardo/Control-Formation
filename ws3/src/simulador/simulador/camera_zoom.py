import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from gazebo_msgs.srv import SetEntityState


class CameraZoom(Node):
    """
    Acerca la cámara cenital (baja su altura y la centra en el robot) cuando
    éste entra en el radio de un obstáculo, y la regresa a la vista amplia
    cuando se aleja. Da la impresión de "corte" de cámara antes/durante/después
    de esquivar cada pilar.
    """

    def __init__(self):

        super().__init__('camera_zoom')

        self.declare_parameter('nombre_entidad',  'overhead_camera')
        self.declare_parameter('topico_odom',   '/robot0/odom')
        self.declare_parameter('obstaculos',    [1.0, 2.0, 2.0, 1.0, 3.0, 2.0, 2.0, 3.0])
        self.declare_parameter('amplio_z',       7.0)
        self.declare_parameter('amplio_x',       2.0)
        self.declare_parameter('amplio_y',       2.0)
        self.declare_parameter('zoom_z',       2.5)
        self.declare_parameter('radio_zoom',  1.8)
        self.declare_parameter('tasa_actualizacion',  5.0)

        self.nombre_entidad = str(self.get_parameter('nombre_entidad').value)
        self.amplio_z       = float(self.get_parameter('amplio_z').value)
        self.amplio_x       = float(self.get_parameter('amplio_x').value)
        self.amplio_y       = float(self.get_parameter('amplio_y').value)
        self.zoom_z       = float(self.get_parameter('zoom_z').value)
        self.radio_zoom  = float(self.get_parameter('radio_zoom').value)

        raw = list(self.get_parameter('obstaculos').value)
        self.obstaculos = [(raw[i], raw[i + 1]) for i in range(0, len(raw) - 1, 2)]

        self.declare_parameter('zoom_unico', True)
        self.zoom_unico = bool(self.get_parameter('zoom_unico').value)

        self.x = None
        self.y = None
        self._last_state = None
        self._zoom_used     = False  # ya se gastó el único zoom permitido
        self._in_zoom_episode = False  # sigue dentro del acercamiento actual

        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        topico_odom = str(self.get_parameter('topico_odom').value)
        self.create_subscription(Odometry, topico_odom, self._odom_cb, 10)

        rate = float(self.get_parameter('tasa_actualizacion').value)
        self.create_timer(1.0 / rate, self._update)

        self.get_logger().info(
            f"Camera Zoom — vigilando {topico_odom}, radio de acercamiento "
            f"{self.radio_zoom} m, {len(self.obstaculos)} obstáculos"
        )

    def _odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

    def _update(self):
        if self.x is None:
            self.get_logger().warn("Camera Zoom — sin odometría todavía", throttle_duration_sec=2.0)
            return
        if not self.cli.service_is_ready():
            self.get_logger().warn("Camera Zoom — servicio /gazebo/set_entity_state no listo", throttle_duration_sec=2.0)
            return

        d_min = min(math.hypot(self.x - ox, self.y - oy) for ox, oy in self.obstaculos)
        near_obstacle = d_min < self.radio_zoom

        # zoom_unico=True: se permite un solo ciclo de zoom-in/zoom-out (el
        # primer acercamiento). Una vez que ese ciclo termina (el robot se
        # aleja de nuevo), los acercamientos posteriores a cualquier
        # obstáculo ya no disparan zoom — la cámara se queda en vista amplia.
        if self.zoom_unico:
            if near_obstacle:
                if self._zoom_used and not self._in_zoom_episode:
                    near_obstacle = False
                else:
                    self._zoom_used = True
                    self._in_zoom_episode = True
            else:
                self._in_zoom_episode = False

        if near_obstacle:
            cx, cy, cz = self.x, self.y, self.zoom_z
        else:
            cx, cy, cz = self.amplio_x, self.amplio_y, self.amplio_z

        self.get_logger().info(
            f"Camera Zoom — robot=({self.x:.2f},{self.y:.2f}) d_min={d_min:.2f} "
            f"-> cámara=({cx:.2f},{cy:.2f},{cz:.2f})",
            throttle_duration_sec=1.0
        )

        state = (round(cx, 2), round(cy, 2), round(cz, 2))
        if state == self._last_state:
            return
        self._last_state = state

        req = SetEntityState.Request()
        req.state.name = self.nombre_entidad
        req.state.pose.position.x = cx
        req.state.pose.position.y = cy
        req.state.pose.position.z = cz
        # Pitch de 90 grados (mirando hacia abajo), igual que el spawn original.
        req.state.pose.orientation.x = 0.0
        req.state.pose.orientation.y = 0.70710678
        req.state.pose.orientation.z = 0.0
        req.state.pose.orientation.w = 0.70710678
        req.state.reference_frame = 'world'

        future = self.cli.call_async(req)
        future.add_done_callback(self._on_response)

    def _on_response(self, future):
        try:
            res = future.result()
            if not res.success:
                self.get_logger().warn("Camera Zoom — SetEntityState devolvió success=False")
        except Exception as e:
            self.get_logger().error(f"Camera Zoom — falló la llamada al servicio: {e!r}")


def main(args=None):

    rclpy.init(args=args)
    node = CameraZoom()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
