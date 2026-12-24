#!/usr/bin/env python3
"""Controla una esfera en Gazebo con un mando leido desde /joy.

- Spawnea una esfera translucida kinematica (estilo vs_node) con un marcador
  al frente para ver la orientacion.
- Stick izquierdo vertical  -> avanzar/retroceder (v).
- Stick derecho horizontal   -> girar (w).
- Integra un modelo tipo uniciclo:
      x += v cos(th) dt;  y += v sin(th) dt;  th += w dt
- Zona muerta en los sticks; limites de v y w por parametro.
- Si no llega /joy en el timeout (o el mando se pierde), v=w=0: la esfera
  se detiene (no se teletransporta, solo deja de moverse).
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from gazebo_msgs.srv import SpawnEntity, SetEntityState


CYAN = '0.0 0.8 0.9 1.0'
RED = '1.0 0.1 0.1 1.0'


def _make_sdf_esfera(name, color=CYAN, radius=0.20, transparency=0.55,
                     marker_color=RED):
    """Esfera translucida kinematica con un pequeno marcador al frente (+X).

    Colision minima (1 mm) para no generar bounding-box que estorbe, igual
    que en vs_node. El marcador es una caja alargada sobre +X del mismo link,
    de modo que gira junto con la esfera al reorientarla.
    """
    m = radius + 0.12
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <link name="link">
      <kinematic>true</kinematic>
      <visual name="cuerpo">
        <transparency>{transparency}</transparency>
        <geometry><sphere><radius>{radius}</radius></sphere></geometry>
        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
        </material>
      </visual>
      <visual name="marcador">
        <pose>{m} 0 0 0 0 0</pose>
        <geometry><box><size>0.20 0.05 0.05</size></box></geometry>
        <material>
          <ambient>{marker_color}</ambient>
          <diffuse>{marker_color}</diffuse>
        </material>
      </visual>
      <collision name="col">
        <geometry><box><size>0.001 0.001 0.001</size></box></geometry>
      </collision>
    </link>
  </model>
</sdf>"""


def aplicar_zona_muerta(valor, zm):
    """Anula la entrada dentro de la zona muerta y reescala el resto a [-1,1].

    Funcion pura: facil de probar sin ROS.
    """
    if abs(valor) <= zm:
        return 0.0
    signo = 1.0 if valor > 0 else -1.0
    return signo * (abs(valor) - zm) / (1.0 - zm)


def integrar_uniciclo(x, y, th, v, w, dt):
    """Un paso del modelo cinematico de uniciclo. Funcion pura."""
    x2 = x + v * math.cos(th) * dt
    y2 = y + v * math.sin(th) * dt
    th2 = th + w * dt
    # Normaliza th a (-pi, pi] para que no crezca sin cota.
    th2 = (th2 + math.pi) % (2.0 * math.pi) - math.pi
    return x2, y2, th2


def yaw_a_quaternion(th):
    """Quaternion (x,y,z,w) de una rotacion pura en Z. Funcion pura."""
    return (0.0, 0.0, math.sin(th / 2.0), math.cos(th / 2.0))


class EsferaJoystick(Node):
    def __init__(self):
        super().__init__('esfera_joystick')

        self.declare_parameter('nombre', 'esfera_piloto')
        self.declare_parameter('x0', 0.0)
        self.declare_parameter('y0', 0.0)
        self.declare_parameter('z', 0.3)
        self.declare_parameter('radio', 0.20)
        self.declare_parameter('v_max', 0.4)      # m/s
        self.declare_parameter('w_max', 0.3)      # rad/s
        self.declare_parameter('zona_muerta', 0.12)
        self.declare_parameter('eje_avance', 1)   # stick izq vertical
        self.declare_parameter('eje_giro', 3)     # stick der horizontal
        self.declare_parameter('invertir_avance', False)
        self.declare_parameter('invertir_giro', True)
        self.declare_parameter('timeout', 0.5)    # s sin /joy -> detener
        self.declare_parameter('rate', 50.0)      # Hz de integracion

        g = lambda n: self.get_parameter(n).value
        self.nombre = g('nombre')
        self.x = float(g('x0'))
        self.y = float(g('y0'))
        self.z = float(g('z'))
        self.radio = float(g('radio'))
        self.th = 0.0
        self.v_max = float(g('v_max'))
        self.w_max = float(g('w_max'))
        self.zm = float(g('zona_muerta'))
        self.eje_avance = int(g('eje_avance'))
        self.eje_giro = int(g('eje_giro'))
        self.sa = -1.0 if g('invertir_avance') else 1.0
        self.sg = -1.0 if g('invertir_giro') else 1.0
        self.timeout = float(g('timeout'))
        self.rate = float(g('rate'))

        self.v = 0.0
        self.w = 0.0
        self.t_ultimo_joy = None
        self._spawned = False

        self.spawn_cli = self.create_client(SpawnEntity, '/spawn_entity')
        self.move_cli = self.create_client(SetEntityState,
                                           '/gazebo/set_entity_state')

        self.create_subscription(Joy, '/joy', self._on_joy, 10)

        self.dt = 1.0 / self.rate
        self.timer = self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f'esfera_joystick: v_max={self.v_max} m/s, w_max={self.w_max} rad/s, '
            f'eje_avance={self.eje_avance}, eje_giro={self.eje_giro}'
        )

    def _on_joy(self, msg):
        self.t_ultimo_joy = self.get_clock().now()
        a_av = msg.axes[self.eje_avance] if len(msg.axes) > self.eje_avance else 0.0
        a_gi = msg.axes[self.eje_giro] if len(msg.axes) > self.eje_giro else 0.0
        self.v = self.sa * aplicar_zona_muerta(a_av, self.zm) * self.v_max
        self.w = self.sg * aplicar_zona_muerta(a_gi, self.zm) * self.w_max

    def _joy_vigente(self):
        if self.t_ultimo_joy is None:
            return False
        dt = (self.get_clock().now() - self.t_ultimo_joy).nanoseconds / 1e9
        return dt <= self.timeout

    def _tick(self):
        if not self._spawned:
            self._intentar_spawn()
            return
        if not self._joy_vigente():
            self.v = 0.0
            self.w = 0.0
        self.x, self.y, self.th = integrar_uniciclo(
            self.x, self.y, self.th, self.v, self.w, self.dt)
        self._mover()

    def _intentar_spawn(self):
        if not self.spawn_cli.service_is_ready():
            return
        req = SpawnEntity.Request()
        req.name = self.nombre
        req.xml = _make_sdf_esfera(self.nombre, radius=self.radio)
        req.initial_pose.position.x = self.x
        req.initial_pose.position.y = self.y
        req.initial_pose.position.z = self.z
        req.initial_pose.orientation.w = 1.0
        req.reference_frame = 'world'
        self._spawned = True   # se dispara una sola vez
        self.spawn_cli.call_async(req)
        self.get_logger().info(f'Esfera "{self.nombre}" solicitada a Gazebo.')

    def _mover(self):
        if not self.move_cli.service_is_ready():
            return
        qx, qy, qz, qw = yaw_a_quaternion(self.th)
        req = SetEntityState.Request()
        req.state.name = self.nombre
        req.state.pose.position.x = self.x
        req.state.pose.position.y = self.y
        req.state.pose.position.z = self.z
        req.state.pose.orientation.x = qx
        req.state.pose.orientation.y = qy
        req.state.pose.orientation.z = qz
        req.state.pose.orientation.w = qw
        req.state.reference_frame = 'world'
        self.move_cli.call_async(req)


def main(args=None):
    rclpy.init(args=args)
    nodo = EsferaJoystick()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
