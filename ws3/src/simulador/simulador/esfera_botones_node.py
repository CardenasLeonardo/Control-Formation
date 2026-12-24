#!/usr/bin/env python3
"""Identificador de botones del mando (modulo secundario de T-269).

Spawnea una fila de esferas, una por boton de /joy. Al presionar un boton,
su esfera sube; al soltarlo, baja. Ademas imprime el indice del boton y el
nombre convencional del mando Xbox, para mapear que indice corresponde a
que boton fisico.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from gazebo_msgs.srv import SpawnEntity, SetEntityState


# Nombres convencionales del mando Xbox con el driver 'joy' estandar en Linux.
# Es una referencia; el proposito de este nodo es justamente verificarlo.
NOMBRES_XBOX = ['A', 'B', 'X', 'Y', 'LB', 'RB', 'VIEW', 'MENU',
                'XBOX', 'L3', 'R3']


def _sdf_esfera(name, color='1.0 0.6 0.0 1.0', radius=0.15):
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <link name="link">
      <kinematic>true</kinematic>
      <visual name="visual">
        <transparency>0.4</transparency>
        <geometry><sphere><radius>{radius}</radius></sphere></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


def nombre_boton(i):
    """Nombre convencional del boton i, o 'bN' si se desconoce. Funcion pura."""
    if 0 <= i < len(NOMBRES_XBOX):
        return NOMBRES_XBOX[i]
    return f'b{i}'


class EsferaBotones(Node):
    def __init__(self):
        super().__init__('esfera_botones')
        self.declare_parameter('z_base', 0.2)
        self.declare_parameter('z_alto', 0.8)
        self.declare_parameter('sep', 0.5)
        self.declare_parameter('y', -3.0)
        self.z_base = float(self.get_parameter('z_base').value)
        self.z_alto = float(self.get_parameter('z_alto').value)
        self.sep = float(self.get_parameter('sep').value)
        self.y = float(self.get_parameter('y').value)

        self.spawn_cli = self.create_client(SpawnEntity, '/spawn_entity')
        self.move_cli = self.create_client(SetEntityState,
                                           '/gazebo/set_entity_state')
        self.spawneadas = {}      # indice -> nombre de entidad
        self.estado_prev = {}     # indice -> 0/1
        self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.get_logger().info('esfera_botones: presiona botones para identificarlos.')

    def _x(self, i):
        return (i - 5) * self.sep   # centra la fila alrededor de x=0

    def _asegurar_esfera(self, i):
        if i in self.spawneadas or not self.spawn_cli.service_is_ready():
            return
        name = f'boton_{i}'
        req = SpawnEntity.Request()
        req.name = name
        req.xml = _sdf_esfera(name)
        req.initial_pose.position.x = self._x(i)
        req.initial_pose.position.y = self.y
        req.initial_pose.position.z = self.z_base
        req.initial_pose.orientation.w = 1.0
        req.reference_frame = 'world'
        self.spawneadas[i] = name
        self.spawn_cli.call_async(req)

    def _mover(self, i, z):
        if not self.move_cli.service_is_ready():
            return
        req = SetEntityState.Request()
        req.state.name = self.spawneadas[i]
        req.state.pose.position.x = self._x(i)
        req.state.pose.position.y = self.y
        req.state.pose.position.z = z
        req.state.pose.orientation.w = 1.0
        req.state.reference_frame = 'world'
        self.move_cli.call_async(req)

    def _on_joy(self, msg):
        for i, b in enumerate(msg.buttons):
            self._asegurar_esfera(i)
            if i not in self.spawneadas:
                continue
            if b and not self.estado_prev.get(i, 0):
                self.get_logger().info(
                    f'Boton presionado: indice {i} ({nombre_boton(i)})')
                self._mover(i, self.z_alto)
            elif not b and self.estado_prev.get(i, 0):
                self._mover(i, self.z_base)
            self.estado_prev[i] = b


def main(args=None):
    rclpy.init(args=args)
    nodo = EsferaBotones()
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
