#!/usr/bin/env python3
"""Puente mando -> ROS 2.

Recibe por UDP los ejes y botones de un mando Xbox leidos en Windows
(ver scripts/mando_xinput.ps1) y los publica como sensor_msgs/Joy en /joy.

Formato del datagrama UDP (texto ASCII, una linea terminada en '\\n'):
    JOY,<lx>,<ly>,<rx>,<ry>,<lt>,<rt>,<dpad_x>,<dpad_y>,<b0>,<b1>,...,<bN>
donde los ejes son flotantes en [-1,1] (gatillos en [0,1]) y los botones
son 0/1. dpad_x/dpad_y son el D-pad como ejes (-1/0/1), igual que el driver
'joy' estandar de Linux (ejes 6 y 7) para un mando Xbox; dpad_y = +1 es
arriba (igual que XInput, sin invertir). El resto del orden de ejes/botones
replica el de sensor_msgs/Joy de ese driver.

Se eligio texto sobre UDP (no binario) para que el datagrama sea legible
al depurar con `nc -ul <puerto>` y trivial de generar desde PowerShell.
"""
import socket

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy


class PuenteMando(Node):
    def __init__(self, **kwargs):
        super().__init__('puente_mando', **kwargs)
        # 0.0.0.0 escucha en todas las interfaces de WSL, de modo que el
        # datagrama que llega desde Windows por la IP de eth0 se recibe.
        self.declare_parameter('bind_ip', '0.0.0.0')
        self.declare_parameter('puerto', 9001)
        self.declare_parameter('frame_id', 'joy')
        # T-306: segundo mando (robot intruso) corre una segunda instancia
        # de este nodo en otro puerto UDP, publicando en un tópico propio
        # (p. ej. /joy2) para no mezclarse con el mando de la formación.
        self.declare_parameter('topico_salida', '/joy')

        bind_ip = self.get_parameter('bind_ip').value
        puerto = int(self.get_parameter('puerto').value)
        self.frame_id = self.get_parameter('frame_id').value
        topico_salida = self.get_parameter('topico_salida').value

        self.pub = self.create_publisher(Joy, topico_salida, 10)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind_ip, puerto))
        self.sock.setblocking(False)

        # 200 Hz de sondeo cubre con holgura los ~30-50 Hz del emisor sin
        # bloquear el executor; cada tick drena todos los datagramas en cola
        # y publica solo el ultimo (el estado mas reciente del mando).
        self.timer = self.create_timer(1.0 / 200.0, self._tick)
        self.get_logger().info(
            f'puente_mando escuchando UDP en {bind_ip}:{puerto}, '
            f'publicando {topico_salida}'
        )

    def _tick(self):
        ultimo = None
        while True:
            try:
                datos, _ = self.sock.recvfrom(1024)
            except BlockingIOError:
                break
            except OSError:
                break
            ultimo = datos
        if ultimo is not None:
            self._publicar(ultimo)

    def _publicar(self, datos):
        msg = self.parsear(datos)
        if msg is None:
            return
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)

    @staticmethod
    def parsear(datos):
        """Convierte un datagrama en un Joy. Devuelve None si es invalido.

        Metodo estatico y puro para poder probarlo sin ROS.
        """
        try:
            texto = datos.decode('ascii', errors='ignore').strip()
        except Exception:
            return None
        if not texto.startswith('JOY,'):
            return None
        partes = texto.split(',')[1:]
        if len(partes) < 8:
            return None
        try:
            # 8 ejes fijos: lx, ly, rx, ry, lt, rt, dpad_x, dpad_y (T-281:
            # D-pad como ejes 6/7, igual que el driver 'joy' estándar de
            # Linux); el resto son botones.
            ejes = [float(p) for p in partes[:8]]
            botones = [int(float(p)) for p in partes[8:]]
        except ValueError:
            return None
        msg = Joy()
        msg.axes = ejes
        msg.buttons = botones
        return msg


def main(args=None):
    rclpy.init(args=args)
    nodo = PuenteMando()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.sock.close()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
