"""Pruebas del centroide de la Estructura Virtual por mando (T-272).

No requieren Gazebo. Se simula el paso del tiempo con marcas de tiempo
sintéticas (objetos con .nanoseconds) para probar el timeout sin reloj ROS.
"""
import math

from sensor_msgs.msg import Joy

from simulador.vs_centroide_joystick import CentroideJoystick


class Reloj:
    """Sustituto minimo de rclpy.time.Time: solo necesita restarse y dar
    .nanoseconds, que es lo unico que usa CentroideJoystick._mando_vigente."""
    def __init__(self, segundos):
        self.segundos = segundos

    def __sub__(self, otro):
        return Reloj(self.segundos - otro.segundos)

    @property
    def nanoseconds(self):
        return self.segundos * 1e9


def _joy(lx=0.0, ly=0.0, rx=0.0, ry=0.0):
    msg = Joy()
    msg.axes = [lx, ly, rx, ry, 0.0, 0.0]
    msg.buttons = []
    return msg


def test_avance_recto():
    # T-277: v_max_efectivo arranca en v_max_base (mitad de v_max por
    # defecto), no en v_max, así que el avance a fondo de stick usa ese
    # v_max_base hasta que se toque el gatillo RT.
    c = CentroideJoystick(x0=0.0, y0=0.0, theta0=0.0, v_max=0.4, w_max=0.3)
    c.actualizar_mando(_joy(ly=1.0), Reloj(0.0))
    c.step(1.0, ahora=Reloj(0.0))
    assert abs(c.x - c.v_max_base) < 1e-9
    assert abs(c.y) < 1e-9
    assert abs(c.theta) < 1e-9


def test_giro_puro_no_desplaza():
    # invertir_giro=True por defecto (coincide con esfera_joystick_node),
    # asi que ry=1.0 produce w=-w_max.
    c = CentroideJoystick(x0=1.0, y0=2.0, theta0=0.0, v_max=0.4, w_max=0.3)
    c.actualizar_mando(_joy(ry=1.0), Reloj(0.0))
    c.step(1.0, ahora=Reloj(0.0))
    assert abs(c.x - 1.0) < 1e-9     # no se traslada
    assert abs(c.y - 2.0) < 1e-9
    assert abs(c.theta - (-0.3)) < 1e-9  # pero sí gira w_max*dt (invertido)


def test_zona_muerta_en_stick():
    c = CentroideJoystick(v_max=0.4, zona_muerta=0.2)
    c.actualizar_mando(_joy(ly=0.1), Reloj(0.0))   # dentro de la zona muerta
    assert c.v == 0.0
    c.actualizar_mando(_joy(ly=0.5), Reloj(0.0))   # fuera de la zona muerta
    assert c.v > 0.0


def test_timeout_detiene():
    c = CentroideJoystick(v_max=0.4, timeout=0.5)
    c.actualizar_mando(_joy(ly=1.0), Reloj(0.0))
    assert c.v > 0.0
    # Dentro del timeout: sigue avanzando con la última v recibida.
    c.step(0.1, ahora=Reloj(0.3))
    assert c.x > 0.0
    x_antes = c.x
    # Fuera del timeout (mando perdido): v y w deben anularse en el step.
    c.step(0.1, ahora=Reloj(2.0))
    assert abs(c.x - x_antes) < 1e-9


def test_invertir_giro_por_defecto():
    # invertir_giro=True por defecto: ry positivo produce w negativo.
    c = CentroideJoystick(w_max=0.3)
    c.actualizar_mando(_joy(ry=1.0), Reloj(0.0))
    assert c.w < 0.0
    # Con invertir_giro=False, el mismo ry da w positivo.
    c2 = CentroideJoystick(w_max=0.3, invertir_giro=False)
    c2.actualizar_mando(_joy(ry=1.0), Reloj(0.0))
    assert c2.w > 0.0


def test_interfaz_minima_compatible_con_trayectoria_vs():
    c = CentroideJoystick()
    assert hasattr(c, 'x') and hasattr(c, 'y') and hasattr(c, 'theta')
    assert c.done is False
    assert c.vuelta_completada is False
    assert c.n_waypoints == 0
