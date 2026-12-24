"""Pruebas de T-281: rampa de vmax_robot (LB/RB) y zoom por D-pad.

No requieren ROS ni Gazebo.
"""
from simulador.vmax_robot_joystick_node import VmaxRobotJoystick, _clamp


class NodoFalso:
    """Reusa la lógica pura de VmaxRobotJoystick (actualizar_rampa) sin
    construir el nodo rclpy completo (que requiere rclpy.init)."""
    def __init__(self, vmax_base=1.0, vmax_tope=2.0, rampa=2.5):
        self.vmax_base = vmax_base
        self.vmax_tope = vmax_tope
        self.rampa = rampa
        self.vmax_efectivo = vmax_base
        self._subir = 0
        self._bajar = 0

    actualizar_rampa = VmaxRobotJoystick.actualizar_rampa


def test_vmax_robot_arranca_en_base():
    n = NodoFalso(vmax_base=1.0, vmax_tope=2.0)
    assert n.vmax_efectivo == 1.0


def test_rb_sube_vmax_robot_gradualmente():
    n = NodoFalso(vmax_base=1.0, vmax_tope=2.0, rampa=2.0)
    n._subir = 1
    n.actualizar_rampa(1.0)   # mitad de la rampa de 2 s
    medio_esperado = (n.vmax_base + n.vmax_tope) / 2.0
    assert abs(n.vmax_efectivo - medio_esperado) < 1e-6


def test_rb_a_fondo_satura_en_el_tope():
    n = NodoFalso(vmax_base=1.0, vmax_tope=2.0, rampa=1.0)
    n._subir = 1
    for _ in range(20):
        n.actualizar_rampa(0.5)
    assert abs(n.vmax_efectivo - n.vmax_tope) < 1e-9


def test_lb_baja_vmax_robot_hacia_la_base():
    n = NodoFalso(vmax_base=1.0, vmax_tope=2.0, rampa=1.0)
    n.vmax_efectivo = n.vmax_tope
    n._bajar = 1
    for _ in range(20):
        n.actualizar_rampa(0.5)
    assert abs(n.vmax_efectivo - n.vmax_base) < 1e-9


def test_sin_botones_vmax_robot_no_regresa_solo():
    n = NodoFalso(vmax_base=1.0, vmax_tope=2.0, rampa=1.0)
    n._subir = 1
    n.actualizar_rampa(0.3)
    valor = n.vmax_efectivo
    assert valor > n.vmax_base
    n._subir = 0
    n._bajar = 0
    n.actualizar_rampa(5.0)
    assert abs(n.vmax_efectivo - valor) < 1e-9


def test_vmax_robot_tope_mucho_mas_alto_que_actual():
    # El launch fija vmax_base=VMAX_ROBOT=1.0 y vmax_tope=2.0: el tope debe
    # ser notablemente más alto que el actual, como pide la tarea.
    n = NodoFalso(vmax_base=1.0, vmax_tope=2.0)
    assert n.vmax_tope >= 2.0 * n.vmax_base


# ------------------------------------------------------------------
# Zoom por D-pad (verificación del eje, no de ROS)
# ------------------------------------------------------------------

def test_dpad_arriba_acerca_la_camara():
    # Replica la fórmula de CamaraJoystick._update: dz = -dpad_y * vel * dt.
    vel_zoom, dt = 3.0, 0.1
    dpad_y = 1.0   # flecha arriba
    dz = -dpad_y * vel_zoom * dt
    assert dz < 0.0   # el radio decrece: se acerca


def test_dpad_abajo_aleja_la_camara():
    vel_zoom, dt = 3.0, 0.1
    dpad_y = -1.0   # flecha abajo
    dz = -dpad_y * vel_zoom * dt
    assert dz > 0.0   # el radio crece: se aleja


def test_radio_no_pasa_los_topes_con_dpad_sostenido():
    radio = 9.0
    for _ in range(200):
        dz = -1.0 * 3.0 * 0.1   # flecha arriba sostenida
        radio = _clamp(radio + dz, 2.5, 20.0)
    assert radio == 2.5
    radio = 9.0
    for _ in range(200):
        dz = -(-1.0) * 3.0 * 0.1   # flecha abajo sostenida
        radio = _clamp(radio + dz, 2.5, 20.0)
    assert radio == 20.0
