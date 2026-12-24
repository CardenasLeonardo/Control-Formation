"""Pruebas de T-277: acelerador por gatillos y cámara orbital por mando.

No requieren ROS ni Gazebo: validan la lógica pura de CentroideJoystick
(rampa de v_max_efectivo) y de CamaraJoystick (topes de zoom y de pitch),
usando una instancia ligera sin construir el nodo rclpy completo.
"""
import math

from sensor_msgs.msg import Joy

from simulador.vs_centroide_joystick import CentroideJoystick
from simulador.camara_joystick_node import _clamp, _lerp


class Reloj:
    def __init__(self, segundos):
        self.segundos = segundos

    def __sub__(self, otro):
        return Reloj(self.segundos - otro.segundos)

    @property
    def nanoseconds(self):
        return self.segundos * 1e9


def _joy(ly=0.0, lx=0.0, lt=0.0, rt=0.0):
    msg = Joy()
    msg.axes = [lx, ly, 0.0, 0.0, lt, rt]
    msg.buttons = []
    return msg


# ------------------------------------------------------------------
# Acelerador (rampa de v_max_efectivo)
# ------------------------------------------------------------------

def test_v_max_efectivo_arranca_en_base():
    c = CentroideJoystick(v_max=0.4)
    assert abs(c.v_max_efectivo - c.v_max_base) < 1e-9
    assert abs(c.v_max_base - 0.2) < 1e-9   # default: mitad de v_max
    assert abs(c.v_max_tope - 0.4) < 1e-9   # default: v_max


def test_rt_sube_v_max_efectivo_gradualmente():
    c = CentroideJoystick(v_max=0.4, rampa_v_max=2.0)  # 2 s de base a tope
    c.actualizar_mando(_joy(rt=1.0), Reloj(0.0))
    v0 = c.v_max_efectivo
    c.step(1.0, ahora=Reloj(0.0))   # 1 s de los 2 de rampa -> a medio camino
    assert v0 < c.v_max_efectivo < c.v_max_tope
    medio_esperado = (c.v_max_base + c.v_max_tope) / 2.0
    assert abs(c.v_max_efectivo - medio_esperado) < 1e-6


def test_rt_a_fondo_satura_en_el_tope():
    c = CentroideJoystick(v_max=0.4, rampa_v_max=1.0)
    c.actualizar_mando(_joy(rt=1.0), Reloj(0.0))
    for _ in range(20):
        c.step(0.5, ahora=Reloj(0.0))   # muchas veces más que la rampa
    assert abs(c.v_max_efectivo - c.v_max_tope) < 1e-9


def test_lt_baja_v_max_efectivo_hacia_la_base():
    c = CentroideJoystick(v_max=0.4, rampa_v_max=1.0)
    c.v_max_efectivo = c.v_max_tope   # arranca arriba, como si ya se hubiese acelerado
    c.actualizar_mando(_joy(lt=1.0), Reloj(0.0))
    c.step(2.0, ahora=Reloj(0.0))     # más que suficiente para llegar a la base
    assert abs(c.v_max_efectivo - c.v_max_base) < 1e-9


def test_sin_gatillos_v_max_efectivo_no_regresa_solo():
    c = CentroideJoystick(v_max=0.4, rampa_v_max=1.0)
    c.actualizar_mando(_joy(rt=1.0), Reloj(0.0))
    c.step(0.3, ahora=Reloj(0.0))
    valor_alcanzado = c.v_max_efectivo
    assert valor_alcanzado > c.v_max_base
    # Se suelta el gatillo (rt=0, lt=0): el valor debe quedarse quieto.
    c.actualizar_mando(_joy(), Reloj(0.0))
    c.step(5.0, ahora=Reloj(0.0))
    assert abs(c.v_max_efectivo - valor_alcanzado) < 1e-9


def test_stick_proporcional_dentro_del_v_max_efectivo_vigente():
    c = CentroideJoystick(v_max=0.4, rampa_v_max=1.0)
    c.actualizar_mando(_joy(rt=1.0), Reloj(0.0))
    c.step(1.0, ahora=Reloj(0.0))     # v_max_efectivo ya subió del base
    v_max_tras_rampa = c.v_max_efectivo
    c.actualizar_mando(_joy(ly=0.5), Reloj(0.0))   # medio stick, sin gatillos
    c.step(0.001, ahora=Reloj(0.0))   # paso casi nulo: no mueve mucho v_max_efectivo
    # v debe ser proporcional al v_max_efectivo vigente, no al v_max original.
    assert c.v > 0.0
    assert c.v < v_max_tras_rampa   # la mitad del stick, por debajo del tope vigente


# ------------------------------------------------------------------
# Cámara: topes de zoom y de pitch/elevación
# ------------------------------------------------------------------

def test_clamp_zoom_no_pasa_el_radio_maximo():
    radio = 9.0
    for _ in range(100):
        radio = _clamp(radio + 1.0, 2.5, 20.0)   # simula soltar LB mucho rato
    assert radio == 20.0


def test_clamp_zoom_no_baja_del_radio_minimo():
    radio = 9.0
    for _ in range(100):
        radio = _clamp(radio - 1.0, 2.5, 20.0)   # simula soltar RB mucho rato
    assert radio == 2.5


def test_clamp_elevacion_no_cruza_el_cenit_ni_el_piso():
    el_min, el_max = 0.15, 1.45
    elevacion = 0.6
    for _ in range(200):
        elevacion = _clamp(elevacion + 0.05, el_min, el_max)
    assert elevacion == el_max
    elevacion = 0.6
    for _ in range(200):
        elevacion = _clamp(elevacion - 0.05, el_min, el_max)
    assert elevacion == el_min


def test_lerp_basico():
    assert abs(_lerp(0.0, 10.0, 0.5) - 5.0) < 1e-9
    assert _lerp(0.0, 10.0, 0.0) == 0.0
    assert _lerp(0.0, 10.0, 1.0) == 10.0
