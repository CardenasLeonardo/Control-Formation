"""Pruebas de las funciones puras del piloto de mando (T-269).

No requieren ROS ni Gazebo: validan el parseo del datagrama UDP, la zona
muerta, la integracion del uniciclo y el quaternion de yaw.
"""
import math

from simulador.puente_mando_node import PuenteMando
from simulador.esfera_joystick_node import (
    aplicar_zona_muerta, integrar_uniciclo, yaw_a_quaternion)
from simulador.esfera_botones_node import nombre_boton


def test_parseo_valido():
    # 8 ejes (T-281: se agregó dpad_x, dpad_y como ejes 6 y 7).
    datos = b'JOY,0.5,-0.25,0.0,1.0,0.0,0.0,0.0,1.0,1,0,1\n'
    msg = PuenteMando.parsear(datos)
    assert msg is not None
    assert list(msg.axes) == [0.5, -0.25, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    assert list(msg.buttons) == [1, 0, 1]


def test_parseo_rechaza_basura():
    assert PuenteMando.parsear(b'hola mundo') is None
    assert PuenteMando.parsear(b'JOY,1,2') is None            # pocos ejes
    assert PuenteMando.parsear(b'JOY,a,b,c,d,e,f,g,h') is None  # no numericos
    assert PuenteMando.parsear(b'') is None


def test_parseo_sin_botones():
    msg = PuenteMando.parsear(b'JOY,0,0,0,0,0,0,0,0')
    assert msg is not None
    assert list(msg.buttons) == []


def test_zona_muerta_anula_centro():
    assert aplicar_zona_muerta(0.0, 0.12) == 0.0
    assert aplicar_zona_muerta(0.1, 0.12) == 0.0
    assert aplicar_zona_muerta(-0.05, 0.12) == 0.0


def test_zona_muerta_reescala():
    # En el borde superior se mapea a 1.0; justo tras la zona muerta, a ~0.
    assert abs(aplicar_zona_muerta(1.0, 0.12) - 1.0) < 1e-9
    assert abs(aplicar_zona_muerta(-1.0, 0.12) + 1.0) < 1e-9
    val = aplicar_zona_muerta(0.12 + 1e-6, 0.12)
    assert 0.0 < val < 1e-4


def test_integrar_avance_recto():
    # th=0, v=1, dt=1 -> avanza en +x exactamente 1.
    x, y, th = integrar_uniciclo(0.0, 0.0, 0.0, 1.0, 0.0, 1.0)
    assert abs(x - 1.0) < 1e-9
    assert abs(y) < 1e-9
    assert abs(th) < 1e-9


def test_integrar_giro_normaliza():
    # Girar mas de una vuelta debe quedar en (-pi, pi].
    _, _, th = integrar_uniciclo(0.0, 0.0, 0.0, 0.0, 10.0, 1.0)
    assert -math.pi < th <= math.pi


def test_integrar_direccion_con_heading():
    # th=pi/2, v=1, dt=1 -> avanza en +y.
    x, y, _ = integrar_uniciclo(0.0, 0.0, math.pi / 2.0, 1.0, 0.0, 1.0)
    assert abs(x) < 1e-9
    assert abs(y - 1.0) < 1e-9


def test_quaternion_yaw():
    qx, qy, qz, qw = yaw_a_quaternion(0.0)
    assert (qx, qy, qz, qw) == (0.0, 0.0, 0.0, 1.0)
    qx, qy, qz, qw = yaw_a_quaternion(math.pi)
    assert abs(qz - 1.0) < 1e-9 and abs(qw) < 1e-9


def test_nombre_boton():
    assert nombre_boton(0) == 'A'
    assert nombre_boton(7) == 'MENU'
    assert nombre_boton(99) == 'b99'
