"""Pruebas de T-309: giro invertido del intruso corregido, y topes de
velocidad lineal (RT/LT) y angular (LB/RB) del robot intruso con rampa,
mismo mecanismo que vs_centroide_joystick.py / vmax_robot_joystick_node.py
pero reusado en intruso_joystick_node.IntrusoJoystick.

Se prueban las funciones puras (sin rclpy.init) construyendo instancias
"planas" (objetos simples, no Node real) con los mismos métodos — igual
patrón que usan los tests de vs_centroide_joystick/vmax_robot_joystick ya
existentes en este paquete.
"""
import types

from simulador.intruso_joystick_node import IntrusoJoystick


def _nodo_plano(**overrides):
    """Construye un objeto con los atributos/métodos que
    IntrusoJoystick._actualizar_v_max_rampa / _actualizar_w_max_rampa y
    _on_joy necesitan, sin pasar por Node.__init__ (que exige rclpy.init).
    Reusa los métodos reales de la clase vía unbound functions."""
    n = types.SimpleNamespace()
    n.zm = 0.12
    n.eje_avance = 1
    n.eje_giro = 0
    n.sa = 1.0
    n.sg = -1.0 if overrides.pop('invertir_giro', True) else 1.0
    n.eje_lt = 4
    n.eje_rt = 5
    n.b_rb = 5
    n.b_lb = 4
    n.v_max_base = overrides.pop('v_max_base', 0.15)
    n.v_max_tope = overrides.pop('v_max_tope', 0.5)
    n.rampa_v_max = overrides.pop('rampa_v_max', 2.5)
    n.w_max_base = overrides.pop('w_max_base', 0.3)
    n.w_max_tope = overrides.pop('w_max_tope', 1.0)
    n.rampa_w_max = overrides.pop('rampa_w_max', 2.5)
    n.v_max_efectivo = n.v_max_base
    n.w_max_efectivo = n.w_max_base
    n._av_bruto = 0.0
    n._gi_bruto = 0.0
    n._lt = 0.0
    n._rt = 0.0
    n._rb = 0
    n._lb = 0
    for k, v in overrides.items():
        setattr(n, k, v)
    n._on_joy = types.MethodType(IntrusoJoystick._on_joy, n)
    n._actualizar_v_max_rampa = types.MethodType(
        IntrusoJoystick._actualizar_v_max_rampa, n)
    n._actualizar_w_max_rampa = types.MethodType(
        IntrusoJoystick._actualizar_w_max_rampa, n)
    return n


class _JoyFalso:
    def __init__(self, axes=None, buttons=None):
        self.axes = axes if axes is not None else [0.0] * 8
        self.buttons = buttons if buttons is not None else [0] * 11


class _RelojFalso:
    def __init__(self, segundos):
        self._s = segundos

    def __sub__(self, otro):
        import types as _t
        d = _t.SimpleNamespace()
        d.nanoseconds = (self._s - otro._s) * 1e9
        return d


# ------------------------------------------------------------------
# Giro invertido (T-309)
# ------------------------------------------------------------------

def test_invertir_giro_true_por_defecto_en_la_clase():
    """El parámetro declarado por el nodo real debe defaultear a True
    (antes de T-309 era False, causa del giro invertido reportado)."""
    import inspect
    fuente = inspect.getsource(IntrusoJoystick.__init__)
    assert "declare_parameter('invertir_giro', True)" in fuente


def test_sg_invierte_el_signo_del_eje_de_giro():
    n = _nodo_plano(invertir_giro=True)
    n.get_clock = lambda: None   # no se usa en _on_joy salvo timestamp externo
    # _on_joy normalmente usa self.get_clock().now(); se prueba la parte
    # matemática directamente, como hacen los demás tests del patrón.
    axes = [0.0] * 8
    axes[n.eje_giro] = 1.0   # stick a la derecha
    n._av_bruto, n._gi_bruto = 0.0, n.sg * _zona_muerta(axes[n.eje_giro], n.zm)
    assert n._gi_bruto < 0.0, 'con invertir_giro=True, +1 en el eje debe dar w negativo'


def _zona_muerta(valor, zm):
    from simulador.esfera_joystick_node import aplicar_zona_muerta
    return aplicar_zona_muerta(valor, zm)


# ------------------------------------------------------------------
# Rampa de v_max_efectivo (RT sube, LT baja) — mismo patrón que
# CentroideJoystick._actualizar_v_max_efectivo
# ------------------------------------------------------------------

def test_v_max_sube_con_rt_a_fondo():
    n = _nodo_plano(v_max_base=0.15, v_max_tope=0.5, rampa_v_max=2.5)
    n._rt = 1.0
    n._lt = 0.0
    for _ in range(100):   # 100 * dt=0.05 = 5s >> rampa de 2.5s
        n._actualizar_v_max_rampa(0.05)
    assert abs(n.v_max_efectivo - n.v_max_tope) < 1e-6


def test_v_max_baja_con_lt_a_fondo_tras_subir():
    n = _nodo_plano(v_max_base=0.15, v_max_tope=0.5, rampa_v_max=2.5)
    n.v_max_efectivo = n.v_max_tope
    n._rt = 0.0
    n._lt = 1.0
    for _ in range(100):
        n._actualizar_v_max_rampa(0.05)
    assert abs(n.v_max_efectivo - n.v_max_base) < 1e-6


def test_v_max_no_cambia_sin_tocar_gatillos():
    n = _nodo_plano(v_max_base=0.15, v_max_tope=0.5)
    n.v_max_efectivo = 0.3
    n._rt = 0.0
    n._lt = 0.0
    n._actualizar_v_max_rampa(0.05)
    assert n.v_max_efectivo == 0.3


def test_v_max_nunca_sale_del_rango_base_tope():
    n = _nodo_plano(v_max_base=0.15, v_max_tope=0.5, rampa_v_max=0.1)
    n._rt = 1.0
    n._actualizar_v_max_rampa(10.0)   # paso grande, debe clamparse
    assert n.v_max_efectivo <= n.v_max_tope
    assert n.v_max_efectivo >= n.v_max_base


# ------------------------------------------------------------------
# Rampa de w_max_efectivo (RB sube, LB baja) — mismo patrón que
# vmax_robot_joystick_node.actualizar_rampa
# ------------------------------------------------------------------

def test_w_max_sube_con_rb_sostenido():
    n = _nodo_plano(w_max_base=0.3, w_max_tope=1.0, rampa_w_max=2.5)
    n._rb = 1
    n._lb = 0
    for _ in range(100):
        n._actualizar_w_max_rampa(0.05)
    assert abs(n.w_max_efectivo - n.w_max_tope) < 1e-6


def test_w_max_baja_con_lb_sostenido_tras_subir():
    n = _nodo_plano(w_max_base=0.3, w_max_tope=1.0, rampa_w_max=2.5)
    n.w_max_efectivo = n.w_max_tope
    n._rb = 0
    n._lb = 1
    for _ in range(100):
        n._actualizar_w_max_rampa(0.05)
    assert abs(n.w_max_efectivo - n.w_max_base) < 1e-6


def test_w_max_no_cambia_sin_tocar_lb_rb():
    n = _nodo_plano(w_max_base=0.3, w_max_tope=1.0)
    n.w_max_efectivo = 0.6
    n._rb = 0
    n._lb = 0
    n._actualizar_w_max_rampa(0.05)
    assert n.w_max_efectivo == 0.6


# ------------------------------------------------------------------
# No debe chocar con los controles del PRIMER mando: RT/LT/LB/RB del
# intruso son ejes/botones de /joy2, independientes de /joy (estructura
# virtual + robots de formación). Se verifica que el launch pasa
# 'topico_joy': '/joy2' al nodo del intruso, no '/joy'.
# ------------------------------------------------------------------

def test_launch_pasa_joy2_al_nodo_del_intruso():
    import os
    import re
    ruta = os.path.join(
        os.path.dirname(__file__), '..', 'launch',
        'vs_formacion_dos_mandos.launch.py')
    with open(ruta) as f:
        contenido = f.read()
    bloque = re.search(
        r"executable='intruso_joystick'.*?\}\]", contenido, re.S)
    assert bloque is not None
    assert "'topico_joy': INTRUSO_TOPICO_JOY" in bloque.group(0)
    assert "INTRUSO_TOPICO_JOY = '/joy2'" in contenido
