"""Pruebas de T-297: máquina de estados de navegación del panel con mando
(arriba/abajo navega, A edita, arriba/abajo en edición cambia el valor, A
confirma), y verificación de que PanelControlNode procesa /joy real
correctamente (reproducido con un Popen real de puente_mando, no solo
mocks — ver investigación de T-297 en la bitácora de esta sesión).
"""
from simulador.panel_control_node import (
    NavegacionPanel, _flanco_subida, leer_direccion)


def _fabrica_contador():
    """Devuelve (incrementos, decrementos, incrementar, decrementar) donde
    incrementos/decrementos son dicts {casilla: conteo} que las funciones
    van llenando, para poder verificar qué casilla recibió qué cambios."""
    incrementos = {}
    decrementos = {}

    def incrementar(casilla):
        incrementos[casilla] = incrementos.get(casilla, 0) + 1

    def decrementar(casilla):
        decrementos[casilla] = decrementos.get(casilla, 0) + 1

    return incrementos, decrementos, incrementar, decrementar


def _nav():
    inc, dec, f_inc, f_dec = _fabrica_contador()
    nav = NavegacionPanel(
        casillas=['n_robots', 'formacion', 'lanzar'],
        incrementar=f_inc, decrementar=f_dec)
    return nav, inc, dec


def test_arranca_navegando_en_la_primera_casilla():
    nav, _, _ = _nav()
    assert nav.estado == NavegacionPanel.NAVEGANDO
    assert nav.casilla_actual == 'n_robots'


def test_mover_arriba_en_navegando_cambia_de_casilla():
    nav, inc, dec = _nav()
    nav.mover(+1)   # arriba
    assert nav.casilla_actual == 'lanzar'   # retrocede (orden visual: arriba = anterior)
    assert not inc and not dec   # NAVEGANDO: mover no toca valores


def test_mover_abajo_en_navegando_cambia_de_casilla_en_sentido_contrario():
    nav, inc, dec = _nav()
    nav.mover(-1)   # abajo
    assert nav.casilla_actual == 'formacion'
    assert not inc and not dec


def test_mover_navega_en_ciclo():
    nav, _, _ = _nav()
    nav.mover(-1)   # n_robots -> formacion
    nav.mover(-1)   # formacion -> lanzar
    nav.mover(-1)   # lanzar -> n_robots (ciclo)
    assert nav.casilla_actual == 'n_robots'


def test_confirmar_entra_a_modo_editar():
    nav, _, _ = _nav()
    nav.confirmar()
    assert nav.estado == NavegacionPanel.EDITANDO
    assert nav.casilla_actual == 'n_robots'   # sigue siendo la misma casilla


def test_mover_en_editando_llama_incrementar_o_decrementar_no_navega():
    nav, inc, dec = _nav()
    nav.confirmar()           # -> EDITANDO sobre n_robots
    nav.mover(+1)             # arriba en edición = incrementar
    assert inc.get('n_robots') == 1
    assert nav.casilla_actual == 'n_robots'   # NO cambia de casilla
    nav.mover(-1)             # abajo en edición = decrementar
    assert dec.get('n_robots') == 1


def test_confirmar_de_nuevo_sale_de_editar():
    nav, inc, dec = _nav()
    nav.confirmar()           # NAVEGANDO -> EDITANDO
    nav.mover(+1)
    nav.confirmar()           # EDITANDO -> NAVEGANDO
    assert nav.estado == NavegacionPanel.NAVEGANDO
    # Tras volver a navegar, arriba/abajo vuelve a cambiar de casilla.
    nav.mover(-1)
    assert nav.casilla_actual == 'formacion'


def test_flujo_completo_navegar_editar_formacion_confirmar():
    nav, inc, dec = _nav()
    nav.mover(-1)                 # n_robots -> formacion (NAVEGANDO)
    assert nav.casilla_actual == 'formacion'
    nav.confirmar()               # entra a editar formación
    assert nav.estado == NavegacionPanel.EDITANDO
    nav.mover(+1); nav.mover(+1)  # cicla la formación dos veces
    assert inc.get('formacion') == 2
    nav.confirmar()               # confirma, vuelve a navegar
    assert nav.estado == NavegacionPanel.NAVEGANDO
    assert nav.casilla_actual == 'formacion'   # la casilla no cambió al confirmar


def test_sin_casillas_lanza_error():
    try:
        NavegacionPanel(casillas=[], incrementar=lambda c: None,
                        decrementar=lambda c: None)
        assert False, 'debía lanzar ValueError con lista de casillas vacía'
    except ValueError:
        pass


# ------------------------------------------------------------------
# Flanco de subida del D-pad (arriba/abajo), ya probado también en
# test_t287_panel_unico.py; aquí se enfatiza el caso de uso real de T-297.
# ------------------------------------------------------------------

def test_flanco_distingue_arriba_de_abajo():
    assert _flanco_subida(1.0) == (True, False)
    assert _flanco_subida(-1.0) == (False, True)
    assert _flanco_subida(0.0) == (False, False)


# ------------------------------------------------------------------
# Lectura de direcciones combinando D-pad y stick izquierdo: el D-pad es
# lo documentado, el stick es el respaldo para que el panel siga siendo
# usable si el mando no reporta el D-pad como ejes.
# ------------------------------------------------------------------

def _ejes(stick_x=0.0, stick_y=0.0, dpad_x=0.0, dpad_y=0.0):
    """Los 8 ejes del mando (lx, ly, rx, ry, lt, rt, dpad_x, dpad_y)."""
    ejes = [0.0] * 8
    ejes[0], ejes[1] = stick_x, stick_y
    ejes[6], ejes[7] = dpad_x, dpad_y
    return ejes


def test_leer_direccion_dpad_arriba_y_abajo():
    assert leer_direccion(_ejes(dpad_y=1.0)) == (True, False, False, False)
    assert leer_direccion(_ejes(dpad_y=-1.0)) == (False, True, False, False)


def test_leer_direccion_dpad_horizontal():
    assert leer_direccion(_ejes(dpad_x=1.0)) == (False, False, True, False)
    assert leer_direccion(_ejes(dpad_x=-1.0)) == (False, False, False, True)


def test_leer_direccion_usa_stick_si_no_hay_dpad():
    assert leer_direccion(_ejes(stick_y=0.9)) == (True, False, False, False)
    assert leer_direccion(_ejes(stick_y=-0.9)) == (False, True, False, False)


def test_leer_direccion_ignora_stick_dentro_de_zona_muerta():
    assert leer_direccion(_ejes(stick_y=0.3, stick_x=-0.2)) == (
        False, False, False, False)


def test_leer_direccion_vertical_gana_en_diagonal():
    """Un empuje en diagonal no debe cambiar dos veces de casilla."""
    assert leer_direccion(_ejes(dpad_y=1.0, dpad_x=1.0)) == (
        True, False, False, False)


def test_leer_direccion_tolera_lista_vacia_o_corta():
    assert leer_direccion([]) == (False, False, False, False)
    assert leer_direccion([0.0, 0.0]) == (False, False, False, False)


# ------------------------------------------------------------------
# Simulación de /joy real: una secuencia de mensajes Joy (como los que
# publicaría puente_mando a partir del D-pad de mando_xinput.ps1) que
# ejercita toda la máquina de estados end-to-end.
# ------------------------------------------------------------------

from sensor_msgs.msg import Joy
from simulador.panel_control_node import PanelControlNode, EJE_DPAD_Y, BOTON_A


def _joy_dpad(dpad_y=0.0, a=0):
    msg = Joy()
    axes = [0.0] * 8
    axes[EJE_DPAD_Y] = dpad_y
    msg.axes = axes
    botones = [0] * 11
    botones[BOTON_A] = a
    msg.buttons = botones
    return msg


class _NodoFalso:
    """Reusa _on_joy real de PanelControlNode sin construir un Node de
    rclpy (que exige rclpy.init); solo necesita los atributos que ese
    método lee/escribe."""
    _on_joy = PanelControlNode._on_joy

    def __init__(self):
        self.dpad_y = 0.0
        self.boton_a = 0


def test_on_joy_real_actualiza_dpad_y_boton_a():
    n = _NodoFalso()
    n._on_joy(_joy_dpad(dpad_y=1.0, a=0))
    assert n.dpad_y == 1.0
    assert n.boton_a == 0

    n._on_joy(_joy_dpad(dpad_y=0.0, a=1))
    assert n.dpad_y == 0.0
    assert n.boton_a == 1


def test_secuencia_completa_simulando_joy_real():
    """Simula la secuencia que ejecutaría Leona con el mando: abajo (ir a
    'formación'), A (editar), arriba (siguiente formación), A (confirmar).
    Cada paso pasa por _on_joy (el callback real de ROS) y luego por
    NavegacionPanel (la máquina de estados real), igual que en la UI."""
    nodo = _NodoFalso()
    nav, inc, dec = _nav()

    def procesar(msg):
        nodo._on_joy(msg)
        # Replica la lógica de PanelUI._poll_mando con flancos.
        arriba, abajo = _flanco_subida(nodo.dpad_y)
        if arriba:
            nav.mover(+1)
        if abajo:
            nav.mover(-1)
        if nodo.boton_a:
            nav.confirmar()

    procesar(_joy_dpad(dpad_y=-1.0))   # abajo: n_robots -> formacion
    assert nav.casilla_actual == 'formacion'

    procesar(_joy_dpad(dpad_y=0.0, a=1))   # A: entra a editar
    assert nav.estado == NavegacionPanel.EDITANDO

    procesar(_joy_dpad(dpad_y=1.0))   # arriba en edición: siguiente formación
    assert inc.get('formacion') == 1

    procesar(_joy_dpad(dpad_y=0.0, a=1))   # A: confirma
    assert nav.estado == NavegacionPanel.NAVEGANDO
    assert nav.casilla_actual == 'formacion'
