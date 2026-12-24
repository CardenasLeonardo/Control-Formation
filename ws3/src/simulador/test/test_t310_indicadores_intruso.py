"""Pruebas de T-310: indicadores de velocidad del robot intruso en la
pantalla de monitoreo del panel, visibles solo cuando el escenario
elegido incluye al intruso.

Dos niveles:
 - Lógica pura (sin Tk): lectura de los nuevos tópicos Float32 que ahora
   publica intruso_joystick_node.py (v_max_efectivo/w_max_efectivo),
   vía PanelControlNode._on_vmax_intruso/_on_wmax_intruso.
 - Con una ventana Tk REAL (como T-297/T-287): se construye PanelUI de
   verdad y se verifica, con winfo_ismapped() tras update_idletasks(),
   que las dos tarjetas nuevas se muestran/ocultan según el escenario.
"""
import os
import re

import rclpy

from simulador.panel_control_node import PanelControlNode, GestorLanzamiento, PanelUI


# ------------------------------------------------------------------
# intruso_joystick_node publica ahora v_max_efectivo/w_max_efectivo
# (T-310, aditivo: no toca la lógica de control de T-306/T-309).
# ------------------------------------------------------------------

def test_intruso_joystick_declara_topicos_de_vmax_wmax():
    ruta = os.path.join(
        os.path.dirname(__file__), '..', 'simulador',
        'intruso_joystick_node.py')
    with open(ruta) as f:
        contenido = f.read()
    assert "declare_parameter('topico_vmax_intruso'" in contenido
    assert "declare_parameter('topico_wmax_intruso'" in contenido
    assert 'self.vmax_pub.publish' in contenido
    assert 'self.wmax_pub.publish' in contenido


def test_launch_pasa_los_topicos_del_intruso_al_panel_de_forma_consistente():
    """Los nombres de tópico que el launch le da a intruso_joystick deben
    coincidir con los defaults que lee panel_control_node (ambos
    '/vmax_intruso' y '/wmax_intruso'), para que no haga falta pasar
    parámetros especiales al panel para que los vea."""
    ruta_launch = os.path.join(
        os.path.dirname(__file__), '..', 'launch',
        'vs_formacion_dos_mandos.launch.py')
    with open(ruta_launch) as f:
        launch_src = f.read()
    assert "INTRUSO_TOPICO_VMAX = '/vmax_intruso'" in launch_src
    assert "INTRUSO_TOPICO_WMAX = '/wmax_intruso'" in launch_src

    ruta_panel = os.path.join(
        os.path.dirname(__file__), '..', 'simulador',
        'panel_control_node.py')
    with open(ruta_panel) as f:
        panel_src = f.read()
    assert "declare_parameter('topico_vmax_intruso', '/vmax_intruso')" in panel_src
    assert "declare_parameter('topico_wmax_intruso', '/wmax_intruso')" in panel_src


# ------------------------------------------------------------------
# PanelControlNode: lectura de los nuevos tópicos (sin Tk)
# ------------------------------------------------------------------

class _Float32Falso:
    def __init__(self, data):
        self.data = data


def _nodo_ros():
    if not rclpy.ok():
        rclpy.init()
    return PanelControlNode()


def test_on_vmax_intruso_actualiza_el_atributo():
    nodo = _nodo_ros()
    try:
        assert nodo.vmax_intruso is None
        nodo._on_vmax_intruso(_Float32Falso(0.37))
        assert abs(nodo.vmax_intruso - 0.37) < 1e-9
    finally:
        nodo.destroy_node()


def test_on_wmax_intruso_actualiza_el_atributo():
    nodo = _nodo_ros()
    try:
        assert nodo.wmax_intruso is None
        nodo._on_wmax_intruso(_Float32Falso(0.6))
        assert abs(nodo.wmax_intruso - 0.6) < 1e-9
    finally:
        nodo.destroy_node()


# ------------------------------------------------------------------
# PanelUI con ventana Tk REAL: visibilidad de las tarjetas según el
# escenario elegido. Mismo patrón de verificación con Tk real que T-297/
# T-287 (winfo_ismapped tras update_idletasks, no un mock de Tkinter).
# ------------------------------------------------------------------

class _PopenFalso:
    def __init__(self, cmd):
        self.cmd = cmd

    def poll(self):
        return None

    def send_signal(self, sig):
        pass

    def wait(self, timeout=None):
        return 0

    def kill(self):
        pass


def _ui_real():
    if not rclpy.ok():
        rclpy.init()
    nodo = PanelControlNode()
    gestor = GestorLanzamiento(popen=_PopenFalso)
    ui = PanelUI(nodo, gestor)
    return nodo, ui


def test_tarjetas_intruso_ocultas_en_escenario_solo_formacion():
    nodo, ui = _ui_real()
    try:
        ui.var_escenario.set(0)
        ui._mostrar_pantalla_indicadores()
        ui.root.update_idletasks()
        assert ui.tarjeta_vmax_intruso.winfo_ismapped() == 0
        assert ui.tarjeta_wmax_intruso.winfo_ismapped() == 0
    finally:
        ui.root.destroy()
        nodo.destroy_node()


def test_tarjetas_intruso_visibles_en_escenario_con_intruso():
    nodo, ui = _ui_real()
    try:
        ui.var_escenario.set(1)
        ui._mostrar_pantalla_indicadores()
        ui.root.update_idletasks()
        assert ui.tarjeta_vmax_intruso.winfo_ismapped() == 1
        assert ui.tarjeta_wmax_intruso.winfo_ismapped() == 1
    finally:
        ui.root.destroy()
        nodo.destroy_node()


def test_cambiar_de_escenario_actualiza_la_visibilidad_cada_vez():
    nodo, ui = _ui_real()
    try:
        ui.var_escenario.set(1)
        ui._mostrar_pantalla_indicadores()
        ui.root.update_idletasks()
        assert ui.tarjeta_vmax_intruso.winfo_ismapped() == 1

        ui._mostrar_pantalla_config()
        ui.var_escenario.set(0)
        ui._mostrar_pantalla_indicadores()
        ui.root.update_idletasks()
        assert ui.tarjeta_vmax_intruso.winfo_ismapped() == 0
    finally:
        ui.root.destroy()
        nodo.destroy_node()


def test_refrescar_indicadores_llena_los_valores_del_intruso():
    nodo, ui = _ui_real()
    try:
        nodo.vmax_intruso = 0.42
        nodo.wmax_intruso = 0.77
        ui._refrescar_indicadores()
        assert '0.42' in ui.lbl_vmax_intruso.cget('text')
        assert '0.77' in ui.lbl_wmax_intruso.cget('text')
    finally:
        ui.root.destroy()
        nodo.destroy_node()
