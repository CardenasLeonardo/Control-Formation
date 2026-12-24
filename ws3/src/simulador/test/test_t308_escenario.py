"""Pruebas de T-308: selector de escenario (solo formación vs. formación +
robot intruso) en el panel de control, y soporte del segundo puente_mando
condicionado a ese escenario. Sin abrir ventanas, con Popen falso.
"""
import os
import tempfile
import signal

from simulador.config_panel import (
    leer_escenario, escribir_configuracion, ESCENARIO_DEFAULT)
from simulador.panel_control_node import (
    GestorLanzamiento, LAUNCH_POR_ESCENARIO, PUERTO_MANDO_INTRUSO)


def _ruta_temporal():
    d = tempfile.mkdtemp()
    return os.path.join(d, 'panel_config.yaml')


# ------------------------------------------------------------------
# YAML: escenario
# ------------------------------------------------------------------

def test_leer_escenario_sin_archivo_usa_default():
    ruta = _ruta_temporal()
    assert leer_escenario(ruta) == ESCENARIO_DEFAULT


def test_escribir_configuracion_guarda_escenario():
    ruta = _ruta_temporal()
    escribir_configuracion(5, 0, ruta, escenario=1)
    assert leer_escenario(ruta) == 1


def test_escribir_configuracion_escenario_invalido_lanza():
    ruta = _ruta_temporal()
    try:
        escribir_configuracion(5, 0, ruta, escenario=-1)
        assert False, 'debía lanzar ValueError para escenario=-1'
    except ValueError:
        pass


def test_escribir_n_robots_conserva_escenario_ya_guardado():
    from simulador.config_panel import escribir_n_robots
    ruta = _ruta_temporal()
    escribir_configuracion(5, 0, ruta, escenario=1)
    escribir_n_robots(7, ruta)
    assert leer_escenario(ruta) == 1


# ------------------------------------------------------------------
# GestorLanzamiento: segundo puente condicionado al escenario
# ------------------------------------------------------------------

class ProcesoFalso:
    def __init__(self, cmd):
        self.cmd = cmd
        self.terminado = False
        self._vivo = True

    def poll(self):
        return None if self._vivo else 0

    def send_signal(self, sig):
        assert sig == signal.SIGTERM
        self.terminado = True
        self._vivo = False

    def wait(self, timeout=None):
        return 0

    def kill(self):
        self._vivo = False


class FabricaProcesosFalsos:
    def __init__(self):
        self.creados = []

    def __call__(self, cmd):
        p = ProcesoFalso(cmd)
        self.creados.append(p)
        return p


def test_iniciar_puente_intruso_usa_puerto_y_topico_correctos():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    g.iniciar_puente_intruso()
    assert g.proc_puente_intruso is not None
    cmd = g.proc_puente_intruso.cmd
    assert f'puerto:={PUERTO_MANDO_INTRUSO}' in cmd
    assert 'topico_salida:=/joy2' in cmd


def test_lanzar_simulacion_escenario_0_usa_el_launch_de_siempre():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    g.iniciar_puente_propio()
    g.lanzar_simulacion(escenario=0)
    assert LAUNCH_POR_ESCENARIO[0] in g.proc_launch.cmd


def test_lanzar_simulacion_escenario_1_usa_el_launch_de_dos_mandos():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    g.iniciar_puente_propio()
    g.iniciar_puente_intruso()
    g.lanzar_simulacion(escenario=1)
    assert LAUNCH_POR_ESCENARIO[1] in g.proc_launch.cmd


def test_lanzar_simulacion_mata_ambos_puentes_propios():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    g.iniciar_puente_propio()
    g.iniciar_puente_intruso()
    puente_formacion = g.proc_puente
    puente_intruso = g.proc_puente_intruso

    g.lanzar_simulacion(escenario=1)

    assert puente_formacion.terminado
    assert puente_intruso.terminado
    assert g.proc_puente is None
    assert g.proc_puente_intruso is None


def test_terminar_todo_mata_los_tres_procesos():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    g.iniciar_puente_propio()
    g.iniciar_puente_intruso()
    g.lanzar_simulacion(escenario=1)
    launch_antes = g.proc_launch

    g.terminar_todo()

    assert launch_antes.terminado
    assert g.proc_launch is None
    assert g.proc_puente is None
    assert g.proc_puente_intruso is None


# ------------------------------------------------------------------
# Sincronización del segundo puente con el escenario elegido en la UI,
# sin abrir ninguna ventana: se prueba la lógica directamente (misma que
# usa PanelUI._sincronizar_puente_intruso) sobre un GestorLanzamiento con
# Popen falso.
# ------------------------------------------------------------------

def _sincronizar(gestor, escenario):
    """Replica PanelUI._sincronizar_puente_intruso sin Tk."""
    if gestor.launch_corriendo():
        return
    necesita_intruso = (escenario == 1)
    tiene_intruso = (gestor.proc_puente_intruso is not None
                     and gestor.proc_puente_intruso.poll() is None)
    if necesita_intruso and not tiene_intruso:
        gestor.iniciar_puente_intruso()
    elif not necesita_intruso and tiene_intruso:
        gestor._terminar(gestor.proc_puente_intruso)
        gestor.proc_puente_intruso = None


def test_sincronizar_arranca_el_puente_intruso_al_elegir_ese_escenario():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    assert g.proc_puente_intruso is None
    _sincronizar(g, escenario=1)
    assert g.proc_puente_intruso is not None


def test_sincronizar_detiene_el_puente_intruso_al_volver_a_solo_formacion():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    _sincronizar(g, escenario=1)
    proc = g.proc_puente_intruso
    _sincronizar(g, escenario=0)
    assert proc.terminado
    assert g.proc_puente_intruso is None


def test_sincronizar_no_duplica_el_puente_si_ya_esta_corriendo():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    _sincronizar(g, escenario=1)
    primero = g.proc_puente_intruso
    _sincronizar(g, escenario=1)
    assert g.proc_puente_intruso is primero
    assert len(fabrica.creados) == 1
