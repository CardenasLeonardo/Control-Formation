"""Pruebas de T-287: panel único (config -> lanza -> indicadores), con un
Popen falso para no lanzar procesos reales. No abre ninguna ventana.
"""
import os
import tempfile
import signal

from simulador.config_panel import (
    leer_n_robots, leer_formacion_inicial, escribir_configuracion,
    N_ROBOTS_DEFAULT, FORMACION_INICIAL_DEFAULT)
from simulador.panel_control_node import GestorLanzamiento, _flanco_subida


def _ruta_temporal():
    d = tempfile.mkdtemp()
    return os.path.join(d, 'panel_config.yaml')


# ------------------------------------------------------------------
# YAML: n_robots + formacion_inicial juntos
# ------------------------------------------------------------------

def test_escribir_configuracion_guarda_ambas_claves():
    ruta = _ruta_temporal()
    escribir_configuracion(6, 2, ruta)
    assert leer_n_robots(ruta) == 6
    assert leer_formacion_inicial(ruta) == 2


def test_leer_formacion_inicial_sin_archivo_usa_default():
    ruta = _ruta_temporal()
    assert leer_formacion_inicial(ruta) == FORMACION_INICIAL_DEFAULT


def test_leer_formacion_inicial_negativa_usa_default():
    ruta = _ruta_temporal()
    escribir_configuracion(5, 0, ruta)
    with open(ruta, 'w') as f:
        f.write('n_robots: 5\nformacion_inicial: -1\n')
    assert leer_formacion_inicial(ruta) == FORMACION_INICIAL_DEFAULT


def test_escribir_configuracion_formacion_invalida_lanza():
    ruta = _ruta_temporal()
    try:
        escribir_configuracion(5, -2, ruta)
        assert False, 'debía lanzar ValueError para formacion_inicial=-2'
    except ValueError:
        pass


# ------------------------------------------------------------------
# GestorLanzamiento: subprocesos simulados (sin lanzar nada real)
# ------------------------------------------------------------------

class ProcesoFalso:
    """Sustituto de subprocess.Popen: no ejecuta nada, solo registra si se
    le pidió terminar."""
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
    """Guarda cada ProcesoFalso creado, para poder inspeccionarlos en las
    aserciones del test (qué comando se lanzó, si se terminó, etc.)."""
    def __init__(self):
        self.creados = []

    def __call__(self, cmd):
        p = ProcesoFalso(cmd)
        self.creados.append(p)
        return p


def test_iniciar_puente_propio_lanza_el_comando_correcto():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    g.iniciar_puente_propio(puerto=9001)
    assert g.proc_puente is not None
    assert 'ros2' in g.proc_puente.cmd
    assert 'puente_mando' in g.proc_puente.cmd


def test_lanzar_simulacion_mata_puente_propio_y_lanza_launch_sin_puente():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    g.iniciar_puente_propio()
    puente_original = g.proc_puente

    g.lanzar_simulacion()

    assert puente_original.terminado, 'el puente propio debía terminarse'
    assert g.proc_puente is None
    assert g.proc_launch is not None
    assert 'con_puente_mando:=false' in g.proc_launch.cmd
    assert g.launch_corriendo() is True


def test_terminar_todo_mata_ambos_procesos():
    fabrica = FabricaProcesosFalsos()
    g = GestorLanzamiento(popen=fabrica)
    g.iniciar_puente_propio()
    g.lanzar_simulacion()
    launch_antes = g.proc_launch

    g.terminar_todo()

    assert launch_antes.terminado
    assert g.launch_corriendo() is False
    assert g.proc_launch is None
    assert g.proc_puente is None


def test_launch_corriendo_false_antes_de_lanzar():
    g = GestorLanzamiento(popen=FabricaProcesosFalsos())
    assert g.launch_corriendo() is False


# ------------------------------------------------------------------
# Detección de flanco del D-pad (T-297: ahora arriba/abajo, no izq/der;
# la máquina de estados de navegación se prueba en test_t297_navegacion.py)
# ------------------------------------------------------------------

def test_flanco_subida_arriba():
    arriba, abajo = _flanco_subida(1.0)
    assert arriba and not abajo


def test_flanco_subida_abajo():
    arriba, abajo = _flanco_subida(-1.0)
    assert abajo and not arriba


def test_flanco_subida_centro():
    arriba, abajo = _flanco_subida(0.0)
    assert not arriba and not abajo
