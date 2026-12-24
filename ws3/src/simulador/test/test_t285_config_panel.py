"""Pruebas de T-285: lectura/escritura del YAML de n_robots y lógica del
panel de control, sin abrir ninguna ventana (no hay entorno gráfico aquí).
"""
import os
import tempfile

from simulador.config_panel import leer_n_robots, escribir_n_robots, N_ROBOTS_DEFAULT
from simulador.panel_control_node import PanelControlNode, FORMACIONES


def _ruta_temporal():
    d = tempfile.mkdtemp()
    return os.path.join(d, 'panel_config.yaml')


def test_leer_n_robots_sin_archivo_usa_default():
    ruta = _ruta_temporal()  # el archivo no existe
    assert leer_n_robots(ruta) == N_ROBOTS_DEFAULT


def test_escribir_y_leer_n_robots():
    ruta = _ruta_temporal()
    escribir_n_robots(7, ruta)
    assert leer_n_robots(ruta) == 7


def test_leer_n_robots_archivo_corrupto_usa_default():
    ruta = _ruta_temporal()
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta, 'w') as f:
        f.write('esto: [no, es, valido: yaml\n')   # YAML mal formado
    assert leer_n_robots(ruta) == N_ROBOTS_DEFAULT


def test_leer_n_robots_sin_clave_usa_default():
    ruta = _ruta_temporal()
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta, 'w') as f:
        f.write('otra_clave: 123\n')
    assert leer_n_robots(ruta) == N_ROBOTS_DEFAULT


def test_leer_n_robots_valor_no_numerico_usa_default():
    ruta = _ruta_temporal()
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta, 'w') as f:
        f.write('n_robots: "no es un numero"\n')
    assert leer_n_robots(ruta) == N_ROBOTS_DEFAULT


def test_leer_n_robots_valor_negativo_usa_default():
    ruta = _ruta_temporal()
    escribir_n_robots(1, ruta)   # válido primero
    with open(ruta, 'w') as f:
        f.write('n_robots: -3\n')
    assert leer_n_robots(ruta) == N_ROBOTS_DEFAULT


def test_escribir_n_robots_invalido_lanza():
    ruta = _ruta_temporal()
    try:
        escribir_n_robots(0, ruta)
        assert False, 'debía lanzar ValueError para n_robots=0'
    except ValueError:
        pass


def test_escribir_n_robots_crea_directorio():
    # mkdtemp ya crea un directorio; se pide uno ANIDADO que no existe,
    # para verificar que escribir_n_robots lo crea (os.makedirs).
    base = tempfile.mkdtemp()
    ruta = os.path.join(base, 'subdir_nuevo', 'panel_config.yaml')
    assert not os.path.isdir(os.path.dirname(ruta))
    escribir_n_robots(3, ruta)
    assert os.path.isfile(ruta)


# ------------------------------------------------------------------
# Lógica del nodo del panel (sin Tk, sin rclpy.init real)
# ------------------------------------------------------------------

class FalsoPanelControlNode:
    """Reusa la lógica pura de conteo de robots activos sin construir un
    Node de rclpy (que requiere rclpy.init)."""
    contar_robots_activos = PanelControlNode.contar_robots_activos

    def __init__(self):
        self._robots_vistos = {}
        self.timeout_robots = 2.0


def test_contar_robots_activos_vacio():
    n = FalsoPanelControlNode()
    assert n.contar_robots_activos() == 0


def test_contar_robots_activos_descuenta_viejos():
    import time
    n = FalsoPanelControlNode()
    ahora = time.monotonic()
    n._robots_vistos = {
        'robot0': ahora,              # reciente: cuenta
        'robot1': ahora - 10.0,       # viejo (> timeout): no cuenta
    }
    assert n.contar_robots_activos() == 1


def test_formaciones_conocidas():
    assert FORMACIONES[0] == 'V'
    assert FORMACIONES[1] == 'Hexágono'
    assert FORMACIONES[2] == 'Línea'
