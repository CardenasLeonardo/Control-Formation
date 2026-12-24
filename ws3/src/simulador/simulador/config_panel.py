"""Lectura/escritura del YAML de configuración del panel de control (T-285).

Usado por panel_control_node.py (escribe n_robots antes de lanzar) y por
vs_node.py / vs_formacion_joystick.launch.py (leen n_robots como default,
sin romper nada si el archivo no existe o está mal formado).

Separado en su propio módulo, sin dependencias de ROS ni de Tk, para que
tanto el panel como vs_node puedan importarlo y para poder probarlo con
pruebas unitarias simples (parseo de YAML, fallback a default).
"""
import os

try:
    import yaml
except ImportError:
    yaml = None

N_ROBOTS_DEFAULT = 5
FORMACION_INICIAL_DEFAULT = 0   # 0=V, 1=Hexágono, 2=Línea (ver formacion_selector_node)
# T-308: 0=solo formación (vs_formacion_joystick.launch.py), 1=formación +
# robot intruso (vs_formacion_dos_mandos.launch.py, T-306/T-307).
ESCENARIO_DEFAULT = 0

# Ruta por defecto: dentro del paquete simulador, junto a 'launch' y
# 'models', para que tanto el panel (corrido desde cualquier directorio)
# como vs_node (que conoce su propio paquete) la encuentren igual.
#
# os.path.realpath (no solo abspath) es necesario porque con
# --symlink-install este archivo se ejecuta desde build/simulador/simulador/
# (un symlink al archivo real en src/simulador/simulador/); sin resolver el
# symlink, la ruta calculada caería en build/simulador/config/, un
# directorio que colcon no instala y que no comparte con src/simulador/.
_AQUI = os.path.dirname(os.path.realpath(__file__))
RUTA_CONFIG_DEFAULT = os.path.join(
    os.path.dirname(_AQUI), 'config', 'panel_config.yaml')


def leer_n_robots(ruta=RUTA_CONFIG_DEFAULT, default=N_ROBOTS_DEFAULT):
    """Lee n_robots del YAML si existe y es válido; si no, devuelve
    'default' sin lanzar ninguna excepción (para no romper el arranque de
    vs_node ni del launch si el archivo falta, está vacío o corrupto)."""
    if yaml is None:
        return default
    if not os.path.isfile(ruta):
        return default
    try:
        with open(ruta, 'r') as f:
            datos = yaml.safe_load(f)
    except Exception:
        return default
    if not isinstance(datos, dict):
        return default
    n = datos.get('n_robots', default)
    try:
        n = int(n)
    except (TypeError, ValueError):
        return default
    if n < 1:
        return default
    return n


def leer_formacion_inicial(ruta=RUTA_CONFIG_DEFAULT, default=FORMACION_INICIAL_DEFAULT):
    """Igual que leer_n_robots pero para 'formacion_inicial' (T-287); no
    exige que n_robots > 0, solo que sea un entero >= 0."""
    if yaml is None:
        return default
    if not os.path.isfile(ruta):
        return default
    try:
        with open(ruta, 'r') as f:
            datos = yaml.safe_load(f)
    except Exception:
        return default
    if not isinstance(datos, dict):
        return default
    v = datos.get('formacion_inicial', default)
    try:
        v = int(v)
    except (TypeError, ValueError):
        return default
    if v < 0:
        return default
    return v


def leer_escenario(ruta=RUTA_CONFIG_DEFAULT, default=ESCENARIO_DEFAULT):
    """Igual que leer_formacion_inicial pero para 'escenario' (T-308):
    0=solo formación, 1=formación + robot intruso."""
    if yaml is None:
        return default
    if not os.path.isfile(ruta):
        return default
    try:
        with open(ruta, 'r') as f:
            datos = yaml.safe_load(f)
    except Exception:
        return default
    if not isinstance(datos, dict):
        return default
    v = datos.get('escenario', default)
    try:
        v = int(v)
    except (TypeError, ValueError):
        return default
    if v < 0:
        return default
    return v


def escribir_configuracion(n_robots, formacion_inicial=0, ruta=RUTA_CONFIG_DEFAULT,
                            escenario=ESCENARIO_DEFAULT):
    """Escribe n_robots, formacion_inicial y escenario al mismo YAML (T-287,
    escenario añadido en T-308), creando el directorio si hace falta.
    Reemplaza el archivo entero: si en el futuro se agregan más claves al
    YAML del panel, deben pasarse aquí también para no perderlas al
    guardar desde la UI."""
    n_robots = int(n_robots)
    if n_robots < 1:
        raise ValueError(f'n_robots debe ser >= 1, recibido: {n_robots}')
    formacion_inicial = int(formacion_inicial)
    if formacion_inicial < 0:
        raise ValueError(
            f'formacion_inicial debe ser >= 0, recibido: {formacion_inicial}')
    escenario = int(escenario)
    if escenario < 0:
        raise ValueError(f'escenario debe ser >= 0, recibido: {escenario}')
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    datos = {'n_robots': n_robots, 'formacion_inicial': formacion_inicial,
             'escenario': escenario}
    if yaml is not None:
        with open(ruta, 'w') as f:
            yaml.safe_dump(datos, f)
    else:
        # Sin PyYAML disponible: formato mínimo manual, igual de válido
        # para leer_n_robots/leer_formacion_inicial/leer_escenario (solo
        # necesitan '<clave>: <valor>' por línea).
        with open(ruta, 'w') as f:
            f.write(f'n_robots: {n_robots}\n')
            f.write(f'formacion_inicial: {formacion_inicial}\n')
            f.write(f'escenario: {escenario}\n')


def escribir_n_robots(n_robots, ruta=RUTA_CONFIG_DEFAULT):
    """Compatibilidad con T-285: escribe solo n_robots, conservando la
    formacion_inicial/escenario ya guardados en el archivo si existían (o
    sus defaults)."""
    formacion_actual = leer_formacion_inicial(ruta)
    escenario_actual = leer_escenario(ruta)
    escribir_configuracion(n_robots, formacion_actual, ruta, escenario_actual)
