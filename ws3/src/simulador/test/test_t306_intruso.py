"""Pruebas de T-306: robot intruso grande/lento con segundo mando.

No lanza Gazebo ni mandos reales: prueba por separado las piezas puras
que se pueden probar sin ROS/Gazebo real -
 - parseo de un datagrama UDP del segundo mando (mismo formato JOY,...),
 - la logica de v/w del nodo intruso_joystick (reusa aplicar_zona_muerta),
 - que el xacro del robot efectivamente escala con el arg 'escala'
   (ejecuta xacro de verdad, no un mock, sobre el archivo real del
   paquete) y que con escala=1.0 el resultado es IDENTICO al de antes
   (sin romper los robots de la formacion, que no pasan ese arg).
"""
import math
import os
import re
import subprocess

from simulador.puente_mando_node import PuenteMando
from simulador.esfera_joystick_node import aplicar_zona_muerta


# ------------------------------------------------------------------
# puente_mando: segundo mando, mismo parseo, solo el topico de salida
# cambia (se prueba en el nodo real mas abajo/por inspeccion del launch;
# aqui se prueba que el parseo no distingue mandos, es agnostico).
# ------------------------------------------------------------------

def _datagrama(dpad_y=0.0, boton_a=0):
    campos = ['0.000'] * 6 + ['0.000', f'{dpad_y:.3f}'] + \
        [str(boton_a)] + ['0'] * 10
    return ('JOY,' + ','.join(campos) + '\n').encode('ascii')


def test_parsear_datagrama_segundo_mando_igual_que_el_primero():
    msg = PuenteMando.parsear(_datagrama(dpad_y=1.0, boton_a=1))
    assert msg is not None
    assert msg.axes[7] == 1.0
    assert msg.buttons[0] == 1


# ------------------------------------------------------------------
# Logica v/w del nodo intruso_joystick (funcion pura reusada, no hace
# falta instanciar el Node para probar la parte matematica).
# ------------------------------------------------------------------

def test_intruso_v_max_es_bajo_por_defecto():
    """El intruso debe ser notablemente mas lento que un robot de la
    formacion (VMAX_ROBOT=1.0 m/s en vs_formacion_dos_mandos.launch.py),
    incluso con INTRUSO_V_MAX_TOPE (T-309: tope con RT a fondo)."""
    launch_mod_path = os.path.join(
        os.path.dirname(__file__), '..', 'launch',
        'vs_formacion_dos_mandos.launch.py')
    with open(launch_mod_path) as f:
        contenido = f.read()
    m = re.search(r'INTRUSO_V_MAX_BASE\s*=\s*([0-9.]+)', contenido)
    assert m is not None
    v_max_base_intruso = float(m.group(1))
    m_tope = re.search(r'INTRUSO_V_MAX_TOPE\s*=\s*([0-9.]+)', contenido)
    assert m_tope is not None
    v_max_tope_intruso = float(m_tope.group(1))
    m2 = re.search(r'VMAX_ROBOT\s*=\s*([0-9.]+)', contenido)
    vmax_robot = float(m2.group(1))
    assert v_max_base_intruso < vmax_robot / 2.0, \
        'el intruso debe ser claramente mas lento que los robots de la formación'
    assert v_max_tope_intruso < vmax_robot, \
        'incluso a tope (RT a fondo) el intruso debe seguir siendo mas lento'


def test_aplicar_zona_muerta_escala_v_por_v_max():
    """La misma funcion pura que usa esfera_joystick_node, reusada por
    intruso_joystick_node: a fondo de stick, v = v_max."""
    v_max = 0.15
    zm = 0.12
    v = aplicar_zona_muerta(1.0, zm) * v_max
    assert abs(v - v_max) < 1e-9


# ------------------------------------------------------------------
# Escalado real del xacro (ejecuta xacro de verdad, no un mock).
# ------------------------------------------------------------------

_XACRO = os.path.join(
    os.path.dirname(__file__), '..', '..', 'articubot_one', 'description',
    'robot.urdf.xacro')


def _xacro_de(namespace, escala):
    out = subprocess.run(
        ['xacro', _XACRO, f'namespace:={namespace}', f'escala:={escala}'],
        capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return out.stdout


def test_escala_1_0_no_cambia_las_dimensiones_de_siempre():
    """Los robots de la formación no pasan 'escala' (default 1.0): el URDF
    resultante debe tener el chasis de 0.3x0.3x0.15 de siempre."""
    urdf = _xacro_de('robot0', 1.0)
    assert '<box size="0.3 0.3 0.15"/>' in urdf


def test_escala_3_5_agranda_el_chasis_proporcionalmente():
    urdf = _xacro_de('intruso', 3.5)
    assert '<box size="1.05 1.05 0.525"/>' in urdf


def test_escala_3_5_agranda_la_separacion_de_ruedas_del_plugin():
    urdf = _xacro_de('intruso', 3.5)
    m = re.search(r'<wheel_separation>([0-9.]+)</wheel_separation>', urdf)
    assert m is not None
    assert abs(float(m.group(1)) - 1.225) < 1e-6


# ------------------------------------------------------------------
# T-307: regresión del bug real "todos los robots salieron gigantes".
#
# Causa real (confirmada con un `ros2 launch` real, no solo lectura del
# código): 'escala' es una LaunchConfiguration COMPARTIDA por el proceso
# de launch entero. DeclareLaunchArgument, dentro de rsp.launch.py, NO
# aisla/re-declara el valor por cada IncludeLaunchDescription — solo fija
# un default si el nombre todavía no existe en el contexto compartido.
# Como el include del intruso pasaba escala=3.5 y los includes de
# robot0..N no pasaban 'escala' en absoluto (confiando en el default
# 1.0 de DeclareLaunchArgument), estos últimos heredaban el 3.5 ya fijado
# por el intruso, y por eso TODOS los robots salían gigantes. El fix: cada
# include de rsp.launch.py debe pasar 'escala' explícitamente.
# ------------------------------------------------------------------

def test_cada_include_de_rsp_launch_pasa_escala_explicita():
    """Protege contra volver a omitir 'escala' en algún include de
    rsp.launch.py dentro de vs_formacion_dos_mandos.launch.py: si un
    include no la pasa, hereda silenciosamente el valor de otro include
    (bug real de T-307), así que se exige que todos la pasen."""
    ruta = os.path.join(
        os.path.dirname(__file__), '..', 'launch',
        'vs_formacion_dos_mandos.launch.py')
    with open(ruta) as f:
        contenido = f.read()

    # Cada bloque launch_arguments={...} que incluye rsp_launch (identificado
    # por contener 'namespace') debe contener también 'escala'.
    bloques = re.findall(
        r"launch_arguments=\{([^}]*)\}\.items\(\)", contenido, re.S)
    bloques_de_robot = [b for b in bloques if "'namespace'" in b]
    assert bloques_de_robot, 'no se encontraron includes de robots en el launch'
    for b in bloques_de_robot:
        assert "'escala'" in b, (
            f"un include de robot no pasa 'escala' explícita (bug T-307): {b}")


def test_repro_real_ros2_launch_confirma_fuga_de_escala_sin_el_fix():
    """Reproduce con un ros2 launch REAL (no un mock ni una suposición) el
    mecanismo exacto del bug: dos IncludeLaunchDescription del MISMO
    archivo con DeclareLaunchArgument('escala', default_value='1.0');
    si solo el primero pasa escala=3.5 y el segundo no pasa nada, el
    segundo también sale en 3.5 (fuga confirmada). Si AMBOS pasan su
    propio valor (el fix aplicado en el launch real), cada uno conserva
    el suyo."""
    import subprocess
    import tempfile

    d = tempfile.mkdtemp()
    inner = os.path.join(d, 'inner.launch.py')
    with open(inner, 'w') as f:
        f.write(
            "from launch import LaunchDescription\n"
            "from launch.actions import DeclareLaunchArgument, LogInfo\n"
            "from launch.substitutions import LaunchConfiguration\n\n"
            "def generate_launch_description():\n"
            "    escala = LaunchConfiguration('escala')\n"
            "    return LaunchDescription([\n"
            "        DeclareLaunchArgument('escala', default_value='1.0'),\n"
            "        LogInfo(msg=['ESCALA=', escala]),\n"
            "    ])\n"
        )

    def _outer(con_fix):
        segundo_arg = (
            "launch_arguments={'escala': '1.0'}.items()" if con_fix
            else "")
        return (
            "import os\n"
            "from launch import LaunchDescription\n"
            "from launch.actions import IncludeLaunchDescription\n"
            "from launch.launch_description_sources import PythonLaunchDescriptionSource\n\n"
            f"HERE = {d!r}\n\n"
            "def generate_launch_description():\n"
            "    inner = os.path.join(HERE, 'inner.launch.py')\n"
            "    return LaunchDescription([\n"
            "        IncludeLaunchDescription(PythonLaunchDescriptionSource(inner),\n"
            "            launch_arguments={'escala': '3.5'}.items()),\n"
            "        IncludeLaunchDescription(PythonLaunchDescriptionSource(inner)"
            + (",\n            " + segundo_arg if segundo_arg else "")
            + "),\n"
            "    ])\n"
        )

    def _ejecutar(con_fix):
        outer = os.path.join(d, f'outer_{int(con_fix)}.launch.py')
        with open(outer, 'w') as f:
            f.write(_outer(con_fix))
        out = subprocess.run(['ros2', 'launch', outer],
                              capture_output=True, text=True, timeout=30)
        valores = re.findall(r'ESCALA=([0-9.]+)', out.stdout + out.stderr)
        return valores

    sin_fix = _ejecutar(con_fix=False)
    assert sin_fix == ['3.5', '3.5'], (
        f'se esperaba la fuga del bug (ambos en 3.5), se obtuvo {sin_fix}')

    con_fix = _ejecutar(con_fix=True)
    assert con_fix == ['3.5', '1.0'], (
        f'con el fix cada include debe conservar su propio valor, se obtuvo {con_fix}')
