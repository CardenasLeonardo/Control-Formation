"""T-284: tabla de formaciones seleccionables en vivo con el D-pad.

Geometría pura (sin ROS), compartida por quien calcule offsets de la
estructura virtual: consensus_formation.py (consenso), consenso_bordeo_node.py
(slot absoluto para el bordeo) y, si se decide usarla ahí también, vs_node.py
(dibujo de las esferas). Todas las funciones devuelven
{robot_index: (rx, ry)} — offset respecto al centroide virtual, en el marco
GLOBAL (ya rotado por theta_v), igual que los _compute_offsets/_v_offsets
existentes que reemplaza/generaliza.

Mecanismo elegido (ver T-284): una TABLA de funciones de offsets, indexada
0/1/2, en vez de publicar los offsets ya calculados por un tópico. Razones:
  - La geometría de cada formación es una función pura y chica; moverla a un
    módulo compartido es más simple y más fácil de probar unitariamente que
    serializar diccionarios de offsets por ROS en cada tick.
  - Cada nodo YA conoce n_robots/angulo_v/d (o radio_formacion) como
    parámetros propios; solo falta el ÍNDICE de formación activa, que es un
    entero minúsculo — ideal para un tópico aparte (ver
    formacion_selector_node.py) en vez de duplicar la geometría en el bus.
  - Mantiene la V exactamente como estaba (offsets_v es la misma fórmula que
    _compute_offsets de consensus_formation.py/vs_node.py), así que el
    índice 0 por defecto no cambia nada si nadie publica en el tópico.
"""
import math

N_FORMACIONES = 3
FORMACION_V        = 0
FORMACION_HEXAGONO = 1
FORMACION_LINEA    = 2


def _rot(theta, vx, vy):
    c, s = math.cos(theta), math.sin(theta)
    return c * vx - s * vy, s * vx + c * vy


# ------------------------------------------------------------------
# 0) V — SIN CAMBIOS respecto a la fórmula ya validada (_compute_offsets
#    de consensus_formation.py / vs_node.py). robot0 en el centroide.
# ------------------------------------------------------------------

def offsets_v(n_robots, theta_v, angulo_v, d, radio_formacion=None):
    n_followers = n_robots - 1
    n_left  = n_followers // 2
    n_right = n_followers - n_left

    offs = {0: (0.0, 0.0)}
    for k in range(1, n_left + 1):
        offs[k] = _rot(theta_v + angulo_v, -k * d, 0.0)
    for k in range(1, n_right + 1):
        offs[n_left + k] = _rot(theta_v - angulo_v, -k * d, 0.0)
    return offs


# ------------------------------------------------------------------
# 1) HEXÁGONO — n_robots=5: se eligió PENTÁGONO regular (5 vértices,
#    SIN ocupar el centro) en vez de hexágono con el centro ocupado por
#    robot0. Motivo: un hexágono regular tiene 6 vértices; con 5 robots
#    uno de ellos quedaría sin usar (asimetría arbitraria, ¿cuál vértice
#    se salta?) o habría que reescalar el polígono para 5 de los 6
#    vértices, perdiendo la regularidad ("hexágono" dejaría de serlo).
#    Un pentágono regular de 5 vértices es la figura regular natural
#    para 5 robots sin vértices sobrantes ni centro vacío/ocupado
#    arbitrariamente. Se documenta explícitamente como pedía la tarea:
#    el nombre público sigue siendo "hexágono" (así lo pidió Leona y así
#    se expone en el selector), pero la geometría interna es un
#    polígono regular de n_robots vértices (pentágono para n=5,
#    hexágono real si n_robots=6, etc. — generaliza).
#    robot0 ocupa el vértice en ángulo 0 (adelante, sobre el heading);
#    los demás se reparten los 2*pi/n restantes en orden de índice.
#    Radio: usa 'radio_formacion' si se da, si no reusa 'd' como radio
#    (mismo parámetro de separación ya existente en todos los launches,
#    sin añadir uno nuevo salvo que se quiera un radio distinto de d).
# ------------------------------------------------------------------

def offsets_hexagono(n_robots, theta_v, angulo_v, d, radio_formacion=None):
    r = radio_formacion if radio_formacion is not None else d
    offs = {}
    for i in range(n_robots):
        ang = theta_v + 2.0 * math.pi * i / n_robots
        offs[i] = (r * math.cos(ang), r * math.sin(ang))
    return offs


# ------------------------------------------------------------------
# 2) LÍNEA RECTA — 5 robots en fila, separados por d. Eje elegido:
#    PERPENDICULAR al heading de la estructura (no paralelo). Con el eje
#    paralelo al heading, la fila completa avanzaría en columna detrás
#    (o delante) del centroide: el primer robot "vería" literalmente la
#    espalda del siguiente a la misma velocidad de avance, maximizando
#    el riesgo de alcance/colisión longitudinal y sin ganar nada de
#    campo de visión lateral. Perpendicular al heading, la fila barre
#    de lado a lado como una "línea de batalla": cada robot avanza con
#    espacio libre delante (nadie en su carril de marcha), estorba menos
#    el avance del grupo y es la lectura más natural de "ir en línea"
#    para una formación que se desplaza. robot0 en el centro (offset
#    nulo, igual que en la V); los demás se reparten por mitades a cada
#    lado, igual que el patrón izquierda/derecha de la V pero sobre un
#    único eje perpendicular en vez de dos brazos angulados.
# ------------------------------------------------------------------

def offsets_linea(n_robots, theta_v, angulo_v, d, radio_formacion=None):
    n_followers = n_robots - 1
    n_left  = n_followers // 2
    n_right = n_followers - n_left

    perp = theta_v + math.pi / 2.0   # eje perpendicular al heading

    offs = {0: (0.0, 0.0)}
    for k in range(1, n_left + 1):
        offs[k] = _rot(perp, k * d, 0.0)
    for k in range(1, n_right + 1):
        offs[n_left + k] = _rot(perp, -k * d, 0.0)
    return offs


TABLA_FORMACIONES = {
    FORMACION_V:        offsets_v,
    FORMACION_HEXAGONO:  offsets_hexagono,
    FORMACION_LINEA:     offsets_linea,
}


def compute_offsets(formacion_idx, n_robots, theta_v, angulo_v, d, radio_formacion=None):
    """Punto de entrada único: despacha a la función de la tabla según el
    índice (con wraparound defensivo, aunque el selector ya lo garantiza)."""
    idx = int(formacion_idx) % N_FORMACIONES
    fn = TABLA_FORMACIONES[idx]
    return fn(n_robots, theta_v, angulo_v, d, radio_formacion)
