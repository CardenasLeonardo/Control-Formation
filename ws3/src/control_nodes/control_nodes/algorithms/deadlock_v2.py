"""Boundary following v2 — módulo 2 del planificador del paper:

    G. Ramírez & S. Zeghloul, Robotica 19 (2001), sección 5.2.

Cuando el módulo "reaching the goal" (PVA) entrega u* = 0 sin haber
llegado a la meta, hay deadlock. Este módulo hace que el robot siga el
contorno del obstáculo bloqueante usando el FVP, hasta encontrar un
punto más cercano a la meta que el punto de bloqueo:

  1. Al detectar el deadlock se registra V_block = V(z) y se fija la
     dirección de búsqueda UNA sola vez (Fig. 9): si el punto de
     distancia mínima está del lado IZQUIERDO del robot, se circunvala
     en sentido antihorario (vértice s_L); si está a la derecha, en
     sentido horario (vértice s_R).

  2. En cada ciclo, la "restricción a seguir" es la del rayo LIDAR de
     MENOR distancia (el punto P de distancia mínima del paper) —
     recalculada cada tick, sin heurísticas de identidad: mientras el
     robot bordea a distancia d_s, ese punto se desplaza continuamente
     por el contorno y la normal de la restricción rota sola. Si otro
     obstáculo pasa a ser el más cercano, la restricción seguida salta
     a él automáticamente MANTENIENDO la dirección — el evento de
     conmutación de la Fig. 12 del paper.

  3. El comando aplicado es el vértice de la arista seguida extendida
     HASTA LOS LÍMITES de velocidad (polígono acotado: caja + solo la
     restricción seguida): s_L = extremo de MAYOR w, s_R = extremo de
     MENOR w (Fig. 8). No se deja que los rayos vecinos de la misma
     pared recorten la arista — el vértice siempre topa con la caja.

  4. Se sale del deadlock cuando V(z) < V_block: el robot encontró un
     punto del contorno más cercano a la meta que el punto de bloqueo,
     y vuelve el módulo "reaching the goal" (garantía de convergencia
     global del paper: cada nuevo deadlock queda más cerca de la meta
     que el anterior).
"""

import math


# Convención del mensaje/plotter: dir_busqueda = 1 -> s_R (horario),
# -1 -> s_L (antihorario).
S_R = 1
S_L = -1


class DeadlockV2:

    def __init__(self, umbral_velocidad=0.005, tol_distancia=0.20,
                 margen_v_z=0.05, salida_habilitada=False, pva=None):

        self.umbral_velocidad = umbral_velocidad
        self.tol_distancia    = tol_distancia
        # Histéresis de salida (umbral anti-rebote): V(z) debe bajar de
        # V_block por MÁS que este margen para confirmar la salida.
        # Sin él, apenas el bordeo mueve al robot un épsilon y V(z)
        # queda una milésima por debajo de V_block, se sale, "reaching
        # the goal" vuelve a chocar contra la pared, y se reentra —
        # chattering entrando y saliendo del modo indefinidamente.
        self.margen_v_z   = margen_v_z
        # DEBUG heredado de la experimentación v1: con salida
        # deshabilitada, una vez que entra en deadlock se queda en modo
        # bordeo indefinidamente — aísla el comportamiento del bordeo
        # sin la variable de entrar/salir. Poner en True para el
        # criterio de salida del paper (V(z) < V_block - margen).
        self.salida_habilitada = salida_habilitada
        # Instancia de PVAv2 — se reutilizan closest_ray() y
        # compute_polygon() para no duplicar geometría.
        self.pva = pva

        self.en_deadlock = False

        # --- Estado expuesto (para publicar/graficar) ---
        self.selected_constraint = None   # (A, B, C) seguida este tick
        self.selected_direction  = 0      # S_R / S_L / 0 sin definir
        self.selected_vertex     = None   # vértice aplicado
        self.other_vertex        = None   # el otro extremo de la arista

        self.v_z      = 0.0   # V(z) actual
        self.v_block  = 0.0   # V(z) registrado al ENTRAR en deadlock

    # --------------------------------------------------
    # LYAPUNOV / función distancia del paper
    # --------------------------------------------------

    @staticmethod
    def lyapunov(a, alpha):
        """V(z) = 1/2 a^2 + 1/2 alpha^2 — la misma función usada para
        probar la estabilidad de la ley de control (sección 3), reusada
        como función distancia en el bordeo (sección 5.2)."""
        a     = 0.0 if a     is None else a
        alpha = 0.0 if alpha is None else alpha
        return 0.5 * a * a + 0.5 * alpha * alpha

    # --------------------------------------------------
    # DIRECCIÓN DE BÚSQUEDA (Fig. 9 — fijada UNA vez al entrar)
    # --------------------------------------------------

    @staticmethod
    def select_direction(angulo_punto_minimo):
        """Punto de distancia mínima del lado IZQUIERDO del robot
        (ángulo en (0, pi), sin > 0) -> circunvalar antihorario -> s_L.
        Del lado derecho -> horario -> s_R."""
        return S_L if math.sin(angulo_punto_minimo) > 0.0 else S_R

    # --------------------------------------------------
    # VÉRTICE DE LA ARISTA SEGUIDA SOBRE EL FVP (Fig. 8)
    # --------------------------------------------------

    def select_vertex(self, vertices, constraint, direction, tol=1e-6):
        """Extremos de la arista de `constraint` sobre el polígono
        `vertices`, elegidos por PROYECCIÓN SOBRE LA TANGENTE de la
        arista: s_R -> extremo en la dirección (B, -A), s_L -> extremo
        en (-B, A).

        Con la pared adelante/al costado (A = cos(phi) > 0) esto
        coincide con el clásico "s_R = menor w / s_L = mayor w" de la
        Fig. 8 del paper. Pero al rodear una esquina el punto más
        cercano pasa detrás del costado (phi > 90°, A < 0) y la
        pendiente de la arista se invierte: con el criterio por w el
        extremo elegido salta del lado +vmax al lado -vmax (¡reversa a
        fondo de golpe!). Como la normal (A,B) rota continuamente con
        el punto rastreado, la tangente rota con ella y el extremo
        elegido evoluciona sin saltos al cruzar los 90°."""
        if constraint is None or len(vertices) < 3:
            return None

        A, B, C = constraint
        on_edge = [(v, w) for v, w in vertices if abs(A * v + B * w - C) < tol]
        if len(on_edge) < 2:
            return None

        # Tangente de la arista según el sentido de búsqueda.
        if direction == S_R:
            tau = (B, -A)
        else:
            tau = (-B, A)

        # Proyección de cada extremo sobre la tangente, respecto al
        # punto medio de la arista.
        mx = sum(p[0] for p in on_edge) / len(on_edge)
        my = sum(p[1] for p in on_edge) / len(on_edge)

        def proj(p):
            return (p[0] - mx) * tau[0] + (p[1] - my) * tau[1]

        selected = max(on_edge, key=proj)
        other    = min(on_edge, key=proj)

        self.other_vertex = other
        return selected

    # --------------------------------------------------
    # APLICAR (un ciclo de control)
    # --------------------------------------------------

    def apply(self, u_star, ranges, vertices, distancia=None, alpha=None):
        """u_star: solución del QP del PVA este tick.
        ranges:  lecturas del LIDAR (para localizar el punto mínimo).
        vertices: FVP completo de este tick (todas las restricciones).
        distancia, alpha: error polar (a, alpha) hacia la meta.

        Devuelve (u_final, en_deadlock)."""

        self.v_z = self.lyapunov(distancia, alpha)

        if not self.en_deadlock:
            # --- Detección de entrada (sección 5.2): u* ~ 0 sin haber
            # llegado a la meta.
            speed     = math.hypot(u_star[0], u_star[1])
            near_goal = distancia is not None and distancia <= self.tol_distancia

            if speed < self.umbral_velocidad and not near_goal:
                self.en_deadlock = True
                self.v_block     = self.v_z

                cercano = self.pva.closest_ray(ranges) if self.pva else None
                if cercano is not None:
                    _d, angulo, _c = cercano
                    self.selected_direction = self.select_direction(angulo)
                else:
                    self.selected_direction = S_R

        else:
            # --- Salida (sección 5.2): V(z) < V_block — se encontró un
            # punto del contorno más cercano a la meta que el bloqueo.
            # Con margen de histéresis para no salir por una mejora
            # infinitesimal de un solo tick (efecto rebote). Solo se
            # evalúa con salida_habilitada (heredado del debug v1).
            if self.salida_habilitada:
                near_goal = distancia is not None and distancia <= self.tol_distancia
                if near_goal or (self.v_block - self.v_z) > self.margen_v_z:
                    self.en_deadlock = False

        if not self.en_deadlock:
            self.selected_constraint = None
            self.selected_direction  = 0
            self.selected_vertex     = None
            self.other_vertex        = None
            return u_star, False

        # --------------------------------------------------
        # BORDEO: restricción seguida = rayo de MENOR distancia.
        # --------------------------------------------------
        cercano = self.pva.closest_ray(ranges) if self.pva else None
        if cercano is None:
            # Ningún obstáculo dentro de la zona de influencia: no hay
            # contorno que seguir — se aplica u_star tal cual.
            self.selected_constraint = None
            self.selected_vertex     = None
            self.other_vertex        = None
            return u_star, True

        _d, _angulo, constraint = cercano
        self.selected_constraint = constraint

        # Vértice sobre el polígono ACOTADO: la arista de la restricción
        # seguida se extiende HASTA TOPAR CON LOS LÍMITES de la caja
        # (|v|<=vmax, |w|<=wmax), sin dejar que los rayos vecinos de la
        # misma pared la recorten — el vértice s_L/s_R es el extremo de
        # esa arista completa contra los límites.
        vertex = None
        if self.pva is not None:
            bounded = self.pva.compute_polygon([constraint])
            vertex = self.select_vertex(bounded, constraint, self.selected_direction)

        self.selected_vertex = vertex

        if vertex is None:
            return u_star, True

        return vertex, True
