import math


class Deadlock:

    def __init__(self,
                 umbral_velocidad=0.005,
                 tol_distancia=0.20,
                 margen_v_z=0.05,
                 pva=None):

        self.umbral_velocidad = umbral_velocidad
        self.tol_distancia    = tol_distancia
        self.margen_v_z       = margen_v_z
        # Instancia de PVA — se reutiliza compute_polygon() para armar,
        # en modo deadlock, el polígono ACOTADO de solo los límites de
        # caja (v_max/w_max) + la restricción rastreada. El polígono
        # completo del PVA (con TODAS las restricciones del LIDAR) sigue
        # calculándose igual, sin cambios, para el QP y para graficarlo
        # gris de fondo — el acotado es exclusivamente de dónde sale el
        # vértice perseguido en deadlock.
        self.pva = pva
        self.en_deadlock = False


        self.selected_constraint = None   # (A, B, C) rastreada
        self.selected_direction  = 0      # 1 = sR, -1 = sL, 0 = sin definir
        self.selected_vertex     = None   # vértice perseguido
        self.other_vertex        = None   # otro extremo de la misma arista
        self.bounded_polygon     = None   # polígono acotado: caja + restricción rastreada

        self.v_z          = 0.0   # V(z) actual
        self.v_z_anterior = 0.0   # V(z) capturado al ENTRAR en deadlock

    # --------------------------------------------------
    # LYAPUNOV
    # --------------------------------------------------

    @staticmethod
    def lyapunov(a, alpha):
        """V(z) = 1/2 a^2 + 1/2 alpha^2 — error de posición y de
        orientación combinados."""
        a     = 0.0 if a     is None else a
        alpha = 0.0 if alpha is None else alpha
        return 0.5 * a * a + 0.5 * alpha * alpha

    # --------------------------------------------------
    # DETECTAR DEADLOCK_IN
    # --------------------------------------------------

    def detect_deadlock_in(self, u_star, distancia=None):
        """Condición de ENTRADA a deadlock: ‖u*‖ casi cero y (si se
        conoce la distancia a la meta) el robot todavía no llegó."""
        speed     = math.hypot(u_star[0], u_star[1])
        near_goal = distancia is not None and distancia <= self.tol_distancia

        self.en_deadlock = speed < self.umbral_velocidad and not near_goal
        return self.en_deadlock

    # --------------------------------------------------
    # DETECTAR DEADLOCK_OUT
    # --------------------------------------------------

    def detect_deadlock_out(self, distancia=None):
        """Condición de SALIDA de deadlock, independiente de la
        estrategia de bordeo: el robot ya llegó a la meta, o V(z) bajó
        más de margen_v_z respecto al valor capturado al ENTRAR
        (v_z_anterior) — es decir, en el camino de bordeo se encontró un
        punto genuinamente más cerca de la meta y libre. El margen evita
        confirmar la salida por una mejora minúscula/ruido de un tick."""
        near_goal = distancia is not None and distancia <= self.tol_distancia
        improved  = (self.v_z_anterior - self.v_z) > self.margen_v_z

        cleared = near_goal or improved
        if cleared:
            self.en_deadlock = False

        return cleared

    # --------------------------------------------------
    # SELECCIONAR RESTRICCIÓN
    # --------------------------------------------------

    @staticmethod
    def is_box_limit(constraint, tol=1e-9):
        """True si `constraint` es uno de los 4 límites fijos de caja
        (±1,0,vmax) / (0,±1,wmax) que build_constraints agrega siempre
        en pva.py — no vienen de ningún rayo del LIDAR, son constantes.
        Se excluyen del rastreo (track_constraint) porque su normal
        tiene similitud coseno EXACTAMENTE 1.0 consigo misma en cada
        tick: si el rastreo llega a caer en un límite, ningún rayo real
        (con normal apenas distinta) puede volver a superarlo, y el
        tracking queda atrapado ahí para siempre aunque el polígono real
        siga cambiando — confirmado en corridas reales (theta y
        constraint congelados minutos enteros tras caer en (0,-1,wmax))."""
        A, B, _C = constraint
        return (abs(abs(A) - 1.0) < tol and abs(B) < tol) or \
               (abs(A) < tol and abs(abs(B) - 1.0) < tol)

    @staticmethod
    def active_constraints(constraints, vertices, tol=1e-4):
        """Restricciones que realmente forman una arista del polígono
        ACTUAL (dos de sus vértices sobre la recta A*v + B*w = C) —
        descarta las que, aunque presentes en `constraints`, no llegan a
        tocar el polígono resultante del recorte de semiplanos."""
        active = []
        for A, B, C in constraints:
            on_line = 0
            for v, w in vertices:
                if abs(A * v + B * w - C) < tol:
                    on_line += 1
            if on_line >= 2:
                active.append((A, B, C))
        return active

    def select_constraint(self, constraints, vertices, tol=1e-4):
        """Restricción bloqueante: la de menor distancia perpendicular
        al origen, entre las activas (ver active_constraints)."""
        active = self.active_constraints(constraints, vertices, tol)

        pool = active if active else constraints
        if not pool:
            return None

        best         = None
        best_distance = None
        for A, B, C in pool:
            distancia = abs(C) / math.hypot(A, B)
            if best_distance is None or distancia < best_distance:
                best_distance = distancia
                best          = (A, B, C)

        return best

    # --------------------------------------------------
    # SELECCIONAR DIRECCIÓN
    # --------------------------------------------------

    def select_direction(self, constraint):
        """Dirección de bordeo a partir del ángulo de la restricción
        seleccionada: B >= 0 -> 1 (sR), B < 0 -> -1 (sL)."""
        if constraint is None:
            return 1
        _A, B, _C = constraint
        return 1 if B >= 0 else -1

    # --------------------------------------------------
    # SELECCIONAR VÉRTICE
    # --------------------------------------------------

    def select_vertex(self, constraint, direction, fallback=None, tol=1e-4):
        """Vértice de la arista rastreada ACTUAL — depende solo de
        constraint y direction de este mismo tick.

        En modo deadlock, el vértice NO sale del polígono completo del
        PVA (todas las restricciones del LIDAR) — sale del polígono
        ACOTADO formado únicamente por los límites de caja (v_max/w_max)
        y la restricción rastreada, reconstruido acá con
        pva.compute_polygon([constraint]) (mismo clipping que ya usa
        PVA, reutilizado). Ese polígono acotado queda expuesto en
        self.bounded_polygon para graficarlo.

        Entre los dos extremos de esa arista (on_edge, en el orden en
        que vienen del polígono acotado), se asocia directamente:
        direction==1 -> on_edge[1], direction==-1 -> on_edge[0]."""
        if constraint is None or self.pva is None:
            self.bounded_polygon = None
            return fallback

        bounded = self.pva.compute_polygon([constraint])
        self.bounded_polygon = bounded

        if len(bounded) < 3:
            return fallback

        A, B, C = constraint
        on_edge = [(v, w) for v, w in bounded if abs(A * v + B * w - C) < tol]
        if len(on_edge) < 2:
            return fallback

        p0, p1 = on_edge[0], on_edge[1]

        selected, other = (p1, p0) if direction == 1 else (p0, p1)
        self.other_vertex = other
        return selected

    # --------------------------------------------------
    # RASTREAR LA MISMA RESTRICCIÓN ENTRE TICKS
    # --------------------------------------------------

    def track_constraint(self, tracked, constraints, vertices, tol=1e-4):
        """Restricción, entre las ACTIVAS del tick actual (ver
        active_constraints — las que realmente forman una arista visible
        del polígono completo), que corresponde a la EVOLUCIÓN de
        `tracked` (la fijada al entrar en deadlock) — no la "más
        bloqueante" recalculada desde cero. Se compara por similitud
        angular: el producto punto entre las normales (A,B) de cada
        restricción, normalizado, da el coseno del ángulo entre ellas. C
        se ignora a propósito — cambia mucho solo porque el robot se
        acerca o aleja del obstáculo, no porque sea uno distinto; la
        dirección de la normal en cambio varía poco y de forma
        predecible tick a tick si es la misma pared/obstáculo. Siempre se
        toma la de mayor proyección (similitud), sin umbral mínimo.

        Exigir "activa" garantiza que la restricción rastreada (la línea
        roja del plot) siempre coincida con una arista real y visible
        del polígono completo — sin este filtro, podía terminar
        rastreando una normal ya dominada por otras restricciones más
        estrictas, que no delimitaba nada visible.

        Además se excluyen los 4 límites de caja (ver is_box_limit):
        su similitud coseno consigo mismos es exactamente 1.0, así que
        una vez que el rastreo cae en uno, ningún rayo real del LIDAR
        puede volver a superarlo — queda atrapado ahí indefinidamente
        aunque el polígono real siga cambiando (confirmado en corridas
        reales: constraint y theta congelados minutos enteros)."""
        if tracked is None:
            return tracked

        active = [c for c in self.active_constraints(constraints, vertices, tol)
                  if not self.is_box_limit(c)]
        if not active:
            return tracked

        tA, tB, _tC = tracked
        t_norm = math.hypot(tA, tB)
        if t_norm < 1e-12:
            return tracked

        best            = None
        best_similarity = None
        for A, B, C in active:
            norm = math.hypot(A, B)
            if norm < 1e-12:
                continue
            similarity = (A * tA + B * tB) / (norm * t_norm)   # cos(ángulo)
            if best_similarity is None or similarity > best_similarity:
                best_similarity = similarity
                best            = (A, B, C)

        return best if best is not None else tracked

    # --------------------------------------------------
    # APLICAR
    # --------------------------------------------------

    def apply(self, _u_ref, u_star, constraints, vertices, distancia=None, alpha=None):
        self.v_z = self.lyapunov(distancia, alpha)

        # DEBUG: criterio de salida deshabilitado a propósito — una vez
        # que entra en deadlock, se queda en modo bordeo indefinidamente.
        # Así se aísla el rastreo de arista/vértice del efecto bang-bang,
        # sin la variable extra de entrar/salir alternadamente.
        was_deadlocked = self.en_deadlock
        if not self.en_deadlock:
            self.detect_deadlock_in(u_star, distancia)

        if self.en_deadlock:
            if not was_deadlocked:
                # T(0): se impone la arista bloqueante y la dirección de
                # búsqueda — no hay arista anterior todavía.
                self.v_z_anterior = self.v_z

                self.selected_constraint = self.select_constraint(constraints, vertices)
                self.selected_direction  = self.select_direction(self.selected_constraint)
            else:
                # T(N): se rastrea la arista más parecida a la anterior
                # (mayor proyección de normales). La dirección no se
                # recalcula.
                self.selected_constraint = self.track_constraint(
                    self.selected_constraint, constraints, vertices
                )

            # El vértice sale del polígono ACOTADO (caja + restricción
            # rastreada, ver select_vertex), no del polígono completo del
            # PVA. Si por algún motivo no queda bien definido este tick,
            # se retiene el vértice del tick anterior (fallback).
            self.selected_vertex = self.select_vertex(
                self.selected_constraint, self.selected_direction,
                fallback=self.selected_vertex
            )

            u_final = self.selected_vertex if self.selected_vertex is not None else u_star
        else:
            self.selected_constraint = None
            self.selected_direction  = 0
            self.selected_vertex     = None
            self.other_vertex        = None
            self.bounded_polygon     = None
            u_final = u_star

        return u_final, self.en_deadlock
