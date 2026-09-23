import math


# Convención del mensaje/plotter: dir_busqueda = 1 -> s_R (horario),
# -1 -> s_L (antihorario).
S_R = 1
S_L = -1


class DeadlockV2:

    def __init__(self, umbral_velocidad=0.005, tol_distancia=0.20,
                 margen_v_z=0.05, margen_direccion=0.0,
                 salida_habilitada=False, pva=None):

        self.umbral_velocidad = umbral_velocidad
        self.tol_distancia    = tol_distancia
        self.margen_v_z   = margen_v_z
        # Histéresis del criterio de salida por DIRECCIÓN LIBRE (ver
        # direccion_libre() más abajo): cuánto margen algebraico exigir
        # antes de aceptar que la dirección hacia la meta ya no está
        # bloqueada por la restricción seguida, para evitar rebote justo
        # al filo del semiplano.
        self.margen_direccion  = margen_direccion
        self.salida_habilitada = salida_habilitada
        self.pva = pva

        self.en_deadlock = False

        # --- Estado expuesto (para publicar/graficar) ---
        self.selected_constraint = None   # (A, B, C) seguida este tick
        self.selected_direction  = 0      # S_R / S_L / 0 sin definir
        self.selected_vertex     = None   # vértice aplicado
        self.other_vertex        = None   # el otro extremo de la arista

        self.v_z      = 0.0   # V(z) actual (solo para ENTRADA y debug)
        self.v_block  = 0.0   # V(z) registrado al ENTRAR en deadlock
        self.margen_meta = 0.0   # margen algebraico del criterio de salida

    # --------------------------------------------------
    # LYAPUNOV / función distancia 
    # --------------------------------------------------

    @staticmethod
    def lyapunov(a, alpha):

        a     = 0.0 if a     is None else a
        alpha = 0.0 if alpha is None else alpha
        return 0.5 * a * a + 0.5 * alpha * alpha

    # --------------------------------------------------
    # DIRECCIÓN DE BÚSQUEDA Fig. 9 — fijada UNA vez al entrar
    # --------------------------------------------------

    @staticmethod
    def select_direction(angulo_punto_minimo):
        # Si el obstáculo más cercano está a la IZQUIERDA del robot
        # (sin(ángulo) > 0, en el marco del robot con 0° = adelante),
        # hay que girar en sentido HORARIO (S_R) para alejarse de él y
        # empezar a bordearlo tangencialmente; si está a la DERECHA,
        # se gira ANTIHORARIO (S_L). Antes estaba invertido: el robot
        # giraba hacia el mismo lado donde estaba el obstáculo en vez
        # de alejarse, lo que hacía que no siempre tomara el lado más
        # obvio/corto al iniciar el bordeo.
        return S_R if math.sin(angulo_punto_minimo) > 0.0 else S_L

    # --------------------------------------------------
    # DIRECCIÓN LIBRE HACIA LA META — criterio de salida
    # --------------------------------------------------
    #
    # V(z) < V_block asume una meta ESTÁTICA (solo así V(z) decrece de
    # forma monótona por construcción de Lyapunov). Con una meta que se
    # mueve (el slot avanza con la estructura virtual) esa garantía no
    # aplica: V(z) puede bajar solo porque la meta se acercó, no porque
    # el robot haya progresado bordeando.
    #
    # build_constraints() ya mapea una lectura polar (d, ángulo) del
    # LIDAR a una restricción de velocidad (A, B, C) = (cos ang,
    # rp·sin ang, xi·ratio). La meta-slot, expresada también en polares
    # respecto al robot (alpha = ángulo, ya calculado para la ley de
    # control), tiene la MISMA forma angular — no como una restricción
    # más del FVP (no tiene sentido frenar por estar cerca de la meta),
    # sino como la DIRECCIÓN (A, B) que representaría "ir derecho a la
    # meta" en el espacio de velocidades.
    #
    # El criterio: ¿esa dirección ya cae del lado permitido (<= C) de la
    # restricción que el robot está siguiendo en el bordeo? Si sí, el
    # obstáculo que lo bloqueaba ya no obstruye la línea directa a la
    # meta — señal de salida honesta, geométrica, que no depende de una
    # V_block congelada contra una meta vieja.
    def direccion_libre(self, alpha, constraint, rp_x=None, rp_y=None):
        """rp_x/rp_y: brazo de palanca del sensor DUEÑO de `constraint`
        (por defecto, self.pva.rp — el sensor único centrado, caso
        original). Con varios LiDARs, `constraint` puede venir de
        cualquiera de ellos (ver closest_ray_multi) y hay que evaluar
        A_meta/B_meta con el RP_i de ESE sensor, no uno fijo — si no,
        el criterio de salida queda descalibrado para 3 de cada 4
        rayos posibles."""
        if alpha is None or constraint is None or self.pva is None:
            return False, 0.0

        if rp_x is None:
            rp_x, rp_y = self.pva.rp, 0.0

        A, B, C = constraint
        A_meta = math.cos(alpha)
        B_meta = rp_x * math.sin(alpha) - rp_y * math.cos(alpha)

        margen = C - (A * A_meta + B * B_meta)
        return margen > self.margen_direccion, margen

    # --------------------------------------------------
    # VÉRTICE DE LA ARISTA SEGUIDA SOBRE EL PVA Fig. 8
    # --------------------------------------------------

    def select_vertex(self, vertices, constraint, direction, tol=1e-6):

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
    # APLICAR en cada ciclo de control
    # --------------------------------------------------

    def apply(self, u_star, ranges, vertices, distancia=None, alpha=None,
              cercano=None):

        self.v_z = self.lyapunov(distancia, alpha)

        # Restricción vigente ESTE tick (rayo de menor distancia) — se
        # calcula una sola vez y se reutiliza tanto para el criterio de
        # salida (necesita la restricción ACTUAL, no la del tick
        # anterior) como para el bordeo más abajo.
        #
        # `cercano` se puede pasar ya calculado (p. ej. desde
        # PVAv2.closest_ray_multi en el caso de varios LiDARs con pose
        # propia, donde el (A,B,C) de cada rayo depende de CUÁL sensor
        # lo emitió, no solo de `ranges`) — si no se pasa, se calcula
        # aquí con closest_ray(ranges) (caso original, un solo sensor).
        if cercano is None and self.pva is not None:
            cercano = self.pva.closest_ray(ranges)
        constraint_actual = cercano[2] if cercano is not None else None
        # RP_i del sensor dueño de constraint_actual (closest_ray /
        # closest_ray_multi ya lo devuelven como 4º/5º elemento) — lo
        # necesita direccion_libre() para evaluar la dirección hacia la
        # meta con el brazo de palanca correcto, no uno fijo.
        rp_actual = (cercano[3], cercano[4]) if cercano is not None else (None, None)

        if not self.en_deadlock:
            # --- Detección de entrada (sección 5.2): u* ~ 0 sin haber
            # llegado a la meta.
            speed     = math.hypot(u_star[0], u_star[1])
            near_goal = distancia is not None and distancia <= self.tol_distancia

            if speed < self.umbral_velocidad and not near_goal:
                self.en_deadlock = True
                self.v_block     = self.v_z

                if cercano is not None:
                    _d, angulo = cercano[0], cercano[1]
                    self.selected_direction = self.select_direction(angulo)
                else:
                    self.selected_direction = S_R

        else:
            # --- Salida: DIRECCIÓN LIBRE hacia la meta (ver
            # direccion_libre más arriba) — reemplaza a V(z) < V_block,
            # que solo es válido con meta estática. Con margen de
            # histéresis para evitar rebote justo al filo del semiplano.
            if self.salida_habilitada:
                near_goal = distancia is not None and distancia <= self.tol_distancia
                libre, self.margen_meta = self.direccion_libre(
                    alpha, constraint_actual, rp_actual[0], rp_actual[1])
                if near_goal or libre:
                    self.en_deadlock = False

        if not self.en_deadlock:
            self.selected_constraint = None
            self.selected_direction  = 0
            self.selected_vertex     = None
            self.other_vertex        = None
            return u_star, False

        # --------------------------------------------------
        # BORDEO, la restricción seguida es el rayo de MENOR distancia.
        # --------------------------------------------------
        if cercano is None:
            # Ningún obstáculo dentro de la zona de influencia: no hay
            # contorno que seguir — se aplica u_star tal cual.
            self.selected_constraint = None
            self.selected_vertex     = None
            self.other_vertex        = None
            return u_star, True

        constraint = constraint_actual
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
