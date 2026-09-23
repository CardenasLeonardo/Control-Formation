"""PVA v2 — implementación fiel al paper:

    G. Ramírez & S. Zeghloul, "Collision-free path planning for
    nonholonomic mobile robots using a new obstacle representation in
    the velocity space", Robotica 19 (2001), pp. 543-555.

Módulo 1 del planificador ("reaching the goal"): mapea los obstáculos
de la zona de influencia como restricciones lineales sobre el espacio
de velocidades (v, w) del robot — el Feasible Velocities Polygon (FVP)
— y resuelve el problema de mínima distancia entre el FVP y u_goal.

TODOS los rayos del LIDAR con 0 < d <= d_influencia generan una
restricción (velocity damper, eq. de la sección 5.1 del paper):

    (v·m + w·k̂×RP)·n <= xi·(d - d_s)/(d_i - d_s)

con el punto P en la posición del sensor (a rp por delante del centro
R del eje): A = cos(phi), B = rp·sin(phi), C = xi·ratio, donde phi es
el ángulo del rayo en el marco del robot.
"""

import math
import numpy as np
from scipy.optimize import minimize


class PVAv2:

    def __init__(self,
                 d_seguro=0.3,
                 d_influencia=1.0,
                 xi=1.0,
                 rp=0.25,
                 v_max=0.5,
                 w_max=0.5,
                 n_rayos_usados=None):

        self.d_seguro       = d_seguro
        self.d_influencia   = d_influencia
        self.xi             = xi
        self.rp             = rp
        self.v_max          = v_max
        self.w_max          = w_max
        self.n_rayos_usados = n_rayos_usados

    # --------------------------------------------------
    # ÍNDICES SUBMUESTREADOS
    # --------------------------------------------------

    def sampled_indices(self, n):
        if self.n_rayos_usados is None or self.n_rayos_usados >= n:
            return range(n)
        step = n // self.n_rayos_usados
        return range(0, n, step)

    def sampled_rays(self, ranges):
        """(distancias, angulos) de los rayos submuestreados, SIN
        filtrar por d_influencia — para el radar del plotter."""
        n = len(ranges)
        distancias, angulos = [], []
        for i in self.sampled_indices(n):
            distancias.append(ranges[i])
            angulos.append(-math.pi + i * (2.0 * math.pi / n))
        return distancias, angulos

    # --------------------------------------------------
    # RAYO MÁS CERCANO (punto P de distancia mínima del paper)
    # --------------------------------------------------

    def closest_ray(self, ranges):
        """El rayo de MENOR distancia dentro de la zona de influencia —
        equivale al punto P-Q de distancia mínima robot-obstáculo del
        paper (Fig. 5). Devuelve (d, angulo, (A, B, C)) o None si
        ningún rayo detecta nada dentro de d_influencia.

        En el paper la restricción de cada obstáculo se construye
        justamente desde ese punto de distancia mínima; con LIDAR, ese
        punto es directamente el rayo más cercano, sin necesidad de
        clasificar qué rayos pertenecen a qué obstáculo."""
        n = len(ranges)
        best = None
        for i in self.sampled_indices(n):
            d = ranges[i]
            if d <= 0 or d > self.d_influencia:
                continue
            if best is None or d < best[0]:
                angulo = -math.pi + i * (2.0 * math.pi / n)
                best = (d, angulo)

        if best is None:
            return None

        d, angulo = best
        return d, angulo, self._constraint_de_rayo(d, angulo), self.rp, 0.0

    def closest_ray_multi(self, sensores):
        """Igual que closest_ray(), pero buscando entre los rayos de
        VARIOS sensores con pose propia (ver build_constraints_multi):
        sensores = [(ranges_i, rp_x_i, rp_y_i, yaw_i), ...].

        Necesario para DeadlockV2 en el caso multi-LiDAR: closest_ray()
        siempre usa self.rp (el brazo de palanca del sensor ÚNICO
        centrado), así que si se le pasa una lista de rangos fusionada
        de varios sensores lo hace con el RP_i equivocado para
        cualquier rayo que no venga del sensor frontal — la restricción
        seguida durante el bordeo (selected_constraint/vertex, ver
        DeadlockV2.apply) queda mal orientada. Aquí se calcula (A, B, C)
        con el RP_i REAL del sensor dueño de ese rayo."""
        best = None   # (d, angulo_robot, rp_x, rp_y)
        for ranges, rp_x, rp_y, yaw in sensores:
            n = len(ranges)
            for i in self.sampled_indices(n):
                d = ranges[i]
                if d <= 0 or d > self.d_influencia:
                    continue
                if best is None or d < best[0]:
                    angulo_local = -math.pi + i * (2.0 * math.pi / n)
                    angulo_robot = angulo_local + yaw
                    best = (d, angulo_robot, rp_x, rp_y)

        if best is None:
            return None

        d, angulo, rp_x, rp_y = best
        return d, angulo, self._constraint_de_rayo(d, angulo, rp_x, rp_y), rp_x, rp_y

    def _constraint_de_rayo(self, d, angulo):
        """Restricción (A, B, C) del velocity damper para un rayo con
        distancia d y ángulo `angulo` en el marco del robot, asumiendo
        el sensor único centrado a `self.rp` por delante del eje
        (caso original, un solo LIDAR 360°)."""
        return self._constraint_de_rayo_en(d, angulo, self.rp, 0.0)

    @staticmethod
    def _constraint_de_rayo_en(d, angulo, rp_x, rp_y):
        """Restricción (A, B, C) genérica para un rayo con distancia `d`
        y ángulo `angulo`, medidos en el marco del SENSOR que lo emitió,
        cuando ese sensor está anclado en (rp_x, rp_y) respecto al
        origen del robot R (marco del robot, no del sensor).

        Generaliza el velocity damper de build_constraints/paper sec.
        5.1 al caso de un brazo de palanca 2D (RP_i vector) en vez del
        escalar `rp` (que solo cubre el caso RP = (rp, 0)).

        El punto del rayo en el marco del robot es:
            P = RP_i + d * (cos(angulo), sin(angulo))
        (aquí `angulo` ya viene expresado en el marco del ROBOT, es
        decir, incluye el yaw de montaje del sensor — ver
        `build_constraints_multi`).

        La restricción del velocity damper en el paper es
            (v·m + w·(k̂ × P))·n <= xi·ratio
        con m = n = dirección del rayo (cos, sin) y k̂×P = (-P_y, P_x)·n.
        Con P = RP_i + d·n:
            k̂×P · n = (-(RP_y + d·sin) , RP_x + d·cos) · (cos, sin)
                     = -RP_y·cos + RP_x·sin   (los términos en d se cancelan)
        o sea B solo depende de RP_i, no de d — igual que en el caso
        escalar donde B = rp·sin(angulo) (con RP_i=(rp,0): -0*cos+rp*sin).
        """
        A = math.cos(angulo)
        B = rp_x * math.sin(angulo) - rp_y * math.cos(angulo)
        return A, B

    def _constraint_de_rayo(self, d, angulo, rp_x=None, rp_y=None):
        """Restricción (A, B, C) del velocity damper para un rayo con
        distancia d y ángulo `angulo` en el marco del robot. Si no se
        pasa rp_x/rp_y usa el sensor único centrado (self.rp, 0) —
        caso original de compatibilidad."""
        if rp_x is None:
            rp_x, rp_y = self.rp, 0.0
        A, B = self._constraint_de_rayo_en(d, angulo, rp_x, rp_y)
        ratio = (d - self.d_seguro) / (self.d_influencia - self.d_seguro)
        C = self.xi * ratio
        return (A, B, C)

    # --------------------------------------------------
    # CONSTRUIR RESTRICCIONES (todos los rayos + límites)
    # --------------------------------------------------

    def build_constraints(self, ranges):

        n = len(ranges)

        constraints = []
        for i in self.sampled_indices(n):
            d = ranges[i]
            if d <= 0 or d > self.d_influencia:
                continue
            angulo = -math.pi + i * (2.0 * math.pi / n)
            constraints.append(self._constraint_de_rayo(d, angulo))

        # Límites de velocidad (|v| <= v_max, |w| <= w_max) — parte del
        # FVP igual que en el paper (Fig. 6b).
        constraints.append(( 1.0,  0.0, self.v_max))
        constraints.append((-1.0,  0.0, self.v_max))
        constraints.append(( 0.0,  1.0, self.w_max))
        constraints.append(( 0.0, -1.0, self.w_max))

        return constraints

    # --------------------------------------------------
    # RESOLVER QP (mínima distancia FVP <-> u_goal)
    # --------------------------------------------------

    def solve_qp(self, u_ref, constraints):
        v_ref, w_ref = u_ref
        v0 = float(np.clip(v_ref, -self.v_max, self.v_max))
        w0 = float(np.clip(w_ref, -self.w_max, self.w_max))

        if not constraints:
            return np.array([v0, w0])

        A = np.array([c[0] for c in constraints])
        B = np.array([c[1] for c in constraints])
        C = np.array([c[2] for c in constraints])

        def cost(u):
            v, w = u
            return 0.5 * ((v - v_ref)**2 + (w - w_ref)**2)

        def cost_gradient(u):
            v, w = u
            return np.array([v - v_ref, w - w_ref])

        def constraint_margin(u):
            v, w = u
            return C - A * v - B * w

        def constraint_gradient(_u):
            return np.column_stack([-A, -B])

        u_star = minimize(
            fun=cost,
            x0=np.array([0.0, 0.0]),
            method='SLSQP',
            jac=cost_gradient,
            constraints={
                'type': 'ineq',
                'fun':  constraint_margin,
                'jac':  constraint_gradient,
            },
            options={'ftol': 1e-9, 'maxiter': 100},
        )

        return u_star.x if u_star.success else np.array([0.0, 0.0])

    # --------------------------------------------------
    # CALCULAR POLÍGONO (vértices del FVP)
    # --------------------------------------------------

    def compute_polygon(self, constraints):
        """FVP por recorte sucesivo de semiplanos (Sutherland-Hodgman)
        partiendo de la caja de límites — los vértices quedan ordenados
        en sentido antihorario (CCW)."""
        vertices = [
            (-self.v_max, -self.w_max),
            ( self.v_max, -self.w_max),
            ( self.v_max,  self.w_max),
            (-self.v_max,  self.w_max),
        ]

        for A, B, C in constraints:
            vertices = self._clip_vertices_by_halfplane(vertices, A, B, C)
            if not vertices:
                return np.empty((0, 2))

        if len(vertices) < 3:
            return np.empty((0, 2))

        return np.array(vertices)

    @staticmethod
    def _clip_vertices_by_halfplane(vertices, A, B, C, tol=1e-9):
        clipped = []
        n = len(vertices)
        for i in range(n):
            curr = vertices[i]
            prev = vertices[i - 1]

            curr_in = A * curr[0] + B * curr[1] <= C + tol
            prev_in = A * prev[0] + B * prev[1] <= C + tol

            if curr_in:
                if not prev_in:
                    clipped.append(PVAv2._interseccion(prev, curr, A, B, C))
                clipped.append(curr)
            elif prev_in:
                clipped.append(PVAv2._interseccion(prev, curr, A, B, C))

        return clipped

    @staticmethod
    def _interseccion(p1, p2, A, B, C):
        v1, w1 = p1
        v2, w2 = p2
        d1 = A * v1 + B * w1 - C
        d2 = A * v2 + B * w2 - C
        t = d1 / (d1 - d2)
        return (v1 + t * (v2 - v1), w1 + t * (w2 - w1))

    # --------------------------------------------------
    # APLICAR
    # --------------------------------------------------

    def apply(self, u_ref, ranges):
        constraints = self.build_constraints(ranges)
        vertices    = self.compute_polygon(constraints)
        u_star      = self.solve_qp(u_ref, constraints)
        return u_star, constraints, vertices

    # --------------------------------------------------
    # MULTI-SENSOR (N LiDARs con pose propia, p. ej. 4x180° en los
    # laterales del chassis en vez de 1x360° centrado).
    #
    # Cada sensor i tiene su marco propio, anclado en RP_i=(rp_x_i,
    # rp_y_i) respecto al origen del robot y rotado `yaw_i` respecto
    # al eje x del robot. Un rayo del sensor i con ángulo local
    # `angulo_local` (tal como viene en el LaserScan de ESE sensor)
    # corresponde, en el marco del robot, a:
    #
    #     angulo_robot = angulo_local + yaw_i
    #
    # y su restricción usa el B genérico (rp_x_i, rp_y_i) en vez del
    # escalar `self.rp`. TODOS los rayos de TODOS los sensores actúan
    # sobre el MISMO espacio de velocidades (v, w) — se combinan en
    # una única lista de restricciones (unión simple), igual que si
    # fueran obstáculos distintos vistos por un solo sensor virtual.
    # --------------------------------------------------

    def build_constraints_multi(self, sensores):
        """sensores: lista de (ranges_i, rp_x_i, rp_y_i, yaw_i).
        ranges_i es la lista de distancias del LaserScan de ese
        sensor, en su propio marco (ángulo 0 = adelante del sensor)."""
        constraints = []
        for ranges, rp_x, rp_y, yaw in sensores:
            n = len(ranges)
            if n == 0:
                continue
            for i in self.sampled_indices(n):
                d = ranges[i]
                if d <= 0 or d > self.d_influencia:
                    continue
                angulo_local = -math.pi + i * (2.0 * math.pi / n)
                angulo_robot = angulo_local + yaw
                constraints.append(
                    self._constraint_de_rayo(d, angulo_robot, rp_x, rp_y))

        constraints.append(( 1.0,  0.0, self.v_max))
        constraints.append((-1.0,  0.0, self.v_max))
        constraints.append(( 0.0,  1.0, self.w_max))
        constraints.append(( 0.0, -1.0, self.w_max))
        return constraints

    def sampled_rays_multi(self, sensores):
        """(distancias, angulos) — SIN filtrar por d_influencia, en el
        marco del ROBOT — de todos los sensores combinados, para el
        radar del plotter. Mismo espíritu que sampled_rays()."""
        distancias, angulos = [], []
        for ranges, _rp_x, _rp_y, yaw in sensores:
            n = len(ranges)
            if n == 0:
                continue
            for i in self.sampled_indices(n):
                distancias.append(ranges[i])
                angulo_local = -math.pi + i * (2.0 * math.pi / n)
                angulos.append(angulo_local + yaw)
        return distancias, angulos

    def apply_multi(self, u_ref, sensores):
        """Igual que apply(), pero combinando las restricciones de
        varios sensores con pose propia (ver build_constraints_multi)."""
        constraints = self.build_constraints_multi(sensores)
        vertices    = self.compute_polygon(constraints)
        u_star      = self.solve_qp(u_ref, constraints)
        return u_star, constraints, vertices
