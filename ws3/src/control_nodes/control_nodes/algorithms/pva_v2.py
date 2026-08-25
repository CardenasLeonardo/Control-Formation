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
        return d, angulo, self._constraint_de_rayo(d, angulo)

    def _constraint_de_rayo(self, d, angulo):
        """Restricción (A, B, C) del velocity damper para un rayo con
        distancia d y ángulo `angulo` en el marco del robot."""
        A = math.cos(angulo)
        B = self.rp * math.sin(angulo)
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
