import math
import numpy as np
from scipy.optimize import minimize

# DEBUG: logging del caso "d < d_seguro" (el robot ya invadió la zona
# de seguridad — la restricción de ese rayo se vuelve más estricta que
# quedarse quieto, C<0) y de QP/polígono infactibles resultantes.
import logging
_logger = logging.getLogger('pva_debug')
if not _logger.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter('%(message)s'))
    _logger.addHandler(_handler)
    _logger.setLevel(logging.WARNING)
    _logger.propagate = False


class PVA:
  
    def __init__(self,
                 d_seguro=0.3,
                 d_influencia=1.0,
                 xi=1.0,
                 rp=0.25,
                 v_max=0.5,
                 w_max=0.5,
                 n_rayos_usados=None):

        self.d_seguro      = d_seguro
        self.d_influencia = d_influencia
        self.xi          = xi
        self.rp          = rp
        self.v_max       = v_max
        self.w_max       = w_max
        self.n_rayos_usados = n_rayos_usados

    # --------------------------------------------------
    # ÍNDICES SUBMUESTREADOS (mismo criterio para constraints y radar)
    # --------------------------------------------------

    def sampled_indices(self, n):
        if self.n_rayos_usados is None or self.n_rayos_usados >= n:
            return range(n)
        step = n // self.n_rayos_usados
        return range(0, n, step)

    def sampled_rays(self, ranges):
        """Distancia y ángulo de cada rayo submuestreado (mismos índices
        que build_constraints), SIN filtrar por d_influencia — para el
        radar del plotter, que quiere ver todos los rayos, recortados
        visualmente, no descartados."""
        n = len(ranges)
        distancias, angulos = [], []
        for i in self.sampled_indices(n):
            distancias.append(ranges[i])
            angulos.append(-math.pi + i * (2.0 * math.pi / n))
        return distancias, angulos

    # --------------------------------------------------
    # CONSTRUIR RESTRICCIONES
    # --------------------------------------------------

    def build_constraints(self, ranges):

        n = len(ranges)
        idxs = self.sampled_indices(n)

        constraints = []
        for i in idxs:
            d = ranges[i]
            if d <= 0 or d > self.d_influencia:
                continue

            angle = -math.pi + i * (2.0 * math.pi / n)
            A = math.cos(angle)
            B = self.rp * math.sin(angle)
            ratio = (d - self.d_seguro) / (self.d_influencia - self.d_seguro)
            C = self.xi * ratio

            if d < self.d_seguro:
                # C < 0: la restricción ya es más estricta que
                # "quedarse quieto" (u=(0,0) no la cumple) — el robot
                # invadió la zona de seguridad en este rayo.
                _logger.warning(
                    f"[PVA] d={d:.3f} < d_seguro={self.d_seguro:.3f} "
                    f"en rayo i={i} (angle={math.degrees(angle):.1f}°) "
                    f"-> C={C:.4f} (restricción negativa)"
                )

            constraints.append((A, B, C))

        constraints.append(( 1.0,  0.0, self.v_max))
        constraints.append((-1.0,  0.0, self.v_max))
        constraints.append(( 0.0,  1.0, self.w_max))
        constraints.append(( 0.0, -1.0, self.w_max))

        return constraints

    # --------------------------------------------------
    # RESOLVER QP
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
            x0=np.array([v0, w0]),
            method='SLSQP',
            jac=cost_gradient,
            constraints={
                'type': 'ineq',
                'fun':  constraint_margin,
                'jac':  constraint_gradient,
            },
            options={'ftol': 1e-9, 'maxiter': 100},
        )

        if not u_star.success:
            _logger.warning(
                f"[PVA] QP infactible (SLSQP no convergió): {u_star.message} "
                f"— cayendo a u=(0,0). u_ref={u_ref}, n_constraints={len(constraints)}"
            )
            return np.array([0.0, 0.0])

        return u_star.x

    # --------------------------------------------------
    # CALCULAR POLÍGONO (vértices del FVP)
    # --------------------------------------------------

    def compute_polygon(self, constraints):

        vertices = [
            (-self.v_max, -self.w_max),
            ( self.v_max, -self.w_max),
            ( self.v_max,  self.w_max),
            (-self.v_max,  self.w_max),
        ]

        for A, B, C in constraints:
            vertices = self._clip_vertices_by_halfplane(vertices, A, B, C)
            if not vertices:
                _logger.warning(
                    f"[PVA] Polígono VACÍO tras recortar por (A={A:.3f}, "
                    f"B={B:.3f}, C={C:.4f}) — región admisible infactible "
                    f"con {len(constraints)} restricciones."
                )
                return np.empty((0, 2))

        if len(vertices) < 3:
            _logger.warning(
                f"[PVA] Polígono degenerado ({len(vertices)} vértices, "
                f"se necesitan ≥3) con {len(constraints)} restricciones."
            )
            return np.empty((0, 2))

        return np.array(vertices)

    @staticmethod
    def _clip_vertices_by_halfplane(vertices, A, B, C, tol=1e-9):
        """Recorta la lista de vértices (en orden) para quedarse solo con
        la parte que cumple A*v + B*w <= C, insertando un vértice nuevo
        en cada arista que cruza la recta de la restricción."""
        clipped_vertices = []
        n = len(vertices)
        for i in range(n):
            curr_vertex = vertices[i]
            prev_vertex = vertices[i - 1]

            curr_inside = A * curr_vertex[0] + B * curr_vertex[1] <= C + tol
            prev_inside = A * prev_vertex[0] + B * prev_vertex[1] <= C + tol

            if curr_inside:
                if not prev_inside:
                    clipped_vertices.append(
                        PVA._intersection_vertex(prev_vertex, curr_vertex, A, B, C)
                    )
                clipped_vertices.append(curr_vertex)
            elif prev_inside:
                clipped_vertices.append(
                    PVA._intersection_vertex(prev_vertex, curr_vertex, A, B, C)
                )

        return clipped_vertices

    @staticmethod
    def _intersection_vertex(p1, p2, A, B, C):
        """Vértice donde el segmento p1->p2 cruza la recta A*v + B*w = C."""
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
        u_star = self.solve_qp(u_ref, constraints)
        return u_star, constraints, vertices
