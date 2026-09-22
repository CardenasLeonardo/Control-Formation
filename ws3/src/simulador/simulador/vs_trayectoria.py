import math


class TrayectoriaVS:
    """
    Trayectoria paramétrica del centroide de la estructura virtual.
    Curva Catmull-Rom que pasa exactamente por los waypoints dados.
    Velocidad constante a lo largo del arco (parametrización por longitud de arco).
    El punto inicial es SIEMPRE waypoints[0] (posición y heading calculados
    de la tangente real de la curva ahí) — coincide con la pose inicial de
    los robots (mismo origen y orientación que consenso_lider/consenso_formacion).

    Modo bucle (en_bucle=True): el TRAMO DE ARRANQUE [0, wp_arranque] se
    recorre una sola vez, como curva abierta normal (phantom points por
    reflexión en el extremo inicial). Al llegar a waypoints[wp_arranque] se
    entra a un ANILLO CÍCLICO que cubre [wp_arranque, n-1] y vuelve a cerrar
    en waypoints[wp_arranque] — los puntos de control ahí se toman módulo el
    tamaño del anillo, así que el cierre de cada vuelta es continuo: no hay
    salto de posición, ni tirón de velocidad o heading. El generador de
    trayectoria (spline) hace su trabajo tanto en el arranque como en cada
    cierre de vuelta.

    Sin bucle (en_bucle=False): curva abierta de siempre, con phantom
    points por reflexión en ambos extremos; al llegar al final se marca
    'done' y se detiene.
    """

    def __init__(self, waypoints, v_max=0.25, en_bucle=False, wp_arranque=0):
        # waypoints: lista de (x, y), mínimo 2 puntos.
        self._pts      = [tuple(p) for p in waypoints]
        self.v_max     = v_max
        self.en_bucle   = en_bucle
        self.wp_arranque = max(0, min(wp_arranque, len(self._pts) - 1))
        self._n_pts = len(self._pts)

        # u global: [0, wp_arranque] es el tramo de arranque (recorrido una
        # sola vez); a partir de wp_arranque, cada +1 es un segmento del
        # anillo cíclico. u = wp_arranque + k*_anillo_span es el cierre de
        # la vuelta k-ésima.
        self._anillo_span = float(self._n_pts - self.wp_arranque)
        self._u    = 0.0
        self.done  = False
        self.vuelta_completada = False   # True durante un tick tras cerrar vuelta

        pos, tang  = self._eval(0.0)
        self.x     = pos[0]
        self.y     = pos[1]
        self.theta = math.atan2(tang[1], tang[0]) if math.hypot(*tang) > 1e-6 else 0.0

    # ------------------------------------------------------------------
    # Puntos de control (Catmull-Rom)
    # ------------------------------------------------------------------

    def _punto_anillo(self, i):
        """Punto i-ésimo dentro del anillo cíclico [wp_arranque, n-1],
        envolviendo cualquier índice (incluso negativo) módulo su tamaño."""
        lo   = self.wp_arranque
        span = self._n_pts - lo
        j = lo + (i - lo) % span
        return self._pts[j]

    def _punto(self, i, en_anillo):
        """Punto i-ésimo de la lista. 'en_anillo' indica si el segmento que
        se está evaluando ya pertenece al anillo cíclico (True) o todavía
        al tramo de arranque abierto (False) — solo importa en_bucle."""
        n  = self._n_pts
        lo = self.wp_arranque
        if self.en_bucle and en_anillo:
            return self._punto_anillo(i)

        # --- Tramo de arranque en modo bucle: C1 con el anillo ---
        # El último segmento del arranque (seg = lo-1, tramo
        # wps[lo-1] -> wps[lo]) debe LLEGAR a wps[lo] con la MISMA tangente
        # con que el anillo SALE de wps[lo]; si no, la orientación del
        # centroide da un salto de golpe la primera vez que cruza esa
        # costura. La tangente de Catmull-Rom en wps[lo] depende solo del
        # punto "después" de wps[lo]. Para el arranque ese punto es
        # wps[lo+1]; se sustituye por el valor que iguala ambas tangentes:
        #   p3 = wps[lo-1] + wps[lo+1] - wps[n-1]
        # (wps[n-1] es el punto que precede a wps[lo] dentro del anillo).
        if self.en_bucle and i == lo + 1 and lo >= 1:
            a = self._pts[lo - 1]
            b = self._pts[lo + 1] if lo + 1 < n else self._punto_anillo(lo + 1)
            c = self._pts[n - 1]
            return (a[0] + b[0] - c[0], a[1] + b[1] - c[1])

        # Reflexión en los extremos, como una curva abierta clásica.
        if i < 0:
            p1, p2 = self._pts[0], self._pts[1]
            return (2*p1[0] - p2[0], 2*p1[1] - p2[1])
        if i >= n:
            if self.en_bucle:
                # El extremo derecho del tramo de arranque se conecta con
                # el anillo, no se refleja.
                return self._punto_anillo(i)
            p1, p2 = self._pts[n-2], self._pts[n-1]
            return (2*p2[0] - p1[0], 2*p2[1] - p1[1])
        return self._pts[i]

    def _control_points(self, seg, en_anillo):
        # seg indexa el tramo [_punto(seg), _punto(seg+1)].
        return (self._punto(seg - 1, en_anillo), self._punto(seg, en_anillo),
                self._punto(seg + 1, en_anillo), self._punto(seg + 2, en_anillo))

    def _catmull_rom(self, p0, p1, p2, p3, t):
        t2, t3 = t*t, t*t*t

        x = 0.5 * (2*p1[0]
                   + (-p0[0] + p2[0]) * t
                   + (2*p0[0] - 5*p1[0] + 4*p2[0] - p3[0]) * t2
                   + (-p0[0] + 3*p1[0] - 3*p2[0] + p3[0]) * t3)
        y = 0.5 * (2*p1[1]
                   + (-p0[1] + p2[1]) * t
                   + (2*p0[1] - 5*p1[1] + 4*p2[1] - p3[1]) * t2
                   + (-p0[1] + 3*p1[1] - 3*p2[1] + p3[1]) * t3)

        # Tangente (derivada respecto a t) → da el heading
        dx = 0.5 * ((-p0[0] + p2[0])
                    + 2*(2*p0[0] - 5*p1[0] + 4*p2[0] - p3[0]) * t
                    + 3*(-p0[0] + 3*p1[0] - 3*p2[0] + p3[0]) * t2)
        dy = 0.5 * ((-p0[1] + p2[1])
                    + 2*(2*p0[1] - 5*p1[1] + 4*p2[1] - p3[1]) * t
                    + 3*(-p0[1] + 3*p1[1] - 3*p2[1] + p3[1]) * t2)

        return (x, y), (dx, dy)

    def _eval(self, u):
        if self.en_bucle and u >= self.wp_arranque:
            # Dentro del anillo cíclico: u_anillo mide desde wp_arranque,
            # envuelto al tamaño del anillo.
            u_anillo = (u - self.wp_arranque) % self._anillo_span
            seg = self.wp_arranque + int(u_anillo)
            t   = u_anillo - int(u_anillo)
            return self._catmull_rom(*self._control_points(seg, en_anillo=True), t)
        # Tramo de arranque (o sin bucle en absoluto): curva abierta normal.
        n   = self._n_pts
        u   = max(0.0, min(u, float(n - 1) - 1e-9))
        seg = min(int(u), n - 2)
        t   = u - seg
        return self._catmull_rom(*self._control_points(seg, en_anillo=False), t)

    # ------------------------------------------------------------------
    # Avance
    # ------------------------------------------------------------------

    def step(self, dt):
        self.vuelta_completada = False
        if self.done:
            return

        _, tang = self._eval(self._u)
        speed   = math.hypot(tang[0], tang[1])
        # Parametrización por longitud de arco: du = v * dt / |tangente|
        du = (self.v_max * dt / speed) if speed > 1e-6 else (self.v_max * dt)

        self._u += du

        if self.en_bucle:
            # Una vez dentro del anillo (u >= wp_arranque), cada vez que se
            # completa una vuelta entera se marca el evento y se recorta u
            # de vuelta al rango [wp_arranque, wp_arranque + span) — sin
            # saltar posición: _eval ya envuelve u_anillo cíclicamente, así
            # que el valor recortado da el mismo punto en la curva.
            if self._u >= self.wp_arranque + self._anillo_span:
                self.vuelta_completada = True
                self._u -= self._anillo_span
        else:
            n = self._n_pts
            if self._u >= n - 1.0:
                self.vuelta_completada = True
                self._u = float(n - 1)
                self.done = True

        pos, tang = self._eval(self._u)
        self.x = pos[0]
        self.y = pos[1]
        if math.hypot(tang[0], tang[1]) > 1e-6:
            self.theta = math.atan2(tang[1], tang[0])

    @property
    def n_waypoints(self):
        return self._n_pts
