"""Centroide de la Estructura Virtual controlado por mando (T-272, T-277).

Implementa la misma interfaz mínima que TrayectoriaVS (x, y, theta, done,
vuelta_completada, n_waypoints, step(dt)) para que vs_node.py pueda elegir
entre ambas sin cambiar el resto de su lógica (spawns, publicación en
/estructura_virtual, movimiento de esferas).

En vez de evaluar una spline, step(dt) integra el modelo de uniciclo con
v y w fijadas desde fuera (ver CentroideJoystick.actualizar_mando), que el
nodo llama al recibir un mensaje en /joy. 'done' nunca se activa: el modo
joystick no tiene meta, se mueve mientras Leona use el mando.

T-277: todo el movimiento (avance y giro) se maneja con el stick IZQUIERDO
(eje_avance=1 -> ly, eje_giro=0 -> lx, según el launch). Los gatillos
grandes LT/RT (ejes 4 y 5 de /joy, analógicos en [0,1]) actúan como un
acelerador: escalan gradualmente el tope de velocidad que usa el stick
izquierdo (v_max_efectivo), entre v_max_base y v_max_tope, con una rampa en
segundos. Si no se presiona ningún gatillo, v_max_efectivo se queda donde
esté (no regresa solo).
"""
import math

from simulador.esfera_joystick_node import aplicar_zona_muerta, integrar_uniciclo


class CentroideJoystick:
    def __init__(self, x0=0.0, y0=0.0, theta0=0.0, v_max=0.4, w_max=0.3,
                 zona_muerta=0.12, eje_avance=1, eje_giro=3,
                 invertir_avance=False, invertir_giro=True, timeout=0.5,
                 eje_lt=4, eje_rt=5,
                 v_max_base=None, v_max_tope=None, rampa_v_max=2.5):
        self.x = float(x0)
        self.y = float(y0)
        self.theta = float(theta0)
        self.done = False                 # el modo joystick no tiene meta
        self.vuelta_completada = False     # idem; se deja en False siempre
        self.n_waypoints = 0               # solo informativo (usado en el log)

        self.w_max = w_max
        self.zm = zona_muerta
        self.eje_avance = eje_avance
        self.eje_giro = eje_giro
        self.sa = -1.0 if invertir_avance else 1.0
        self.sg = -1.0 if invertir_giro else 1.0
        self.timeout = timeout

        # --- Acelerador por gatillos (T-277) ---
        # v_max_base: tope de velocidad en reposo (sin tocar gatillos), por
        # defecto la mitad de v_max (el v_max "nominal" de T-272).
        # v_max_tope: tope máximo alcanzable con RT a fondo; por defecto el
        # v_max de T-272, para no cambiar el límite superior ya validado.
        # rampa_v_max: segundos para ir de v_max_base a v_max_tope con el
        # gatillo a fondo (y viceversa); 2.5 s es un acelerador progresivo
        # pero que no tarda una eternidad en notarse.
        self.v_max_base = float(v_max_base) if v_max_base is not None else v_max / 2.0
        self.v_max_tope = float(v_max_tope) if v_max_tope is not None else float(v_max)
        self.rampa_v_max = float(rampa_v_max)
        self.eje_lt = eje_lt
        self.eje_rt = eje_rt
        self.v_max_efectivo = self.v_max_base   # arranca en el valor base

        self.v = 0.0
        self.w = 0.0
        self._t_ultimo_joy = None   # instante (rclpy.time.Time) del último /joy
        self._lt = 0.0
        self._rt = 0.0

    def actualizar_mando(self, msg, ahora):
        """Llamado desde la suscripción a /joy. 'ahora' es self.get_clock().now()."""
        self._t_ultimo_joy = ahora
        axes = msg.axes
        a_av = axes[self.eje_avance] if len(axes) > self.eje_avance else 0.0
        a_gi = axes[self.eje_giro] if len(axes) > self.eje_giro else 0.0
        self._lt = axes[self.eje_lt] if len(axes) > self.eje_lt else 0.0
        self._rt = axes[self.eje_rt] if len(axes) > self.eje_rt else 0.0
        self._av_bruto = self.sa * aplicar_zona_muerta(a_av, self.zm)
        self.w = self.sg * aplicar_zona_muerta(a_gi, self.zm) * self.w_max
        self.v = self._av_bruto * self.v_max_efectivo

    def _actualizar_v_max_efectivo(self, dt):
        """Rampa de v_max_efectivo según los gatillos vigentes. Si ninguno
        está presionado (por encima de una zona muerta pequeña, para evitar
        deriva por ruido de reposo del gatillo), no cambia."""
        zm_gatillo = 0.05
        rt = self._rt if self._rt > zm_gatillo else 0.0
        lt = self._lt if self._lt > zm_gatillo else 0.0
        if rt <= 0.0 and lt <= 0.0:
            return
        if self.rampa_v_max <= 0.0:
            # Rampa instantánea (parámetro puesto a 0): salta al tope/base
            # proporcional al gatillo, sin interpolar en el tiempo.
            if rt > lt:
                self.v_max_efectivo = self.v_max_base + rt * (self.v_max_tope - self.v_max_base)
            else:
                self.v_max_efectivo = self.v_max_base + (1.0 - lt) * (self.v_max_tope - self.v_max_base)
            return
        tasa = (self.v_max_tope - self.v_max_base) / self.rampa_v_max  # unidades/s a fondo
        delta = (rt - lt) * tasa * dt
        self.v_max_efectivo = max(self.v_max_base,
                                  min(self.v_max_tope, self.v_max_efectivo + delta))

    def _mando_vigente(self, ahora):
        if self._t_ultimo_joy is None:
            return False
        dt = (ahora - self._t_ultimo_joy).nanoseconds / 1e9
        return dt <= self.timeout

    def step(self, dt, ahora=None):
        """Integra un paso. 'ahora' se pasa desde vs_node (reloj del nodo)
        para decidir si el mando sigue vigente; si no se da, se asume vigente
        (solo relevante para pruebas sin ROS)."""
        if ahora is not None and not self._mando_vigente(ahora):
            self.v = 0.0
            self.w = 0.0
        else:
            self._actualizar_v_max_efectivo(dt)
            # Re-escala v con el v_max_efectivo recién actualizado (el stick
            # sigue siendo proporcional dentro del tope vigente en cada tick).
            self.v = getattr(self, '_av_bruto', 0.0) * self.v_max_efectivo
        self.x, self.y, self.theta = integrar_uniciclo(
            self.x, self.y, self.theta, self.v, self.w, dt)
