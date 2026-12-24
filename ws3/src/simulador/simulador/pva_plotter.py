import os
import math
import shutil
import signal
import threading
import time
import rclpy
from rclpy.node import Node

import numpy as np

# Ventana en vivo: forzar un backend interactivo ANTES de importar pyplot.
# ros2 launch a veces arranca los nodos sin DISPLAY heredado — si lo hay en
# el entorno del launch, se reinyecta; si de verdad no hay display (SSH sin
# X), cae a Agg y solo se guarda el GIF, sin romper.
import matplotlib
if not os.environ.get('DISPLAY') and os.path.exists('/tmp/.X11-unix/X0'):
    os.environ['DISPLAY'] = ':0'
if os.environ.get('DISPLAY'):
    for _bk in ('TkAgg', 'Qt5Agg', 'GTK3Agg'):
        try:
            matplotlib.use(_bk, force=True)
            break
        except Exception:
            continue
import matplotlib.pyplot as plt
import imageio.v2 as imageio
from std_msgs.msg import Bool

from multi_robot_interfaces.msg import PVAConstraints


class PVAPlotter(Node):

    def __init__(self):

        super().__init__('pva_plotter')

        # ---------------------------------------------
        # Parámetros de límites de velocidad
        # ---------------------------------------------
        self.declare_parameter('vmax', 1.0)
        self.declare_parameter('wmax', 1.0)

        self.vmax = float(self.get_parameter('vmax').value)
        self.wmax = float(self.get_parameter('wmax').value)

        # Cuántos ángulos de rayo dibujar como referencia fija (líneas
        # punteadas desde el origen) — mismo n_rayos_usados del PVA, o
        # 360 si no se especifica (0 = "todos" en el nodo de control).
        self.declare_parameter('n_rayos_usados', 0)
        n_rayos_ref = int(self.get_parameter('n_rayos_usados').value)
        self.n_rayos_ref = n_rayos_ref if n_rayos_ref > 0 else 360

        # Ángulos fijos, misma fórmula que build_constraints en pva.py
        # (n=360 supuesto para el LIDAR real; angle = -pi + i*(2pi/n),
        # tomando 1 de cada step índices según n_rayos_ref).
        n_total = 360
        step = max(1, n_total // self.n_rayos_ref)
        self._ray_angles = [
            -math.pi + i * (2.0 * math.pi / n_total)
            for i in range(0, n_total, step)
        ]

        # ---------------------------------------------
        # Grabación de la evolución del polígono como GIF
        # (mismo patrón que gif_recorder.py, pero para la figura
        #  matplotlib en vez de la cámara de Gazebo)
        # ---------------------------------------------
        self.declare_parameter('grabar_gif',   False)
        self.declare_parameter('directorio_guardado',     '')
        self.declare_parameter('gif_name',     'pva_evolution.gif')
        self.declare_parameter('fps_grabacion',   5.0)
        self.declare_parameter('modo_parada',    'time')   # 'time' | 'goal'
        self.declare_parameter('topico_meta',   '')
        self.declare_parameter('retardo_parada',   1.5)
        self.declare_parameter('t_final',      60.0)
        self.declare_parameter('gif_max_frames', 150)
        self.declare_parameter('gif_width',      480)

        # Color por robot para el panel: lista "robot0:#RRGGBB,robot1:#..."
        # o "robot0:rojo,robot1:azul,..." con nombres de la paleta pastel.
        # El color pinta el FONDO del título de cada panel (el borde del
        # panel sigue indicando deadlock: naranja/verde).
        self.declare_parameter('colores_robots', '')

        self.grabar_gif    = bool(self.get_parameter('grabar_gif').value)
        self.gif_name       = str(self.get_parameter('gif_name').value)
        self.fps_grabacion     = float(self.get_parameter('fps_grabacion').value)
        self.modo_parada       = str(self.get_parameter('modo_parada').value)
        self.topico_meta       = str(self.get_parameter('topico_meta').value)
        self.retardo_parada       = float(self.get_parameter('retardo_parada').value)
        self.t_final           = float(self.get_parameter('t_final').value)
        self.gif_max_frames = int(self.get_parameter('gif_max_frames').value)
        self.gif_width        = int(self.get_parameter('gif_width').value)

        # Paleta pastel (misma que robot_core.xacro) + parseo de colores_robots.
        _PASTEL = {
            'rojo': '#f59e9e', 'azul': '#a1c2f2', 'naranja': '#fac68d',
            'morado': '#cba9eb', 'amarillo': '#faee9e', 'verde': '#a8e6b0',
            'gris': '#9e9e9e',
        }
        self.colores_robots = {}
        for par in str(self.get_parameter('colores_robots').value).split(','):
            par = par.strip()
            if ':' not in par:
                continue
            rid, col = par.split(':', 1)
            col = col.strip()
            self.colores_robots[rid.strip()] = _PASTEL.get(col, col)

        if self.grabar_gif:
            directorio_guardado = str(self.get_parameter('directorio_guardado').value) or 'figures_pva'
            # Subcarpeta propia para no chocar con los frames de gif_recorder
            # (misma convención de nombres 'frame-{n}.png' en el mismo directorio_guardado)
            self.gifs_dir   = os.path.join(directorio_guardado, 'pva_evolution', 'gifs')
            self.frames_dir = os.path.join(directorio_guardado, 'pva_evolution', 'frames')
            os.makedirs(self.gifs_dir, exist_ok=True)
            os.makedirs(self.frames_dir, exist_ok=True)

            self._rec_lock       = threading.Lock()
            self._frame_count    = 0
            self._finalized_rec  = False
            self._goal_seen_rec  = False
            self._min_period_rec = 1.0 / self.fps_grabacion
            self._last_capture   = -self._min_period_rec
            self._rec_start_time = time.time()

            if self.modo_parada == 'goal' and self.topico_meta:
                self.create_subscription(Bool, self.topico_meta, self._goal_reached_cb, 10)

            self.get_logger().info(
                f"PVA Plotter — grabando evolución en {self.frames_dir} "
                f"a {self.fps_grabacion} fps (modo_parada={self.modo_parada})"
            )

        # ---------------------------------------------
        # Subscriber
        # ---------------------------------------------
        self.sub = self.create_subscription(
            PVAConstraints,
            '/restricciones_pva',
            self.pva_callback,
            10
        )

        # ---------------------------------------------
        # Datos por robot
        # ---------------------------------------------
        self.data = {}

        # ---------------------------------------------
        # Ejes de visualización
        # ---------------------------------------------
        self.fig_main = None
        self.axes = {}

        # ---------------------------------------------
        # Carpeta de salida
        # ---------------------------------------------
        self.directorio_guardado = "figures_pva"
        os.makedirs(self.directorio_guardado, exist_ok=True)

        # ---------------------------------------------
        # Estilo tipo paper
        # ---------------------------------------------
        plt.rcParams.update({
            "font.family": "Times New Roman",
            "mathtext.fontset": "stix",
            "font.size": 11
        })

        plt.ion()

        # SIGUSR1 → guardar figuras sin detener el nodo
        signal.signal(signal.SIGUSR1, lambda sig, frame: self.save_figures())

        self.get_logger().info("PVA Plotter iniciado  |  kill -USR1 <pid> para guardar PDF")

    # --------------------------------------------------
    # CALLBACK
    # --------------------------------------------------

    def pva_callback(self, msg):

        robot = msg.id_robot

        self.data[robot] = {
            "a": np.array(msg.a, dtype=float),
            "b": np.array(msg.b, dtype=float),
            "c": np.array(msg.c, dtype=float),
            "v_meta": float(msg.v_meta),
            "w_meta": float(msg.w_meta),
            "v_estrella": float(msg.v_estrella),
            "w_estrella": float(msg.w_estrella),
            "en_deadlock":  bool(msg.en_deadlock),
            "dir_busqueda":   int(msg.dir_busqueda),
            "tiene_arista":     bool(msg.tiene_arista),
            "edge_sel":     (float(msg.arista_v_sel),   float(msg.arista_w_sel)),
            "edge_other":   (float(msg.arista_v_otro), float(msg.arista_w_otro)),
            "v_z":          float(msg.v_z),
            "v_z_anterior": float(msg.v_z_anterior),
            "restriccion_sel": (float(msg.restriccion_a), float(msg.restriccion_b), float(msg.restriccion_c)),
            "rayos_distancia": np.array(msg.rayos_distancia, dtype=float),
            "rayos_angulo":    np.array(msg.rayos_angulo, dtype=float),
            "d_seguro":        float(msg.d_seguro),
            "d_influencia":    float(msg.d_influencia),
        }

    # --------------------------------------------------
    # CONSTRUIR LAYOUT DINÁMICO
    # --------------------------------------------------

    # Radar comentado temporalmente: dibujar una línea por rayo con
    # ax.plot individual (decenas/cientos según n_rayos_usados) es caro
    # en matplotlib y estaba metiendo lag notable al refresco en vivo.
    # Poner en True para reactivarlo.
    _SHOW_RADAR = False

    # Panel de comparación: PVA "tradicional" (todas las restricciones
    # del LIDAR, SIN overlay de deadlock) a la izquierda, y el PVA con
    # deadlock (restricción rastreada en rojo + polígono acotado) a la
    # derecha — mismo tick, mismos datos, para ver en todo momento cómo
    # se vería el PVA puro junto al comportamiento real de deadlock.
    _SHOW_PVA_COMPARE = False

    # Líneas punteadas de referencia: una recta por cada ángulo de rayo
    # posible, saliendo del origen (la NORMAL de la restricción que ese
    # rayo generaría). Servían para ver de antemano dónde debería
    # aparecer cada restricción; con todos los rayos activos ensucian la
    # figura. Poner en True para reactivarlas.
    _SHOW_RAY_GUIDES = False

    def build_layout(self):

        n = len(self.data)

        # constrained_layout en vez de llamar tight_layout() en cada
        # frame: tight_layout() recalcula el layout COMPLETO de la figura
        # cada vez que se llama (caro), mientras que constrained_layout
        # lo resuelve una sola vez por cambios reales de tamaño/artistas,
        # mucho más barato en el bucle de refresco.
        self.pva_normal_axes = {}
        self.radar_axes = {}

        if self._SHOW_RADAR or self._SHOW_PVA_COMPARE:
            # 2 ejes por robot en la misma fila — una fila por robot.
            self.fig_main, axs = plt.subplots(
                n, 2, figsize=(13.0, 4.2*n), constrained_layout=True,
            )
            axs = np.atleast_2d(axs).reshape(n, 2)

            self.axes = {}

            for (ax_left, ax_right), robot in zip(axs, self.data.keys()):
                if self._SHOW_PVA_COMPARE:
                    # Izquierda: PVA tradicional (sin deadlock).
                    # Derecha: PVA con deadlock (el panel "principal").
                    self.pva_normal_axes[robot] = ax_left
                    self.axes[robot] = ax_right
                else:
                    self.axes[robot] = ax_left
                    self.radar_axes[robot] = ax_right
        else:
            cols = math.ceil(math.sqrt(n))
            rows = math.ceil(n / cols)
            self.fig_main, axs = plt.subplots(
                rows, cols, figsize=(6.5*cols, 4*rows), constrained_layout=True
            )
            axs = np.atleast_1d(axs).flatten()

            self.axes = {}

            for ax, robot in zip(axs, self.data.keys()):
                self.axes[robot] = ax

            for ax in axs[len(self.data):]:
                ax.axis("off")

        plt.show(block=False)

    # --------------------------------------------------
    # CALCULAR POLÍGONO FACTIBLE
    # --------------------------------------------------

    def compute_polygon(self, A, B, C):
        # Vectorizado con numpy en vez del doble bucle de Python: para n
        # restricciones son n(n-1)/2 pares de rectas — con n_rayos_usados
        # alto (72+box) esto son miles de intersecciones evaluadas en
        # Python puro cada frame, que es buena parte del costo de refresco
        # de la gráfica. Aquí se calculan TODAS las intersecciones y la
        # factibilidad de una sola vez con operaciones de arreglo.
        n = len(A)
        i, j = np.triu_indices(n, k=1)

        det = A[i] * B[j] - A[j] * B[i]
        valid = np.abs(det) > 1e-9
        i, j, det = i[valid], j[valid], det[valid]
        if len(det) == 0:
            return None

        v = (C[i] * B[j] - C[j] * B[i]) / det
        w = (A[i] * C[j] - A[j] * C[i]) / det

        # A @ v + B @ w <= C + tol para TODAS las restricciones, por cada
        # punto candidato (broadcasting: (n_constraints, n_puntos))
        feasible = np.all(
            A[:, None] * v[None, :] + B[:, None] * w[None, :] <= C[:, None] + 1e-7,
            axis=0,
        )
        v, w = v[feasible], w[feasible]

        if len(v) == 0:
            return None

        points = np.column_stack([v, w])
        points = np.unique(np.round(points, decimals=8), axis=0)

        if len(points) < 3:
            return None

        center = np.mean(points, axis=0)
        angles = np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0])
        order = np.argsort(angles)

        return points[order]

    # --------------------------------------------------
    # DIBUJAR UN ROBOT
    # --------------------------------------------------

    _DEADLOCK_COLOR = {True: "tab:orange", False: "tab:green"}
    _AXIS_LIM = 1.0   # mismo rango que set_xlim/set_ylim más abajo
    _RP = 0.25        # mismo rp hardcodeado al construir PVA en los nodos de control

    def draw_robot_pva(self, ax, robot, d, show_deadlock=True):
        """show_deadlock=False fuerza el panel "PVA tradicional": mismos
        datos del tick (todas las restricciones del LIDAR), pero sin el
        overlay de deadlock (restricción rastreada en rojo, vértice,
        etiqueta de dirección) — para comparar al lado del panel con
        deadlock."""

        ax.cla()

        en_deadlock  = d.get("en_deadlock", False) and show_deadlock
        border_color = self._DEADLOCK_COLOR[en_deadlock]

        title = f"PVA - {robot}" + ("" if show_deadlock else " (sin deadlock)")
        col = self.colores_robots.get(robot)
        if col:
            ax.set_title(title, fontweight="bold",
                         bbox=dict(facecolor=col, edgecolor="black",
                                   boxstyle="round,pad=0.3", linewidth=0.8))
        else:
            ax.set_title(title)
        ax.set_xlabel(r"Velocidad lineal $v$ (m/s)")
        ax.set_ylabel(r"Velocidad angular $\omega$ (rad/s)")
        ax.grid(True)

        # Contorno de los ejes: naranja si Deadlock detectó atasco,
        # verde si el robot se mueve con normalidad.
        for spine in ax.spines.values():
            spine.set_edgecolor(border_color)
            spine.set_linewidth(3.0)

        ax.axhline(0.0, linestyle="--", color="gray", linewidth=1.0)
        ax.axvline(0.0, linestyle="--", color="gray", linewidth=1.0)

        # Los límites de velocidad ya vienen incluidos en a/b/c (ver
        # control_nodes/algorithms/pva.py, build_constraints), no hace
        # falta agregarlos otra vez aquí.
        A = d["a"]
        B = d["b"]
        C = d["c"]

        restriccion_sel = d.get("restriccion_sel")

        # Líneas de referencia FIJAS, una por cada ángulo de rayo
        # posible (misma fórmula que build_constraints en pva.py:
        # A=cos(angle), B=rp*sin(angle) — dependen solo del índice del
        # rayo, nunca de si el LIDAR detectó algo ese tick). Se dibujan
        # SIEMPRE, no solo cuando hay una restricción real, para ver de
        # antemano dónde debería aparecer cada una — extendidas hasta
        # el borde del cuadro visible [-1,1]x[-1,1] (no hasta d_seguro
        # ni d_influencia).
        if self._SHOW_RAY_GUIDES:
            lim = self._AXIS_LIM
            for angle in self._ray_angles:
                dx = math.cos(angle)
                dy = self._RP * math.sin(angle)
                scale = max(abs(dx), abs(dy), 1e-12)
                t = lim / scale
                ax.plot(
                    [0.0, dx * t], [0.0, dy * t],
                    color="dimgray", linestyle=":", linewidth=1.4, alpha=0.8, zorder=0,
                )

        # Los 4 límites de velocidad (v_max/w_max) son CONSTANTES — se
        # dibujan SIEMPRE como el rectángulo fijo que son, en ambos
        # modos, como referencia visual estable.
        vmax, wmax = self.vmax, self.wmax
        ax.plot(
            [-vmax, vmax, vmax, -vmax, -vmax],
            [-wmax, -wmax, wmax, wmax, -wmax],
            color="black", linewidth=1.6, zorder=4,
            label="Límites de velocidad",
        )

        # El polígono completo (todas las restricciones del LIDAR) se
        # calcula y dibuja SIEMPRE, con el mismo estilo tanto en modo
        # normal como en deadlock — el único cambio en deadlock es
        # sobreimponer en rojo la arista rastreada y su vértice.
        polygon = self.compute_polygon(A, B, C)

        if polygon is not None:

            ax.fill(
                polygon[:,0],
                polygon[:,1],
                color="lightgreen",
                alpha=0.35,
                label="Región admisible"
            )

            ax.plot(
                np.append(polygon[:,0], polygon[0,0]),
                np.append(polygon[:,1], polygon[0,1]),
                color="black",
                linewidth=1.6,
            )

            ax.scatter(
                polygon[:,0],
                polygon[:,1],
                color="black",
                s=25,
                zorder=5,
                label="Vértices"
            )

        if en_deadlock and restriccion_sel is not None:
            # Restricción rastreada, en ROJO, recortada al rectángulo de
            # límites: los 2 extremos son la intersección de la recta
            # A_sel*v + B_sel*w = C_sel con cada lado del rectángulo,
            # filtrados a los que caen DENTRO del rango del otro eje —
            # no un subconjunto de compute_polygon (ese va ordenado
            # angularmente alrededor del centroide del polígono, no por
            # posición sobre la recta, y tomar sus dos primeros puntos
            # podía dar cualquier par, no los extremos reales).
            A_sel, B_sel, C_sel = restriccion_sel
            pts = []
            if abs(B_sel) > 1e-9:
                for v in (-vmax, vmax):
                    w = (C_sel - A_sel * v) / B_sel
                    if -wmax - 1e-9 <= w <= wmax + 1e-9:
                        pts.append((v, w))
            if abs(A_sel) > 1e-9:
                for w in (-wmax, wmax):
                    v = (C_sel - B_sel * w) / A_sel
                    if -vmax - 1e-9 <= v <= vmax + 1e-9:
                        pts.append((v, w))

            if len(pts) >= 2:
                pts = np.unique(np.round(np.array(pts), decimals=8), axis=0)
            if len(pts) >= 2:
                # Los dos más separados (pueden repetirse esquinas).
                i, j = np.triu_indices(len(pts), k=1)
                dist2 = (pts[i,0]-pts[j,0])**2 + (pts[i,1]-pts[j,1])**2
                k = np.argmax(dist2)
                p0, p1 = pts[i[k]], pts[j[k]]
                ax.plot(
                    [p0[0], p1[0]], [p0[1], p1[1]],
                    color="red", linewidth=2.2, zorder=6,
                    label="Restricción activa",
                )

        # Vértice elegido por Deadlock sobre la arista rastreada (ya
        # dibujada en rojo, arriba): solo se marca cuando hay atasco Y
        # la arista quedó bien definida. Vértice elegido en rojo claro,
        # el otro extremo en rojo fuerte, y la dirección de bordeo
        # (sR/sL) como texto.
        if en_deadlock and d.get("tiene_arista", False):
            v_sel,   w_sel   = d["edge_sel"]
            v_other, w_other = d["edge_other"]

            ax.scatter(
                [v_other], [w_other],
                color="darkred", s=90, zorder=7,
                label="Vértice de la arista (otro)",
            )
            ax.scatter(
                [v_sel], [w_sel],
                color="limegreen", edgecolor="darkgreen", linewidth=1.2,
                s=90, zorder=8,
                label="Vértice de la arista (seleccionado)",
            )

            direction_label = "sR" if d.get("dir_busqueda", 1) == 1 else "sL"
            ax.text(
                1.04, 0.98, f"dir = {direction_label}",
                transform=ax.transAxes, ha="left", va="top",
                fontsize=10, fontweight="bold", color="white",
                bbox=dict(facecolor="red", edgecolor="none",
                          boxstyle="round,pad=0.3", alpha=0.9),
                zorder=10,
                clip_on=False,
            )

        # V(z) actual y V(z) capturado al entrar en deadlock.
        v_z          = d.get("v_z", 0.0)
        v_z_anterior = d.get("v_z_anterior", 0.0)
        ax.text(
            1.04, 0.86,
            f"$V(z)$ = {v_z:.4f}\n$V(z)_{{prev}}$ = {v_z_anterior:.4f}",
            transform=ax.transAxes, ha="left", va="top",
            fontsize=9, color="black",
            bbox=dict(facecolor="white", edgecolor="gray",
                      boxstyle="round,pad=0.3", alpha=0.85),
            zorder=10,
            clip_on=False,
        )

        ax.plot(
            d["v_meta"],
            d["w_meta"],
            marker='o',
            linestyle='None',
            markersize=8,
            color='tab:blue',
            label=r"$u_{ref}$"
        )

        ax.plot(
            d["v_estrella"],
            d["w_estrella"],
            marker='o',
            linestyle='None',
            markersize=8,
            color='tab:red',
            label=r"$u^{*}$"
        )

        # Círculo punteado centrado en u_ref con radio = distancia a u*
        radius = math.sqrt((d["v_estrella"] - d["v_meta"])**2 +
                           (d["w_estrella"] - d["w_meta"])**2)
        if radius > 1e-6:
            theta_c = np.linspace(0, 2 * np.pi, 200)
            ax.plot(
                d["v_meta"] + radius * np.cos(theta_c),
                d["w_meta"] + radius * np.sin(theta_c),
                linestyle='--',
                linewidth=1.0,
                color='gray',
                alpha=0.7,
            )

        ax.set_xlim(-1.0, 1.0)
        ax.set_ylim(-1.0, 1.0)
        ax.set_aspect('equal', adjustable='box')

        ax.legend(
            loc="upper left", bbox_to_anchor=(1.04, 0.65),
            fontsize=8, framealpha=0.9,
        )

    # --------------------------------------------------
    # DIBUJAR RADAR DEL LIDAR (espacio real, no el de velocidades)
    # --------------------------------------------------

    def draw_radar(self, ax, robot, d):

        ax.cla()

        en_deadlock  = d.get("en_deadlock", False)
        border_color = self._DEADLOCK_COLOR[en_deadlock]

        col = self.colores_robots.get(robot)
        if col:
            ax.set_title(f"LIDAR - {robot}", fontweight="bold",
                         bbox=dict(facecolor=col, edgecolor="black",
                                   boxstyle="round,pad=0.3", linewidth=0.8))
        else:
            ax.set_title(f"LIDAR - {robot}")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.grid(True)

        for spine in ax.spines.values():
            spine.set_edgecolor(border_color)
            spine.set_linewidth(3.0)

        ax.axhline(0.0, linestyle="--", color="gray", linewidth=1.0)
        ax.axvline(0.0, linestyle="--", color="gray", linewidth=1.0)

        d_seguro     = d.get("d_seguro", 0.0)
        d_influencia = d.get("d_influencia", 1.0)
        rayos_d = d.get("rayos_distancia", np.empty(0))
        rayos_a = d.get("rayos_angulo", np.empty(0))

        # Círculos de referencia: zona de seguridad (rojo) y zona de
        # influencia (naranja) — mismo alcance que d_seguro/d_influencia
        # en build_constraints (pva.py).
        theta_c = np.linspace(0, 2 * np.pi, 200)
        ax.fill(
            d_influencia * np.cos(theta_c), d_influencia * np.sin(theta_c),
            color="moccasin", alpha=0.35, zorder=0,
            label="Zona de influencia",
        )
        ax.plot(
            d_influencia * np.cos(theta_c), d_influencia * np.sin(theta_c),
            color="darkorange", linestyle="--", linewidth=1.2, zorder=1,
        )
        ax.fill(
            d_seguro * np.cos(theta_c), d_seguro * np.sin(theta_c),
            color="lightcoral", alpha=0.45, zorder=2,
            label="Zona de seguridad",
        )
        ax.plot(
            d_seguro * np.cos(theta_c), d_seguro * np.sin(theta_c),
            color="darkred", linestyle="--", linewidth=1.2, zorder=3,
        )

        # Cada rayo: línea desde el robot (origen) hasta su distancia
        # real, recortada a d_influencia (más allá de eso no bloquea
        # nada — ver build_constraints). Mismo ángulo real del rayo,
        # sin la compresión de rp que sí aplica el gráfico del PVA.
        if len(rayos_d) > 0:
            dist_clip = np.minimum(rayos_d, d_influencia)
            xs = dist_clip * np.cos(rayos_a)
            ys = dist_clip * np.sin(rayos_a)
            for x, y in zip(xs, ys):
                ax.plot(
                    [0.0, x], [0.0, y],
                    color="dimgray", linestyle=":", linewidth=1.4,
                    alpha=0.8, zorder=4,
                )
            ax.scatter(xs, ys, color="black", s=14, zorder=5, label="Rayos LIDAR")

        # Robot en el origen, apuntando hacia +x (marco propio del
        # robot) — marcador ">" (triángulo hacia la derecha), no "^"
        # (que en matplotlib siempre apunta hacia arriba, sin relación
        # con la orientación real del robot).
        ax.plot(0.0, 0.0, marker=">", markersize=12, color="tab:blue", zorder=6, label="Robot")

        lim = d_influencia * 1.15 if d_influencia > 1e-6 else 1.0
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal", adjustable="box")

        ax.legend(
            loc="upper left", bbox_to_anchor=(1.04, 0.65),
            fontsize=8, framealpha=0.9,
        )

    # --------------------------------------------------
    # ACTUALIZAR GRÁFICA
    # --------------------------------------------------

    def update_plot(self):

        if not self.data:
            return

        # T-283: comparar las CLAVES, no solo la cantidad. Si el número de
        # robots con datos no cambia pero sí cambia cuáles (p. ej. uno deja
        # de publicar PVAConstraints mientras otro empieza, como puede
        # ocurrir durante el bordeo), len(self.axes) == len(self.data) pero
        # self.axes carece de la clave nueva, y self.axes[robot] más abajo
        # lanzaba KeyError.
        if self.fig_main is None or set(self.axes.keys()) != set(self.data.keys()):
            if self.fig_main is not None:
                plt.close(self.fig_main)
            self.build_layout()

        for robot, d in self.data.items():

            ax = self.axes[robot]
            self.draw_robot_pva(ax, robot, d)

            if self._SHOW_PVA_COMPARE:
                self.draw_robot_pva(
                    self.pva_normal_axes[robot], robot, d, show_deadlock=False
                )

            if self._SHOW_RADAR:
                self.draw_radar(self.radar_axes[robot], robot, d)

        self.fig_main.canvas.draw_idle()
        self.fig_main.canvas.flush_events()

        if self.grabar_gif:
            self._capture_frame()

    # --------------------------------------------------
    # GRABACIÓN DE FRAMES (evolución del polígono)
    # --------------------------------------------------

    def _capture_frame(self):
        with self._rec_lock:
            if self._finalized_rec:
                return
        now = time.time() - self._rec_start_time
        if now - self._last_capture < self._min_period_rec:
            return

        # Sincronización con gif_recorder (cámara): el índice de frame
        # SIEMPRE debe corresponder a idx/fps_grabacion segundos de
        # tiempo real transcurrido, igual que allá. Si este bucle
        # (matplotlib, más lento y variable que la cámara) se atrasó y
        # se saltó uno o más períodos, hay que RELLENAR esos huecos
        # repitiendo el último frame ya guardado — si solo se avanza
        # el índice de 1 en 1 sin más, frame-i deja de representar el
        # mismo instante que frame-i de la cámara y el GIF combinado
        # se desincroniza cada vez más (el PVA "se adelanta").
        huecos = int((now - self._last_capture) / self._min_period_rec) - 1
        self._last_capture += self._min_period_rec * (huecos + 1)

        with self._rec_lock:
            idx_base = self._frame_count
            self._frame_count += huecos + 1

        self.fig_main.savefig(
            os.path.join(self.frames_dir, f"frame-{idx_base}.png"),
            dpi=100
        )
        # Los huecos se rellenan copiando el mismo PNG recién guardado
        # (repetir el último frame real, no interpolar ni inventar).
        if huecos > 0:
            origen = os.path.join(self.frames_dir, f"frame-{idx_base}.png")
            for h in range(1, huecos + 1):
                destino = os.path.join(self.frames_dir, f"frame-{idx_base + h}.png")
                shutil.copyfile(origen, destino)

        if self.modo_parada == 'time' and now >= self.t_final:
            with self._rec_lock:
                if not self._finalized_rec:
                    self._finalized_rec = True
                    threading.Thread(target=self._finalize_recording, daemon=True).start()

    def _goal_reached_cb(self, msg):
        if not msg.data:
            return
        with self._rec_lock:
            if self._goal_seen_rec:
                return
            self._goal_seen_rec = True
        self.get_logger().info(
            f"PVA Plotter — meta recibida en {self.topico_meta}, cerrando grabación en {self.retardo_parada}s"
        )
        threading.Timer(self.retardo_parada, self._trigger_finalize_recording).start()

    def _trigger_finalize_recording(self):
        with self._rec_lock:
            if self._finalized_rec:
                return
            self._finalized_rec = True
        self._finalize_recording()

    def _finalize_recording(self):
        with self._rec_lock:
            n_frames = self._frame_count
        if n_frames == 0:
            self.get_logger().warn("PVA Plotter — no se capturaron frames de la gráfica")
            return

        indices = range(n_frames)
        if n_frames > self.gif_max_frames:
            step = n_frames / self.gif_max_frames
            indices = sorted({int(i * step) for i in range(self.gif_max_frames)})

        frames = []
        for i in indices:
            path = os.path.join(self.frames_dir, f"frame-{i}.png")
            if not os.path.exists(path):
                continue
            frames.append(imageio.imread(path))

        if not frames:
            self.get_logger().warn("PVA Plotter — no se pudo armar el GIF: no hay frames legibles")
            return

        gif_path = os.path.join(self.gifs_dir, self.gif_name)
        imageio.mimsave(gif_path, frames, duration=1.0 / self.fps_grabacion)
        self.get_logger().info(
            f"PVA Plotter — GIF de evolución guardado: {gif_path} ({len(frames)} frames, de {n_frames} capturados)"
        )

    # --------------------------------------------------
    # GUARDAR FIGURAS
    # --------------------------------------------------

    def save_figures(self):

        for robot, d in self.data.items():

            fig, ax = plt.subplots(figsize=(6.5, 5.0))
            self.draw_robot_pva(ax, robot, d)
            fig.savefig(
                os.path.join(self.directorio_guardado, f"pva_{robot}.pdf"),
                bbox_inches="tight"
            )
            plt.close(fig)

            fig_radar, ax_radar = plt.subplots(figsize=(6.5, 5.0))
            self.draw_radar(ax_radar, robot, d)
            fig_radar.savefig(
                os.path.join(self.directorio_guardado, f"radar_{robot}.pdf"),
                bbox_inches="tight"
            )
            plt.close(fig_radar)

        self.get_logger().info(f"Figuras guardadas en: {self.directorio_guardado}")


# --------------------------------------------------
# MAIN
# --------------------------------------------------

def main(args=None):

    rclpy.init(args=args)

    node = PVAPlotter()

    # El refresco de la figura vive en el HILO PRINCIPAL (Tk/Qt exigen que
    # su event loop corra ahí). rclpy.spin va en un hilo daemon. El bucle
    # de abajo llama update_plot y bombea eventos de la GUI con pause();
    # cuando se corre bajo `ros2 launch` (sin TTY) esto igual funciona
    # porque el proceso es normal y tiene el DISPLAY reinyectado arriba.
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    interactivo = not matplotlib.get_backend().lower().endswith('agg')

    try:
        while rclpy.ok():
            node.update_plot()
            if interactivo:
                # pause() procesa los eventos de la ventana Y espera; si el
                # backend es Agg (sin display) se hace un sleep normal para
                # no quemar CPU: la figura solo se guarda como GIF.
                plt.pause(1.0 / 30.0)
            else:
                time.sleep(1.0 / 30.0)

    except KeyboardInterrupt:
        node.get_logger().info("Guardando figuras...")
        node.save_figures()
        if node.grabar_gif:
            node._finalize_recording()

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()