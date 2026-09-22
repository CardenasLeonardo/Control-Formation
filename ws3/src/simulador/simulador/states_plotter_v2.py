import os
import math
import time
import threading
import subprocess

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from nav_msgs.msg import Odometry
from multi_robot_interfaces.msg import RobotState
from std_msgs.msg import Bool

from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams.update({
    "font.family":      "serif",
    "font.serif":       ["Times New Roman"],
    "mathtext.fontset": "stix",
    "font.size":        11,
})

COLORS = plt.cm.tab10.colors


def _compute_offset(follower_index, n_robots, theta_v, angulo_v, d):
    """Offset (rx, ry) del robot `follower_index` dentro de la V, para el
    heading `theta_v` de la estructura virtual. Misma fórmula que
    vs_node._compute_offsets / consensus_formation._compute_offsets."""
    if follower_index == 0:
        return (0.0, 0.0)

    n_followers = n_robots - 1
    n_left      = n_followers // 2

    def rot(theta, vx, vy):
        c, s = math.cos(theta), math.sin(theta)
        return c * vx - s * vy, s * vx + c * vy

    if follower_index <= n_left:
        return rot(theta_v + angulo_v, -follower_index * d, 0.0)
    else:
        k = follower_index - n_left
        return rot(theta_v - angulo_v, -k * d, 0.0)


class StatesPlotterV2(Node):

    def __init__(self):

        super().__init__('states_plotter_v2')

        self.data = {}
        self.posiciones_iniciales = {}
        self.start_time = time.time()

        self.declare_parameter('directorio_guardado',          '')
        self.declare_parameter('t_initial',         3.0)
        self.declare_parameter('t_final',           30.0)
        self.declare_parameter('n_robots_esperados', 0)
        # Cierre anticipado por meta alcanzada (mismo mecanismo que
        # gif_recorder): si modo_parada='goal', guarda y termina retardo_parada
        # segundos después de topico_meta, en vez de esperar a t_final. Evita
        # que un apagado_automatico/pkill externo (p.ej. de gif_recorder) mate
        # este nodo antes de que alcance a guardar sus figuras — t_final
        # queda como respaldo de seguridad.
        self.declare_parameter('modo_parada',   'time')   # 'time' | 'goal'
        self.declare_parameter('topico_meta',  '')
        self.declare_parameter('retardo_parada',  1.0)
        self.declare_parameter('solo_trayectoria',   False)
        # Trayectoria + error euclidiano respecto a un objetivo dinámico.
        # error_vs_estructura_virtual=True es atajo retrocompatible de
        # referencia_error='estructura_virtual'. Valores de referencia_error:
        #   'estructura_virtual' — ideal = pose de /estructura_virtual + offset
        #                          (formation_*), ej. vs_formacion*
        #   'leader_robot'      — ideal = pose del robot id_lider_formacion
        #                          + offset (formation_*); d_formacion=0
        #                          reduce el offset a cero (consenso_lider,
        #                          sin formación, todos convergen al líder)
        #   'centroid'          — ideal = centroide instantáneo del grupo,
        #                          sin offset (consenso_prom)
        self.declare_parameter('error_vs_estructura_virtual', False)
        self.declare_parameter('referencia_error', '')
        # Parámetros de snapshots de formación
        self.declare_parameter('capturas_formacion',  False)
        self.declare_parameter('intervalo_captura_s',      15.0)
        self.declare_parameter('id_lider_formacion',  'robot0')
        self.declare_parameter('n_seguidores_formacion', 4)
        self.declare_parameter('angulo_v_formacion',    0.7854)
        self.declare_parameter('d_formacion',          1.0)

        param_dir = self.get_parameter('directorio_guardado').value
        self.directorio_guardado              = param_dir or os.environ.get('EXP_SAVE_DIR', '') or 'figures_plotter_v2'
        self.t_initial             = float(self.get_parameter('t_initial').value)
        self.t_final               = float(self.get_parameter('t_final').value)
        self.n_robots_esperados     = int(self.get_parameter('n_robots_esperados').value)
        self.solo_trayectoria       = bool(self.get_parameter('solo_trayectoria').value)
        self.error_vs_estructura_virtual = bool(self.get_parameter('error_vs_estructura_virtual').value)
        self.referencia_error       = str(self.get_parameter('referencia_error').value)
        if self.error_vs_estructura_virtual and not self.referencia_error:
            self.referencia_error = 'estructura_virtual'
        self.capturas_formacion   = bool(self.get_parameter('capturas_formacion').value)
        self.intervalo_captura_s       = float(self.get_parameter('intervalo_captura_s').value)
        self.id_lider_formacion   = str(self.get_parameter('id_lider_formacion').value)
        self.n_seguidores_formacion = int(self.get_parameter('n_seguidores_formacion').value)
        self.angulo_v_formacion     = float(self.get_parameter('angulo_v_formacion').value)
        self.d_formacion           = float(self.get_parameter('d_formacion').value)
        self.modo_parada             = str(self.get_parameter('modo_parada').value)
        self.topico_meta            = str(self.get_parameter('topico_meta').value)
        self.retardo_parada            = float(self.get_parameter('retardo_parada').value)

        os.makedirs(self.directorio_guardado, exist_ok=True)

        self.first_msg_time = None
        self.initial_saved  = False
        self.final_saved    = False
        self._lock          = threading.Lock()

        # Snapshots de formación
        self.snapshots        = []   # lista de {t, robots: {rid: (x,y,theta)}}
        self.last_snap_t      = None

        # Serie temporal de la estructura virtual (para el error vs offset ideal)
        self.vs_data = {'t': [], 'x': [], 'y': [], 'theta': []}
        if self.referencia_error == 'estructura_virtual':
            self.create_subscription(RobotState, '/estructura_virtual', self._vs_cb, 100)

        # Suscripción directa a odom de cada robot (tasa máxima de Gazebo)
        if self.n_robots_esperados > 0:
            for i in range(self.n_robots_esperados):
                rid = f'robot{i}'
                self.create_subscription(
                    Odometry,
                    f'/{rid}/odom',
                    lambda msg, r=rid: self._odom_cb(msg, r),
                    100
                )
        else:
            self.create_subscription(
                RobotState,
                '/estados_robots_grafica',
                self.state_callback,
                100
            )

        # Cierre anticipado por meta alcanzada
        self._goal_seen = False
        if self.modo_parada == 'goal' and self.topico_meta:
            self.create_subscription(Bool, self.topico_meta, self._goal_reached_cb, 10)

        # Timer solo para vigilar el tiempo — sin matplotlib
        self.timer = self.create_timer(0.5, self._check_timing)

        self.get_logger().info(
            f"States Plotter V2 — inicial en t={self.t_initial}s, "
            f"final+shutdown en t={self.t_final}s"
        )

    # -------------------------------------------------

    def _odom_cb(self, msg, robot):
        """Callback directo desde /robotN/odom — máxima tasa de Gazebo."""
        t = time.time() - self.start_time
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        theta = math.atan2(siny_cosp, cosy_cosp)

        with self._lock:
            if robot not in self.data:
                self.data[robot] = {"t": [], "x": [], "y": [], "theta": []}
            if robot not in self.posiciones_iniciales:
                self.posiciones_iniciales[robot] = (x, y)
            if self.first_msg_time is None:
                self.first_msg_time = time.time()
            self.data[robot]["t"].append(t)
            self.data[robot]["x"].append(x)
            self.data[robot]["y"].append(y)
            self.data[robot]["theta"].append(theta)

    # -------------------------------------------------

    def state_callback(self, msg):
        """Fallback: datos desde el relay /estados_robots_grafica."""
        robot = msg.id_robot
        t = time.time() - self.start_time

        with self._lock:
            if robot not in self.data:
                self.data[robot] = {"t": [], "x": [], "y": [], "theta": []}
            if robot not in self.posiciones_iniciales:
                self.posiciones_iniciales[robot] = (msg.x, msg.y)
            if self.first_msg_time is None:
                self.first_msg_time = time.time()
            self.data[robot]["t"].append(t)
            self.data[robot]["x"].append(msg.x)
            self.data[robot]["y"].append(msg.y)
            self.data[robot]["theta"].append(msg.theta)

    # -------------------------------------------------

    def _vs_cb(self, msg):
        """Serie temporal del centroide de la estructura virtual."""
        t = time.time() - self.start_time
        with self._lock:
            self.vs_data['t'].append(t)
            self.vs_data['x'].append(msg.x)
            self.vs_data['y'].append(msg.y)
            self.vs_data['theta'].append(msg.theta)

    # -------------------------------------------------

    def _goal_reached_cb(self, msg):
        if not msg.data:
            return
        with self._lock:
            if self._goal_seen:
                return
            self._goal_seen = True
        self.get_logger().info(
            f"Meta final recibida en {self.topico_meta} — guardando figuras "
            f"en {self.retardo_parada}s (antes de que llegue t_final={self.t_final}s)"
        )
        threading.Timer(self.retardo_parada, self._trigger_final_save).start()

    def _trigger_final_save(self):
        with self._lock:
            if self.final_saved:
                return
            self.final_saved = True
        self.save_final()

    # -------------------------------------------------

    def _check_timing(self):
        """Solo vigila el tiempo — sin operaciones matplotlib."""
        with self._lock:
            if self.first_msg_time is None:
                return
            elapsed = time.time() - self.first_msg_time
            n_seen  = len(self.posiciones_iniciales)
            initial_saved = self.initial_saved
            final_saved   = self.final_saved

        if not initial_saved:
            all_seen = (self.n_robots_esperados > 0 and n_seen >= self.n_robots_esperados)
            time_ok  = (self.n_robots_esperados <= 0 and elapsed >= self.t_initial)
            if all_seen or time_ok:
                with self._lock:
                    if not self.initial_saved:
                        self.initial_saved = True
                        do_initial = True
                    else:
                        do_initial = False
                if do_initial:
                    threading.Thread(target=self.save_initial, daemon=True).start()

        # Snapshot de formación
        if self.capturas_formacion:
            take = (self.last_snap_t is None and elapsed >= 1.0) or \
                   (self.last_snap_t is not None and
                    elapsed - self.last_snap_t >= self.intervalo_captura_s)
            if take:
                with self._lock:
                    snap_robots = {
                        r: (d['x'][-1], d['y'][-1], d['theta'][-1])
                        for r, d in self.data.items() if d['x']
                    }
                self.snapshots.append({'t': elapsed, 'robots': snap_robots})
                self.last_snap_t = elapsed

        if not final_saved and elapsed >= self.t_final:
            with self._lock:
                if not self.final_saved:
                    self.final_saved = True
                    do_final = True
                else:
                    do_final = False
            if do_final:
                threading.Thread(target=self._save_final_and_shutdown, daemon=True).start()

    def _save_final_and_shutdown(self):
        self.save_final()
        threading.Timer(2.0, self._shutdown_all).start()

    # -------------------------------------------------

    def save_initial(self):

        with self._lock:
            positions = dict(self.posiciones_iniciales)

        fig = Figure(figsize=(6, 6))
        FigureCanvasAgg(fig)
        ax = fig.add_subplot(1, 1, 1)

        for i, (robot, (x, y)) in enumerate(positions.items()):
            c = COLORS[i % len(COLORS)]
            ax.scatter(x, y, s=140, color=c, zorder=5, label=robot)
            ax.annotate(robot, (x, y),
                        textcoords="offset points", xytext=(8, 4), fontsize=10)

        ax.set_title("Posiciones iniciales")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.grid(True)
        ax.set_aspect('equal', adjustable='datalim')
        ax.legend()
        fig.tight_layout()

        path = os.path.join(self.directorio_guardado, "posiciones_iniciales.pdf")
        fig.savefig(path, bbox_inches="tight")
        self.get_logger().info(f"Posiciones iniciales guardadas: {path}")

    # -------------------------------------------------

    def _draw_triangles(self, ax, x, y, theta, color, d_step=0.4, size=0.25):
        """Triángulos sólidos cada d_step metros a lo largo de la trayectoria."""
        if len(x) < 2:
            return
        cumul = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
        total = cumul[-1]
        if total < d_step:
            return
        for d_target in np.arange(d_step / 2, total, d_step):
            idx = int(np.clip(np.searchsorted(cumul, d_target, side='right') - 1,
                              0, len(x) - 1))
            xi, yi, ti = x[idx], y[idx], theta[idx]
            pts = np.array([
                [ size,        0.0        ],
                [-size * 0.5,  size * 0.45],
                [-size * 0.5, -size * 0.45],
            ])
            c_t, s_t = np.cos(ti), np.sin(ti)
            R = np.array([[c_t, -s_t], [s_t, c_t]])
            rotated = (R @ pts.T).T + np.array([xi, yi])
            ax.fill(rotated[:, 0], rotated[:, 1], color=color, zorder=3, alpha=0.85)

    def _formation_ideals(self, snap_robots):
        """Devuelve {id_robot: (x_ideal, y_ideal)} según la V del líder en ese snapshot."""
        lid = self.id_lider_formacion
        if lid not in snap_robots:
            return {}
        xL, yL, theta_L = snap_robots[lid]
        nf  = self.n_seguidores_formacion
        av  = self.angulo_v_formacion
        d   = self.d_formacion
        n_left  = nf // 2
        n_right = nf - n_left
        ideals  = {lid: (xL, yL)}
        idx = 1
        for k in range(1, n_left + 1):
            rx = -k * d * math.cos(theta_L + av)
            ry = -k * d * math.sin(theta_L + av)
            ideals[f'robot{idx}'] = (xL + rx, yL + ry)
            idx += 1
        for k in range(1, n_right + 1):
            rx = -k * d * math.cos(theta_L - av)
            ry = -k * d * math.sin(theta_L - av)
            ideals[f'robot{idx}'] = (xL + rx, yL + ry)
            idx += 1
        return ideals

    def save_final(self):

        with self._lock:
            data_snapshot = {r: {k: list(v) for k, v in d.items()}
                             for r, d in self.data.items()}

        if not data_snapshot:
            return

        self._save_raw(data_snapshot)

        if self.referencia_error:
            self._save_trajectory_and_error(data_snapshot)
        elif self.solo_trayectoria:
            self._save_trajectory_only(data_snapshot)
        else:
            self._save_triple(data_snapshot)

    def _save_raw(self, data_snapshot):
        """Datos crudos de la corrida para post-procesamiento (npz)."""
        arrays = {'labels': np.array(sorted(data_snapshot.keys()))}
        for robot, d in data_snapshot.items():
            for k in ('t', 'x', 'y', 'theta'):
                arrays[f'{robot}_{k}'] = np.array(d[k], dtype=float)
        # Serie de la estructura virtual también, para poder regenerar
        # posiciones_finales.pdf (modo 'estructura_virtual') sin Gazebo.
        if self.referencia_error == 'estructura_virtual':
            with self._lock:
                for k in ('t', 'x', 'y', 'theta'):
                    arrays[f'vs_{k}'] = np.array(self.vs_data[k], dtype=float)
        path = os.path.join(self.directorio_guardado, 'datos.npz')
        np.savez(path, **arrays)
        self.get_logger().info(f"Datos crudos guardados: {path}")

    def _save_trajectory_only(self, data_snapshot):

        fig = Figure(figsize=(5.5, 5.5))
        FigureCanvasAgg(fig)
        ax = fig.add_subplot(1, 1, 1)

        for i, robot in enumerate(sorted(data_snapshot.keys())):
            d = data_snapshot[robot]
            c = COLORS[i % len(COLORS)]

            sort_idx = np.argsort(d["t"])
            x     = np.array(d["x"],     dtype=float)[sort_idx]
            y     = np.array(d["y"],     dtype=float)[sort_idx]
            t     = np.array(d["t"],     dtype=float)[sort_idx]
            theta = np.array(d["theta"], dtype=float)[sort_idx]

            _, uniq = np.unique(t, return_index=True)
            x, y, t, theta = x[uniq], y[uniq], t[uniq], theta[uniq]

            ax.plot(x, y, color=c, label=robot, linewidth=2.0, zorder=2)
            ax.scatter(x[0], y[0], s=100, facecolors='white',
                       edgecolors=c, linewidths=2, zorder=4)
            ax.scatter(x[-1], y[-1], color=c, marker='*',
                       s=260, zorder=5, edgecolors='black', linewidths=0.5)
            self._draw_triangles(ax, x, y, theta, c)

        ax.set_title("Trayectoria del robot", fontsize=24)
        ax.set_xlabel("x (m)", fontsize=22)
        ax.set_ylabel("y (m)", fontsize=22)
        ax.tick_params(axis='both', labelsize=17)
        ax.grid(True)
        ax.set_aspect('equal')
        ax.legend(fontsize=8)
        fig.tight_layout()

        path = os.path.join(self.directorio_guardado, "trajectory.pdf")
        fig.savefig(path, bbox_inches="tight")
        self.get_logger().info(f"Trayectoria guardada: {path}")

    def _save_trajectory_and_error(self, data_snapshot):
        """Dos gráficas: trayectorias (idéntica a _save_triple) y error
        euclidiano de cada robot respecto a un objetivo dinámico (ver
        referencia_error: 'estructura_virtual' | 'leader_robot' | 'centroid')."""

        # --- Series limpias (ordenadas, sin timestamps duplicados) por robot ---
        clean = {}
        for robot, d in data_snapshot.items():
            sort_idx = np.argsort(d["t"])
            x     = np.array(d["x"],     dtype=float)[sort_idx]
            y     = np.array(d["y"],     dtype=float)[sort_idx]
            t     = np.array(d["t"],     dtype=float)[sort_idx]
            theta = np.array(d["theta"], dtype=float)[sort_idx]
            _, uniq = np.unique(t, return_index=True)
            clean[robot] = (t[uniq], x[uniq], y[uniq], theta[uniq])

        mode = self.referencia_error
        ref_t = ref_x = ref_y = ref_theta = None
        have_ref = False

        if mode == 'estructura_virtual':
            with self._lock:
                vs_t     = np.array(self.vs_data['t'],     dtype=float)
                vs_x     = np.array(self.vs_data['x'],     dtype=float)
                vs_y     = np.array(self.vs_data['y'],     dtype=float)
                vs_theta = np.array(self.vs_data['theta'], dtype=float)
            if len(vs_t) >= 2:
                s = np.argsort(vs_t)
                vs_t, vs_x, vs_y, vs_theta = vs_t[s], vs_x[s], vs_y[s], vs_theta[s]
                _, u = np.unique(vs_t, return_index=True)
                ref_t, ref_x, ref_y, ref_theta = vs_t[u], vs_x[u], vs_y[u], vs_theta[u]
                # Sin unwrap, np.interp abajo interpola linealmente a través
                # del salto de +pi a -pi (o viceversa), produciendo un
                # ángulo espurio por 1-2 muestras que dispara el offset
                # calculado y crea un pico falso en la gráfica de error.
                ref_theta = np.unwrap(ref_theta)
                have_ref = True
            else:
                self.get_logger().warn(
                    "referencia_error='estructura_virtual' pero no se recibió "
                    "/estructura_virtual — se omite la gráfica de error"
                )

        elif mode == 'leader_robot':
            if self.id_lider_formacion in clean:
                ref_t, ref_x, ref_y, ref_theta = clean[self.id_lider_formacion]
                # Mismo fix que en el modo estructura_virtual: desenvolver
                # antes de interpolar para evitar el pico espurio en el
                # salto +pi/-pi del heading del líder.
                ref_theta = np.unwrap(ref_theta)
                have_ref = len(ref_t) >= 2
            if not have_ref:
                self.get_logger().warn(
                    f"referencia_error='leader_robot' pero no hay datos de "
                    f"{self.id_lider_formacion} — se omite la gráfica de error"
                )

        elif mode == 'centroid':
            have_ref = len(clean) >= 1

        fig = Figure(figsize=(11, 5.2))
        FigureCanvasAgg(fig)
        axes = fig.subplots(1, 2)

        for i, robot in enumerate(sorted(clean.keys())):
            c = COLORS[i % len(COLORS)]
            t, x, y, theta = clean[robot]

            axes[0].plot(x, y, color=c, label=robot, linewidth=1.8, zorder=2)
            axes[0].scatter(x[0], y[0], s=90, facecolors='white',
                            edgecolors=c, linewidths=2, zorder=4)
            axes[0].scatter(x[-1], y[-1], color=c, marker='*',
                            s=220, zorder=5, edgecolors='black', linewidths=0.5)
            self._draw_triangles(axes[0], x, y, theta, c)

            if not have_ref:
                continue

            try:
                follower_index = int(robot.replace('robot', ''))
            except ValueError:
                follower_index = 0

            if mode == 'centroid':
                # Centroide instantáneo del grupo (interpolando cada robot en
                # los timestamps de `robot`), sin offset — todos deben
                # converger al mismo punto.
                cx = np.zeros_like(t)
                cy = np.zeros_like(t)
                for other, (ot, ox_, oy_, _) in clean.items():
                    cx += np.interp(t, ot, ox_)
                    cy += np.interp(t, ot, oy_)
                cx /= len(clean)
                cy /= len(clean)
                error = np.hypot(x - cx, y - cy)
            else:
                ref_x_i  = np.interp(t, ref_t, ref_x)
                ref_y_i  = np.interp(t, ref_t, ref_y)
                ref_th_i = np.interp(t, ref_t, ref_theta)

                ox = np.empty_like(ref_th_i)
                oy = np.empty_like(ref_th_i)
                for j, th in enumerate(ref_th_i):
                    ox[j], oy[j] = _compute_offset(
                        follower_index, self.n_robots_esperados, th,
                        self.angulo_v_formacion, self.d_formacion)

                error = np.hypot(x - (ref_x_i + ox), y - (ref_y_i + oy))

            axes[1].plot(t, error, color=c, label=robot, linewidth=1.8)

        axes[0].set_title("Trayectorias de los robots", fontsize=24)
        axes[0].set_xlabel("x (m)", fontsize=22)
        axes[0].set_ylabel("y (m)", fontsize=22)
        axes[0].tick_params(axis='both', labelsize=17)
        axes[0].grid(True)
        axes[0].set_aspect('equal')

        axes[1].set_title("Evolución del error de formación", fontsize=24)
        axes[1].set_xlabel("Tiempo (s)", fontsize=22)
        axes[1].set_ylabel("Error (m)", fontsize=22)
        axes[1].tick_params(axis='both', labelsize=17)
        axes[1].grid(True)

        # Snapshots de formación sobre el panel de trayectorias — idéntico a _save_triple
        if self.capturas_formacion and self.snapshots:
            robot_color = {r: COLORS[i % len(COLORS)]
                           for i, r in enumerate(sorted(data_snapshot.keys()))}
            for snap_data in self.snapshots:
                snap   = snap_data['robots']
                ideals = self._formation_ideals(snap)
                for rid, (xa, ya, _) in snap.items():
                    c = robot_color.get(rid, 'gray')
                    axes[0].scatter(xa, ya, s=55, color=c, zorder=7, alpha=0.80)
                    if rid in ideals:
                        xi_pt, yi_pt = ideals[rid]
                        axes[0].scatter(xi_pt, yi_pt, s=55,
                                        facecolors='none', edgecolors=c,
                                        linewidths=1.8, zorder=7, alpha=0.80)
                        axes[0].plot([xa, xi_pt], [ya, yi_pt],
                                     color=c, linewidth=0.9,
                                     linestyle='--', alpha=0.45, zorder=6)

        fig.tight_layout()

        path = os.path.join(self.directorio_guardado, "posiciones_finales.pdf")
        fig.savefig(path, bbox_inches="tight")
        self.get_logger().info(f"Trayectoria + error de formación guardados: {path}")

    def _save_triple(self, data_snapshot):

        fig = Figure(figsize=(15, 5))
        FigureCanvasAgg(fig)
        axes = fig.subplots(1, 3)

        for i, (robot, d) in enumerate(data_snapshot.items()):
            c = COLORS[i % len(COLORS)]

            sort_idx = np.argsort(d["t"])
            x     = np.array(d["x"],     dtype=float)[sort_idx]
            y     = np.array(d["y"],     dtype=float)[sort_idx]
            t     = np.array(d["t"],     dtype=float)[sort_idx]
            theta = np.array(d["theta"], dtype=float)[sort_idx]

            _, uniq = np.unique(t, return_index=True)
            x, y, t, theta = x[uniq], y[uniq], t[uniq], theta[uniq]

            axes[0].plot(x, y, color=c, label=robot, linewidth=1.8, zorder=2)
            axes[0].scatter(x[0], y[0], s=90, facecolors='white',
                            edgecolors=c, linewidths=2, zorder=4)
            axes[0].scatter(x[-1], y[-1], color=c, marker='*',
                            s=220, zorder=5, edgecolors='black', linewidths=0.5)
            self._draw_triangles(axes[0], x, y, theta, c)

            axes[1].plot(t, x, color=c, label=robot, linewidth=1.8)
            axes[2].plot(t, y, color=c, label=robot, linewidth=1.8)

        axes[0].set_title("Trayectorias de los robots")
        axes[0].set_xlabel("x (m)")
        axes[0].set_ylabel("y (m)")
        axes[0].grid(True)
        axes[0].set_aspect('equal')
        axes[0].legend(fontsize=8)

        axes[1].set_title("Evolución de X")
        axes[1].set_xlabel("Tiempo (s)")
        axes[1].set_ylabel("x (m)")
        axes[1].grid(True)
        axes[1].legend(fontsize=8)

        axes[2].set_title("Evolución de Y")
        axes[2].set_xlabel("Tiempo (s)")
        axes[2].set_ylabel("y (m)")
        axes[2].grid(True)
        axes[2].legend(fontsize=8)

        # Snapshots de formación: círculo relleno=real, círculo hueco=ideal
        if self.capturas_formacion and self.snapshots:
            robot_color = {r: COLORS[i % len(COLORS)]
                           for i, r in enumerate(sorted(data_snapshot.keys()))}
            for snap_data in self.snapshots:
                snap    = snap_data['robots']
                ideals  = self._formation_ideals(snap)
                # Conectar todos los ideales con línea gris discontinua (forma de la V)
                ideal_pts = list(ideals.values())
                if len(ideal_pts) > 1:
                    ix = [p[0] for p in ideal_pts]
                    iy = [p[1] for p in ideal_pts]
                for rid, (xa, ya, _) in snap.items():
                    c = robot_color.get(rid, 'gray')
                    # Posición real
                    axes[0].scatter(xa, ya, s=55, color=c,
                                    zorder=7, alpha=0.80)
                    # Posición ideal
                    if rid in ideals:
                        xi_pt, yi_pt = ideals[rid]
                        axes[0].scatter(xi_pt, yi_pt, s=55,
                                        facecolors='none', edgecolors=c,
                                        linewidths=1.8, zorder=7, alpha=0.80)
                        # Línea de error (real → ideal)
                        axes[0].plot([xa, xi_pt], [ya, yi_pt],
                                     color=c, linewidth=0.9,
                                     linestyle='--', alpha=0.45, zorder=6)

        fig.tight_layout()

        path = os.path.join(self.directorio_guardado, "posiciones_finales.pdf")
        fig.savefig(path, bbox_inches="tight")
        self.get_logger().info(f"Posiciones finales guardadas: {path}")

    # -------------------------------------------------

    def _shutdown_all(self):
        self.get_logger().info("Cerrando simulación automáticamente...")
        subprocess.Popen(
            'pkill -9 -f gzserver; pkill -9 -f gzclient; '
            'pkill -9 -f "ros2 launch"; pkill -9 -f consenso_prom_err; '
            'pkill -9 -f navigate_individual; pkill -9 -f aire; '
            'pkill -9 -f pva_plotter; pkill -9 -f states_plotter',
            shell=True
        )

    # -------------------------------------------------

    def save_figures(self):
        with self._lock:
            if self.final_saved:
                return
            self.final_saved = True
        self.save_final()


# -------------------------------------------------

def main(args=None):

    rclpy.init(args=args)
    node = StatesPlotterV2()

    def esperar_enter():
        while True:
            input()
            node.get_logger().info("Guardando figuras manualmente...")
            threading.Thread(target=node.save_final, daemon=True).start()

    hilo = threading.Thread(target=esperar_enter, daemon=True)
    hilo.start()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.save_figures()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
