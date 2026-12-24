import math
import os
import time
import threading
import json
import shutil
import subprocess
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from multi_robot_interfaces.msg import RobotState, VirtualStructureState
from std_msgs.msg import Bool
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import imageio.v2 as imageio


# Colores por nombre (compatibles con COLORES del launch)
COLOR_MAP = {
    'rojo':    (200, 60, 60, 100),    # BGR + alpha (translucido)
    'azul':    (60, 100, 200, 100),
    'naranja': (20, 140, 220, 100),
    'morado':  (140, 60, 180, 100),
    'amarillo':(30, 200, 200, 120),
    'verde':   (60, 180, 60, 100),
    'gris':    (120, 120, 120, 80),
    'dorado':  (30, 140, 220, 140),  # dorado translúcido para VS real
}


def _make_sdf_sphere(x, y, color_rgba, radius=0.4, transparency=0.0):
    """Genera un SDF temporal para una esfera en (x, y) con color."""
    r, g, b, a = color_rgba
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="sv_overlay_sphere">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <pose>{x} {y} 0.5 0 0 0</pose>
        <transparency>{transparency}</transparency>
        <geometry><sphere><radius>{radius}</radius></sphere></geometry>
        <material>
          <ambient>{r/255:.2f} {g/255:.2f} {b/255:.2f} {a/255:.2f}</ambient>
          <diffuse>{r/255:.2f} {g/255:.2f} {b/255:.2f} {a/255:.2f}</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


class SVVisualizerOverlay(Node):
    """
    Visualiza las estructuras virtuales privadas de cada robot como
    esferas translúcidas sobre los frames del GIF.

    Suscribe a:
    - /estructura_virtual (VS real del vs_node) — se dibuja como esfera Dorado translúcida
    - /sv_local_robotN (SV privada de cada robot) — esfera con color del robot
    - /sv_consensuada_robotN (SV consensuada) — esfera con borde más intenso
    - /img_overlay (image_raw de una cámara de overlay — opcional)

    Genera frames de overlay en un directorio que luego puede combinarse
    con los frames del gif_recorder.

    Este nodo es PURAMENTE visual: no afecta el control de ningún robot.
    """

    def __init__(self):
        super().__init__('sv_visualizer_overlay')

        self.declare_parameter('n_robots', 5)
        self.declare_parameter('directorio_guardado', '')
        self.declare_parameter('save_dir_overlay', 'overlay_sv')
        self.declare_parameter('fps', 10.0)
        self.declare_parameter('t_final', 60.0)
        self.declare_parameter('apagado_automatico', False)

        # Parámetros de visualización
        self.declare_parameter('mostrar_sv_real', True)
        self.declare_parameter('mostrar_sv_privadas', True)
        self.declare_parameter('mostrar_sv_consensuadas', True)
        self.declare_parameter('radio_sv_real', 0.6)
        self.declare_parameter('radio_sv_privada', 0.4)
        self.declare_parameter('radio_sv_consensuada', 0.5)
        self.declare_parameter('sv_real_color', 'dorado')
        self.declare_parameter('colores_robots', '')

        self.n_robots = self.get_parameter('n_robots').value
        self.save_dir = str(self.get_parameter('save_dir_overlay').value)
        self.fps = float(self.get_parameter('fps').value)
        self.t_final = float(self.get_parameter('t_final').value)
        self.apagado_automatico = bool(self.get_parameter('apagado_automatico').value)

        self.mostrar_sv_real = self.get_parameter('mostrar_sv_real').value
        self.mostrar_sv_privadas = self.get_parameter('mostrar_sv_privadas').value
        self.mostrar_sv_consensuadas = self.get_parameter('mostrar_sv_consensuadas').value
        self.radio_sv_real = self.get_parameter('radio_sv_real').value
        self.radio_sv_privada = self.get_parameter('radio_sv_privada').value
        self.radio_sv_consensuada = self.get_parameter('radio_sv_consensuada').value
        sv_real_color_name = str(self.get_parameter('sv_real_color').value)
        self.sv_real_color = COLOR_MAP.get(sv_real_color_name, COLOR_MAP['dorado'])

        # Parsear colores_robots (robot0:rojo,robot1:azul,...)
        self.colores_robots = {}
        for par in str(self.get_parameter('colores_robots').value).split(','):
            par = par.strip()
            if ':' not in par:
                continue
            rid, col = par.split(':', 1)
            self.colores_robots[rid.strip()] = COLOR_MAP.get(
                col.strip(), COLOR_MAP['gris'])

        self.directorio_guardado = str(
            self.get_parameter('directorio_guardado').value) or 'figuras'
        os.makedirs(os.path.join(self.directorio_guardado, self.save_dir), exist_ok=True)

        # --- Estado ---
        self.vs_real = None
        self.sv_privadas = {}    # id_robot -> (x, y, theta, confianza)
        self.sv_consensuadas = {}  # id_robot -> (x, y, theta)
        self.start_time = time.time()
        self._frame_count = 0
        self._finalized = False
        self._last_capture = -1.0 / self.fps
        self._lock = threading.Lock()

        # --- Suscripciones ---
        self.create_subscription(RobotState, '/estructura_virtual',
                                 self.cb_vs_real, 10)

        for i in range(self.n_robots):
            rid = f'robot{i}'
            self.create_subscription(
                VirtualStructureState,
                f'/sv_local_{rid}',
                lambda msg, r=rid: self.cb_sv_local(msg, r), 10)
            self.create_subscription(
                VirtualStructureState,
                f'/sv_consensuada_{rid}',
                lambda msg, r=rid: self.cb_sv_consensuada(msg, r), 10)

        # Timer para verificar el tiempo
        self.timer = self.create_timer(0.5, self._check_timing)

        self.get_logger().info(
            f'SV Visualizer — n={self.n_robots}, grabando overlay en {self.save_dir}')
        print(f"[SVVisualizerOverlay] Iniciado: n_robots={self.n_robots}, save_dir={self.save_dir}", flush=True)
        print(f"[SVVisualizerOverlay] Colores de robots: {self.colores_robots}", flush=True)
        print(f"[SVVisualizerOverlay] Mostrar SV real={self.mostrar_sv_real}, privadas={self.mostrar_sv_privadas}, consensuadas={self.mostrar_sv_consensuadas}", flush=True)

    def cb_vs_real(self, msg):
        self.vs_real = (msg.x, msg.y, msg.theta)

    def cb_sv_local(self, msg, rid):
        with self._lock:
            self.sv_privadas[rid] = (msg.x, msg.y, msg.theta, msg.confianza)
        print(f"[SVVisualizerOverlay] SV local recibida de {rid}: ({msg.x:.2f}, {msg.y:.2f}, theta={msg.theta:.2f}, conf={msg.confianza:.2f})", flush=True)

    def cb_sv_consensuada(self, msg, rid):
        with self._lock:
            self.sv_consensuadas[rid] = (msg.x, msg.y, msg.theta)
        print(f"[SVVisualizerOverlay] SV consensuada recibida de {rid}: ({msg.x:.2f}, {msg.y:.2f}, theta={msg.theta:.2f})", flush=True)

    def _check_timing(self):
        elapsed = time.time() - self.start_time
        with self._lock:
            if self._finalized:
                return
            if elapsed >= self.t_final:
                self._finalized = True
                threading.Thread(target=self._finalize, daemon=True).start()

    def _finalize(self):
        self.get_logger().info(
            f'SV Visualizer — {self._frame_count} frames guardados en {self.save_dir}')
        if self.apagado_automatico:
            subprocess.Popen(
                'pkill -9 -f gzserver; pkill -9 -f gzclient; '
                'pkill -9 -f \"ros2 launch\"; pkill -9 -f gif_recorder; '
                'pkill -9 -f sv_visualizer_overlay',
                shell=True)

    def _generar_overlay_frame(self, idx):
        """Genera un frame de overlay con las SVs dibujadas como círculos translúcidos.
        
        Dibuja:
        - VS real (dorado translúcido) — la estructura virtual real del vs_node
        - SV privada de cada robot (color del robot translúcido) — lo que cada robot cree
        - SV consensuada de cada robot (círculo exterior más grueso + cruz) — el consenso entre todos
        """
        with self._lock:
            vs_real = self.vs_real
            sv_privadas = dict(self.sv_privadas)
            sv_consensuadas = dict(self.sv_consensuadas)

        if vs_real is None and not sv_privadas:
            return None

        # Crear un frame en blanco (máscara de overlay)
        h, w = 800, 800
        overlay = np.zeros((h, w, 4), dtype=np.uint8)  # BGRA

        scale = 8.0  # escala: metros -> píxeles
        cx, cy = w // 2, h // 2  # centro del frame

        def metros_a_pixeles(x, y):
            return int(cx + x * scale), int(cy - y * scale)

        # 1. Dibujar VS real (dorado translúcido) — fondo de la formación
        if self.mostrar_sv_real and vs_real is not None:
            x, y, theta_v = vs_real
            px, py = metros_a_pixeles(x, y)
            r, g, b, a = self.sv_real_color
            cv2.circle(overlay, (px, py),
                       int(self.radio_sv_real * scale),
                       (b, g, r, a), -1)
            # Borde más visible
            cv2.circle(overlay, (px, py),
                       int(self.radio_sv_real * scale),
                       (b, g, r), 2)

        # 2. Dibujar SVs privadas de cada robot (color del robot translúcido)
        if self.mostrar_sv_privadas:
            for rid, (x, y, theta, conf) in sv_privadas.items():
                px, py = metros_a_pixeles(x, y)
                color_bgra = self.colores_robots.get(rid, COLOR_MAP['gris'])
                r, g, b, a = color_bgra
                # Translucidez basada en confianza
                alpha = int(a * conf)
                # Crear overlay de la esfera
                overlay_sv = overlay.copy()
                overlay_sv[:, :, 0] = b
                overlay_sv[:, :, 1] = g
                overlay_sv[:, :, 2] = r
                overlay_sv[:, :, 3] = alpha
                cv2.circle(overlay_sv, (px, py),
                           int(self.radio_sv_privada * scale),
                           (b, g, r, alpha), -1)
                # Mezclar con overlay base usando alpha blending
                mask = overlay_sv[:, :, 3] > 0
                overlay[mask] = overlay_sv[mask]
                # Borde del círculo
                cv2.circle(overlay, (px, py),
                           int(self.radio_sv_privada * scale),
                           (b, g, r), 1)

        # 3. Dibujar SVs consensuadas (círculo exterior más grueso + cruz)
        if self.mostrar_sv_consensuadas:
            for rid, (x, y, theta) in sv_consensuadas.items():
                px, py = metros_a_pixeles(x, y)
                color_bgra = self.colores_robots.get(rid, COLOR_MAP['gris'])
                r, g, b, a = color_bgra
                # Círculo exterior más grande
                cv2.circle(overlay, (px, py),
                           int(self.radio_sv_consensuada * scale),
                           (b, g, r), 3)
                # Cruz en el centro
                cv2.line(overlay, (px - 8, py), (px + 8, py), (b, g, r), 2)
                cv2.line(overlay, (px, py - 8), (px, py + 8), (b, g, r), 2)

        return overlay

    def _capture_frame(self):
        with self._lock:
            if self._finalized:
                return
            now = time.time() - self.start_time
            if now - self._last_capture < 1.0 / self.fps:
                return
            self._last_capture = now

        idx = self._frame_count
        self._frame_count += 1

        print(f"[SVVisualizerOverlay] Capturando frame {idx} (t={now:.2f}s)", flush=True)
        overlay = self._generar_overlay_frame(idx)
        if overlay is None:
            print(f"[SVVisualizerOverlay] Frame {idx}: sin datos, se salta", flush=True)
            return

        # Guardar como PNG (BGRA)
        path = os.path.join(
            self.directorio_guardado, self.save_dir,
            f'sv_overlay-{idx:06d}.png')
        cv2.imwrite(path, overlay)
        print(f"[SVVisualizerOverlay] Frame {idx} guardado: {path}", flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = SVVisualizerOverlay()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if not node._finalized:
            node._finalize()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
