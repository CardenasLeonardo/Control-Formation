import os
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
import imageio.v2 as imageio
import cv2


class MultiGifCombiner(Node):
    """
    Ensambla VARIAS carpetas de PNG ya escritas en disco por otros nodos
    (varias instancias de gif_recorder, pva_plotter, ...) en un solo GIF.

    Dos familias de layout:

    A) SIMULTÁNEO (frame a frame, por índice) — 'hstack' | 'vstack' | 'grid':
       cada frame del resultado combina el frame i de todas las fuentes
       pegándolos lado a lado / apilados / en rejilla. El GIF resultante
       tiene la misma duración; muestra todas las vistas a la vez.

    B) SECUENCIAL (una toma tras otra) — 'secuencia':
       primero TODOS los frames de la fuente 1, luego TODOS los de la
       fuente 2, etc. Las cámaras graban a la vez durante la simulación,
       pero el Giffinal las concatena en el tiempo, como un video que
       corta de una toma a la otra. El GIF resultante dura la suma de las
       fuentes y conserva la resolución de una sola vista.

    Parámetros:
      - fuentes_dirs     : carpetas de frames (una por vista), en el orden
                           en que deben aparecer.
      - fuentes_prefijos : prefijo de archivo por carpeta (default 'frame';
                           una sola entrada se aplica a todas).
      - layout           : ver arriba.
      - celda_ancho / celda_alto : tamaño al que se normaliza cada vista
                           (0 = máximo observado entre las fuentes). En modo
                           'secuencia' es el tamaño único del GIF.

    Solo LEE PNGs ya guardados: nunca depende de que los otros nodos sigan
    vivos. Su retardo_parada debe ser MENOR que el de gif_recorder para
    terminar de escribir antes del pkill -9 del apagado automático.
    """

    def __init__(self):

        super().__init__('multi_gif_combiner')

        self.declare_parameter('directorio_guardado', '')
        self.declare_parameter('fuentes_dirs', [''])
        self.declare_parameter('fuentes_prefijos', ['frame'])
        self.declare_parameter('gif_name', 'multicam.gif')
        self.declare_parameter('fps', 10.0)
        self.declare_parameter('gif_max_frames', 150)
        self.declare_parameter('layout', 'secuencia')     # secuencia | hstack | vstack | grid
        self.declare_parameter('celda_ancho', 0)
        self.declare_parameter('celda_alto', 0)
        self.declare_parameter('color_relleno', [0, 0, 0])  # BGR para huecos del grid

        self.declare_parameter('modo_parada', 'time')      # time | goal
        self.declare_parameter('topico_meta', '')
        self.declare_parameter('retardo_parada', 1.0)      # < retardo_parada de gif_recorder
        self.declare_parameter('t_final', 90.0)

        directorio_guardado = self.get_parameter('directorio_guardado').value or 'figuras/multi_gif_combiner'
        self.directorio_guardado = directorio_guardado
        self.gifs_dir = os.path.join(directorio_guardado, 'gifs')
        os.makedirs(self.gifs_dir, exist_ok=True)

        raw_dirs = [d for d in self.get_parameter('fuentes_dirs').value if d]
        # Rutas relativas se resuelven contra directorio_guardado.
        self.fuentes_dirs = [
            d if os.path.isabs(d) else os.path.join(directorio_guardado, d)
            for d in raw_dirs
        ]
        prefs = list(self.get_parameter('fuentes_prefijos').value)
        if len(prefs) == 1:
            prefs = prefs * len(self.fuentes_dirs)
        self.fuentes_prefijos = prefs

        self.gif_name        = str(self.get_parameter('gif_name').value)
        self.fps             = float(self.get_parameter('fps').value)
        self.gif_max_frames  = int(self.get_parameter('gif_max_frames').value)
        self.layout          = str(self.get_parameter('layout').value)
        self.celda_ancho     = int(self.get_parameter('celda_ancho').value)
        self.celda_alto      = int(self.get_parameter('celda_alto').value)
        self.color_relleno   = tuple(int(c) for c in self.get_parameter('color_relleno').value)

        self.modo_parada  = str(self.get_parameter('modo_parada').value)
        self.topico_meta  = str(self.get_parameter('topico_meta').value)
        self.retardo_parada = float(self.get_parameter('retardo_parada').value)
        self.t_final      = float(self.get_parameter('t_final').value)

        self._lock      = threading.Lock()
        self._finalized = False
        self._goal_seen = False
        self._start_time = time.time()

        if not self.fuentes_dirs:
            self.get_logger().error("MultiGifCombiner — 'fuentes_dirs' vacío, nada que combinar")

        if self.modo_parada == 'goal' and self.topico_meta:
            self.create_subscription(Bool, self.topico_meta, self._goal_reached_cb, 10)
            self.get_logger().info(
                f"MultiGifCombiner — esperando {self.topico_meta}, combinará "
                f"{self.retardo_parada}s después (t_final={self.t_final}s como respaldo); "
                f"{len(self.fuentes_dirs)} fuentes, layout={self.layout}"
            )
        else:
            self.create_timer(self.t_final, self._trigger_finalize)
            self.get_logger().info(
                f"MultiGifCombiner — combinará a t={self.t_final}s; "
                f"{len(self.fuentes_dirs)} fuentes, layout={self.layout}"
            )

        # Respaldo incondicional por si la meta nunca llega.
        threading.Timer(self.t_final, self._trigger_finalize).start()

    # --------------------------------------------------
    def _goal_reached_cb(self, msg):
        if not msg.data:
            return
        with self._lock:
            if self._goal_seen:
                return
            self._goal_seen = True
        self.get_logger().info(
            f"MultiGifCombiner — meta recibida, combinando en {self.retardo_parada}s")
        threading.Timer(self.retardo_parada, self._trigger_finalize).start()

    def _trigger_finalize(self):
        with self._lock:
            if self._finalized:
                return
            self._finalized = True
        self._combine()

    # --------------------------------------------------
    def _combine(self):
        counts = [
            self._count_frames(d, p)
            for d, p in zip(self.fuentes_dirs, self.fuentes_prefijos)
        ]
        for d, c in zip(self.fuentes_dirs, counts):
            self.get_logger().info(f"MultiGifCombiner — {c} frames en {d}")

        vivos = [(d, p, c) for d, p, c in
                 zip(self.fuentes_dirs, self.fuentes_prefijos, counts) if c > 0]
        if len(vivos) < 1:
            self.get_logger().warn("MultiGifCombiner — ninguna fuente tiene frames; nada que combinar")
            return
        if len(vivos) < len(self.fuentes_dirs):
            self.get_logger().warn(
                f"MultiGifCombiner — solo {len(vivos)}/{len(self.fuentes_dirs)} "
                f"fuentes con frames; se combinan esas")

        # Tamaño de celda: si no se fijó, usar el máximo observado leyendo
        # el primer frame de cada fuente.
        cw, ch = self.celda_ancho, self.celda_alto
        if cw <= 0 or ch <= 0:
            for d, p, _ in vivos:
                img = cv2.imread(os.path.join(d, f"{p}-0.png"))
                if img is None:
                    continue
                ch = max(ch, img.shape[0])
                cw = max(cw, img.shape[1])
        if cw <= 0 or ch <= 0:
            self.get_logger().warn("MultiGifCombiner — no se pudo leer ningún frame-0")
            return

        if self.layout == 'secuencia':
            frames = self._build_secuencia(vivos, cw, ch)
        else:
            frames = self._build_simultaneo(vivos, cw, ch)

        if not frames:
            self.get_logger().warn("MultiGifCombiner — no se pudo armar el GIF: sin frames legibles")
            return

        path = os.path.join(self.gifs_dir, self.gif_name)
        imageio.mimsave(path, frames, duration=1.0 / self.fps)
        self.get_logger().info(
            f"Super GIF guardado: {path} ({len(frames)} frames, "
            f"{len(vivos)} vistas, layout={self.layout})")

    # --------------------------------------------------
    def _build_simultaneo(self, vivos, cw, ch):
        """Frame i = frame i de todas las fuentes, compuesto lado a lado /
        apilado / en rejilla. Duración = min(n_frames)."""
        n = min(c for _, _, c in vivos)
        indices = range(n)
        if n > self.gif_max_frames:
            step = n / self.gif_max_frames
            indices = sorted({int(i * step) for i in range(self.gif_max_frames)})

        frames = []
        for i in indices:
            celdas = []
            falto = False
            for d, p, _ in vivos:
                img = cv2.imread(os.path.join(d, f"{p}-{i}.png"))
                if img is None:
                    falto = True
                    break
                celdas.append(self._fit(img, cw, ch))
            if falto:
                continue
            frame = self._compose(celdas, cw, ch)
            frames.append(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        return frames

    def _build_secuencia(self, vivos, cw, ch):
        """Todos los frames de la fuente 1, luego los de la 2, etc. — una
        toma tras otra. Duración = suma de las fuentes. Cada frame se ajusta
        a cw x ch para que el GIF tenga resolución única."""
        # Reparto del presupuesto de frames entre las fuentes, proporcional
        # a cuántos frames tiene cada una (así una toma corta no se come
        # todo el submuestreo).
        total = sum(c for _, _, c in vivos)
        presupuesto = min(total, self.gif_max_frames)

        frames = []
        for d, p, c in vivos:
            cuota = max(1, round(presupuesto * c / total)) if total else c
            if c > cuota:
                step = c / cuota
                idxs = sorted({int(k * step) for k in range(cuota)})
            else:
                idxs = range(c)
            for i in idxs:
                img = cv2.imread(os.path.join(d, f"{p}-{i}.png"))
                if img is None:
                    continue
                frame = self._fit(img, cw, ch)
                frames.append(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        return frames

    # --------------------------------------------------
    def _fit(self, img, cw, ch):
        """Escala img para caber en cw x ch conservando proporción, y la
        centra sobre un lienzo de relleno de ese tamaño exacto."""
        h, w = img.shape[:2]
        s = min(cw / w, ch / h)
        nw, nh = max(1, int(w * s)), max(1, int(h * s))
        img_r = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA)
        lienzo = np.full((ch, cw, 3), self.color_relleno, dtype=np.uint8)
        y0 = (ch - nh) // 2
        x0 = (cw - nw) // 2
        lienzo[y0:y0 + nh, x0:x0 + nw] = img_r
        return lienzo

    def _compose(self, celdas, cw, ch):
        k = len(celdas)
        if self.layout == 'vstack':
            return np.vstack(celdas)
        if self.layout == 'grid':
            cols = int(math.ceil(math.sqrt(k)))
            rows = int(math.ceil(k / cols))
            relleno = np.full((ch, cw, 3), self.color_relleno, dtype=np.uint8)
            filas = []
            for r in range(rows):
                fila = []
                for c in range(cols):
                    idx = r * cols + c
                    fila.append(celdas[idx] if idx < k else relleno)
                filas.append(np.hstack(fila))
            return np.vstack(filas)
        # default: hstack
        return np.hstack(celdas)

    @staticmethod
    def _count_frames(frames_dir, prefix):
        if not os.path.isdir(frames_dir):
            return 0
        n = 0
        while os.path.exists(os.path.join(frames_dir, f"{prefix}-{n}.png")):
            n += 1
        return n


def main(args=None):
    rclpy.init(args=args)
    node = MultiGifCombiner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Ctrl+C recibido — esperando escritura final y combinando...")
        time.sleep(1.0)
        node._trigger_finalize()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
