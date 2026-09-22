import os
import shutil
import subprocess
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
import imageio.v2 as imageio
import cv2


class GifCombiner(Node):
    """
    Combina, frame a frame, los PNG ya escritos en disco por gif_recorder
    (cámara cenital de Gazebo) y por pva_plotter (evolución del polígono
    FVP) en un tercer GIF: cada frame del resultado es la unión lado a lado
    (hstack) del frame i de la cámara con el frame i de la gráfica PVA, así
    que el GIF final es más ancho, no más alto — misma duración, ambos
    sincronizados por índice.

    Sincronización: ambos nodos capturan al mismo fps y arrancan en el
    mismo TimerAction del launch, así que el frame i de uno corresponde al
    mismo instante (± un frame) que el frame i del otro. Se combina hasta
    min(n_frames_camera, n_frames_pva) — el nodo que capturó menos frames
    manda la duración final.

    Este nodo solo LEE PNGs ya guardados por los otros dos (nunca depende
    de que sigan vivos), así que puede correr con apagado_automatico=True en
    gif_recorder siempre que su propio retardo_parada sea MENOR: debe terminar
    de escribir el GIF combinado antes de que el pkill -9 de gif_recorder
    tire la simulación.
    """

    def __init__(self):

        super().__init__('gif_combiner')

        self.declare_parameter('directorio_guardado',          '')
        self.declare_parameter('directorio_frames_camara', '')   # default: directorio_guardado/frames
        self.declare_parameter('prefijo_frame_camara', 'frame')
        self.declare_parameter('directorio_frames_pva',    '')   # default: directorio_guardado/pva_evolution/frames
        self.declare_parameter('gif_name',          'combined.gif')
        self.declare_parameter('fps',               10.0)
        self.declare_parameter('gif_max_frames',    150)

        self.declare_parameter('modo_parada',   'time')   # 'time' | 'goal'
        self.declare_parameter('topico_meta',  '')
        self.declare_parameter('retardo_parada',  1.0)      # DEBE ser < retardo_parada de gif_recorder
        self.declare_parameter('t_final',     90.0)
        self.declare_parameter('generar_video', True)
        self.declare_parameter('video_name',    '')   # '' = mismo nombre que gif_name

        directorio_guardado = self.get_parameter('directorio_guardado').value or 'figuras/gif_combiner'
        self.directorio_guardado = directorio_guardado
        self.gifs_dir = os.path.join(directorio_guardado, 'gifs')
        os.makedirs(self.gifs_dir, exist_ok=True)

        cam_dir = self.get_parameter('directorio_frames_camara').value
        self.directorio_frames_camara = cam_dir or os.path.join(directorio_guardado, 'frames')
        self.prefijo_frame_camara = str(self.get_parameter('prefijo_frame_camara').value)

        pva_dir = self.get_parameter('directorio_frames_pva').value
        self.directorio_frames_pva = pva_dir or os.path.join(directorio_guardado, 'pva_evolution', 'frames')

        self.gif_name       = str(self.get_parameter('gif_name').value)
        self.fps             = float(self.get_parameter('fps').value)
        self.gif_max_frames  = int(self.get_parameter('gif_max_frames').value)
        self.generar_video   = bool(self.get_parameter('generar_video').value)
        video_name_param     = str(self.get_parameter('video_name').value)
        self.video_name = video_name_param or (os.path.splitext(self.gif_name)[0] + '.mp4')

        self.modo_parada  = str(self.get_parameter('modo_parada').value)
        self.topico_meta = str(self.get_parameter('topico_meta').value)
        self.retardo_parada = float(self.get_parameter('retardo_parada').value)
        self.t_final    = float(self.get_parameter('t_final').value)

        self._lock       = threading.Lock()
        self._finalized   = False
        self._goal_seen    = False
        self._start_time  = time.time()

        if self.modo_parada == 'goal' and self.topico_meta:
            self.create_subscription(Bool, self.topico_meta, self._goal_reached_cb, 10)
            self.get_logger().info(
                f"GIF Combiner — esperando {self.topico_meta}, "
                f"combinará {self.retardo_parada}s después (t_final={self.t_final}s como respaldo)"
            )
        else:
            self.create_timer(self.t_final, self._trigger_finalize)
            self.get_logger().info(f"GIF Combiner — combinará a t={self.t_final}s")

        # Respaldo de seguridad incondicional, por si modo_parada='goal' pero
        # la meta nunca llega (deadlock real) — no depende del timer de arriba.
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
            f"GIF Combiner — meta recibida, combinando en {self.retardo_parada}s"
        )
        threading.Timer(self.retardo_parada, self._trigger_finalize).start()

    def _trigger_finalize(self):
        with self._lock:
            if self._finalized:
                return
            self._finalized = True
        self._combine()

    # --------------------------------------------------

    def _combine(self):
        n_cam = self._count_frames(self.directorio_frames_camara, self.prefijo_frame_camara)
        n_pva = self._count_frames(self.directorio_frames_pva, 'frame')

        if n_cam == 0 or n_pva == 0:
            self.get_logger().warn(
                f"GIF Combiner — no hay frames para combinar "
                f"(cámara={n_cam}, pva={n_pva}); revisa que ambos nodos "
                f"hayan terminado de escribir en disco"
            )
            return

        n = min(n_cam, n_pva)
        indices = range(n)
        if n > self.gif_max_frames:
            step = n / self.gif_max_frames
            indices = sorted({int(i * step) for i in range(self.gif_max_frames)})

        frames = []
        for i in indices:
            cam_path = os.path.join(self.directorio_frames_camara, f"{self.prefijo_frame_camara}-{i}.png")
            pva_path = os.path.join(self.directorio_frames_pva, f"frame-{i}.png")

            cam = cv2.imread(cam_path)
            pva = cv2.imread(pva_path)
            if cam is None or pva is None:
                continue

            # Misma altura antes de pegar lado a lado — se escala el más
            # bajo de los dos, sin recortar contenido.
            h = max(cam.shape[0], pva.shape[0])
            cam = self._resize_to_height(cam, h)
            pva = self._resize_to_height(pva, h)

            combined = np.hstack([cam, pva])
            frames.append(cv2.cvtColor(combined, cv2.COLOR_BGR2RGB))

        if not frames:
            self.get_logger().warn("GIF Combiner — no se pudo armar el GIF: no hay pares de frames legibles")
            return

        path = os.path.join(self.gifs_dir, self.gif_name)
        imageio.mimsave(path, frames, duration=1.0 / self.fps)
        self.get_logger().info(
            f"GIF combinado guardado: {path} "
            f"({len(frames)} frames, cámara={n_cam} pva={n_pva})"
        )

        if self.generar_video:
            self._build_video(list(indices))

    def _build_video(self, indices):
        """Arma un .mp4 (H.264) desde el MISMO GIF combinado recién
        guardado -- más simple que reconstruir el concat frame a frame
        (ya están unidos), y evita reabrir los PNG individuales."""
        if shutil.which('ffmpeg') is None:
            self.get_logger().warn(
                "generar_video=True pero 'ffmpeg' no está en PATH — se omite el .mp4"
            )
            return

        gif_path = os.path.join(self.gifs_dir, self.gif_name)
        video_path = os.path.join(self.gifs_dir, self.video_name)
        cmd = [
            'ffmpeg', '-y', '-i', gif_path,
            '-pix_fmt', 'yuv420p',
            '-vf', 'scale=trunc(iw/2)*2:trunc(ih/2)*2',
            '-movflags', 'faststart',
            video_path,
        ]
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
            if result.returncode == 0:
                self.get_logger().info(f"Video combinado guardado: {video_path}")
            else:
                self.get_logger().error(
                    f"ffmpeg terminó con error ({result.returncode}): "
                    f"{result.stderr[-500:]}"
                )
        except subprocess.TimeoutExpired:
            self.get_logger().error("ffmpeg no terminó a tiempo (120s) — se omite el .mp4")
        except OSError as e:
            self.get_logger().error(f"No se pudo ejecutar ffmpeg: {e!r}")

    @staticmethod
    def _resize_to_height(img, h):
        if img.shape[0] == h:
            return img
        new_w = max(1, int(img.shape[1] * h / img.shape[0]))
        return cv2.resize(img, (new_w, h), interpolation=cv2.INTER_AREA)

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
    node = GifCombiner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Ctrl+C: combinar con lo que gif_recorder/pva_plotter ya
        # hayan terminado de escribir en disco hasta este instante,
        # en vez de morir sin armar el GIF combinado. El Ctrl+C llega
        # a los 3 nodos casi al mismo tiempo -- un margen chico evita
        # combinar mientras los otros dos todavía están escribiendo
        # su último PNG (peor caso sin esto: solo se pierde el último
        # frame parcial, _count_frames ya cuenta lo que hay en disco).
        node.get_logger().info("Ctrl+C recibido — esperando escritura final y combinando...")
        time.sleep(1.0)
        node._trigger_finalize()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
