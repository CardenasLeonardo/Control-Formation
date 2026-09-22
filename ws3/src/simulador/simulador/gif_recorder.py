import json
import os
import shutil
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge
import cv2
import imageio.v2 as imageio

try:
    from multi_robot_interfaces.msg import PVAConstraints
    _TIENE_PVA_MSG = True
except ImportError:
    _TIENE_PVA_MSG = False


class GifRecorder(Node):
    """
    Frames: se escriben a disco de inmediato en el callback (no se bufferean en
    memoria) para que sobrevivan al auto-shutdown (pkill -9) aunque la escritura
    de una simulación larga tome más que el margen de 2s del shutdown.
    El GIF es solo un preview — se arma al final releyendo los PNG ya guardados.
    """

    def __init__(self):

        super().__init__('gif_recorder')

        self.declare_parameter('topico_imagen',   '/overhead_camera/image_raw')
        self.declare_parameter('directorio_guardado',      '')
        self.declare_parameter('gif_name',      'simulacion.gif')
        self.declare_parameter('t_final',       30.0)
        self.declare_parameter('fps',           10.0)
        self.declare_parameter('guardar_frames',   True)
        self.declare_parameter('prefijo_frame',  'frame')
        # Parada por meta alcanzada, en vez de por tiempo fijo
        self.declare_parameter('modo_parada',     'time')   # 'time' | 'goal'
        self.declare_parameter('topico_meta',    '')        # ej. '/robot0/meta_final_alcanzada'
        self.declare_parameter('retardo_parada',    2.0)       # s tras la meta antes de finalizar
        self.declare_parameter('apagado_automatico', False)     # matar la simulación al finalizar
        # El .gif es solo preview — se limita para no reventar RAM/tiempo en
        # simulaciones largas (miles de frames). Los PNG en frames/ no se tocan.
        self.declare_parameter('gif_max_frames', 150)
        self.declare_parameter('gif_width',      480)      # 0 = sin reescalar

        # --- Captura densa + cámara lenta durante momentos críticos,
        # ACELERADO en el resto ---
        # Mientras algún robot reporta en_deadlock=True en /restricciones_pva
        # (está bordeando -- el momento de un cruce/colisión), se captura a
        # 'fps_colision' en vez de 'fps' (más denso, más fluido), y en el
        # ensamblado final esos frames se reproducen 'factor_camara_lenta'
        # veces más lento que tiempo real. El RESTO del video (fuera de
        # cualquier colisión) se reproduce 'factor_normal' veces más rápido
        # que tiempo real (factor_normal < 1.0 acelera; 1.0 = velocidad
        # real, como antes). No hay dos modos de grabación separados: cada
        # frame guarda su propio timestamp real y si se capturó en
        # colisión, y la duración de reproducción se calcula por frame al
        # armar el GIF/video -- nunca se "arrastra" un modo al siguiente
        # tramo, cada frame decide su propia velocidad independientemente.
        self.declare_parameter('detectar_colision',      True)
        self.declare_parameter('topico_pva',             '/restricciones_pva')
        self.declare_parameter('fps_colision',           30.0)
        self.declare_parameter('factor_camara_lenta',    3.0)
        # Default agresivo (10x): con varios robots bordeando de forma
        # intermitente durante toda la corrida, la fracción marcada
        # "colisión" puede superar el 50% del metraje -- un factor tibio
        # (0.5) no alcanza a compensar el efecto de cámara lenta del resto
        # y el video queda MÁS largo que la simulación real, no más corto.
        self.declare_parameter('factor_normal',          0.1)
        # Tiempo (s) que se mantiene el modo colisión tras la última señal
        # de en_deadlock=True, para no parpadear entre modos si el flag
        # oscila tick a tick justo al filo de entrar/salir del bordeo.
        self.declare_parameter('colision_hold',          1.0)
        # Genera un .mp4 (H.264, duración por-frame real) además del .gif,
        # vía ffmpeg -- requiere que el binario esté disponible en PATH.
        self.declare_parameter('generar_video',          True)
        self.declare_parameter('video_name',             '')   # '' = mismo nombre que gif_name

        self.topico_imagen   = str(self.get_parameter('topico_imagen').value)
        self.directorio_guardado      = str(self.get_parameter('directorio_guardado').value) or 'gifs'
        self.gif_name      = str(self.get_parameter('gif_name').value)
        self.t_final       = float(self.get_parameter('t_final').value)
        self.fps           = float(self.get_parameter('fps').value)
        self.guardar_frames   = bool(self.get_parameter('guardar_frames').value)
        self.prefijo_frame  = str(self.get_parameter('prefijo_frame').value)
        self.modo_parada     = str(self.get_parameter('modo_parada').value)
        self.topico_meta    = str(self.get_parameter('topico_meta').value)
        self.retardo_parada    = float(self.get_parameter('retardo_parada').value)
        self.apagado_automatico = bool(self.get_parameter('apagado_automatico').value)
        self.gif_max_frames = int(self.get_parameter('gif_max_frames').value)
        self.gif_width      = int(self.get_parameter('gif_width').value)

        self.detectar_colision   = bool(self.get_parameter('detectar_colision').value)
        self.topico_pva          = str(self.get_parameter('topico_pva').value)
        self.fps_colision        = float(self.get_parameter('fps_colision').value)
        self.factor_camara_lenta = float(self.get_parameter('factor_camara_lenta').value)
        self.factor_normal       = float(self.get_parameter('factor_normal').value)
        self.colision_hold       = float(self.get_parameter('colision_hold').value)
        self.generar_video       = bool(self.get_parameter('generar_video').value)
        video_name_param         = str(self.get_parameter('video_name').value)
        self.video_name = video_name_param or (os.path.splitext(self.gif_name)[0] + '.mp4')

        self.gifs_dir   = os.path.join(self.directorio_guardado, 'gifs')
        self.frames_dir = os.path.join(self.directorio_guardado, 'frames')
        os.makedirs(self.gifs_dir, exist_ok=True)
        os.makedirs(self.frames_dir, exist_ok=True)

        self.bridge         = CvBridge()
        self.frames_buffer  = []   # solo se usa si guardar_frames=False
        self._lock          = threading.Lock()
        self._frame_count   = 0
        self._finalized     = False
        self._goal_seen     = False
        self._min_period    = 1.0 / self.fps
        self._min_period_colision = 1.0 / self.fps_colision
        self._last_capture  = -self._min_period
        self.start_time     = time.time()

        # Timestamp real (s desde start_time) de cada frame guardado, y si
        # ese frame se capturó en modo colisión -- necesario para calcular
        # la duración de reproducción de cada uno al ensamblar GIF/video.
        self._frame_timestamps = []   # [(idx, t_real, en_colision), ...]

        self._en_colision       = False
        self._ultima_colision_t = -1e9   # instante (tiempo real) de la última señal True

        self.create_subscription(Image, self.topico_imagen, self._image_cb, 10)
        self.timer = self.create_timer(0.5, self._check_timing)

        if self.detectar_colision and _TIENE_PVA_MSG:
            self.create_subscription(PVAConstraints, self.topico_pva, self._pva_cb, 20)
        elif self.detectar_colision:
            self.get_logger().warn(
                "detectar_colision=True pero multi_robot_interfaces.msg.PVAConstraints "
                "no está disponible — se ignora la detección, captura a fps fijo"
            )

        if self.modo_parada == 'goal' and self.topico_meta:
            self.create_subscription(Bool, self.topico_meta, self._goal_reached_cb, 10)
            self.get_logger().info(
                f"GIF Recorder — suscrito a {self.topico_imagen}, "
                f"guardando frames en vivo en {self.frames_dir}, "
                f"cierre {self.retardo_parada}s después de {self.topico_meta} "
                f"(t_final={self.t_final}s como respaldo) a {self.fps} fps"
            )
        else:
            self.get_logger().info(
                f"GIF Recorder — suscrito a {self.topico_imagen}, "
                f"guardando frames en vivo en {self.frames_dir}, "
                f"cierre en t={self.t_final}s a {self.fps} fps"
            )

    def _pva_cb(self, msg):
        if not bool(msg.en_deadlock):
            return
        with self._lock:
            self._ultima_colision_t = time.time() - self.start_time
            if not self._en_colision:
                self._en_colision = True
                self.get_logger().info(
                    f"Momento crítico detectado ({msg.id_robot} en bordeo) — "
                    f"capturando a {self.fps_colision} fps"
                )

    def _colision_activa(self, now):
        """True si algún robot reportó en_deadlock=True hace menos de
        colision_hold segundos -- el hold evita parpadear entre modos de
        captura si la señal oscila justo al filo de entrar/salir del
        bordeo (mismo espíritu que margen_direccion en DeadlockV2)."""
        if not self._en_colision:
            return False
        if now - self._ultima_colision_t > self.colision_hold:
            self._en_colision = False
            self.get_logger().info(
                f"Momento crítico terminado — volviendo a {self.fps} fps")
            return False
        return True

    def _image_cb(self, msg):
        with self._lock:
            if self._finalized:
                return

        now = time.time() - self.start_time

        with self._lock:
            en_colision = self._colision_activa(now)
        min_period = self._min_period_colision if en_colision else self._min_period

        if now - self._last_capture < min_period:
            return

        # Sincronización con pva_plotter: el índice de frame SIEMPRE
        # corresponde a idx/fps segundos de tiempo real transcurrido.
        # Si este callback se atrasó (Gazebo bajo carga) y se saltó
        # uno o más períodos, se rellenan repitiendo el último frame
        # ya guardado, para que frame-i de cámara y frame-i del PVA
        # sigan representando el mismo instante — sin esto, el GIF
        # combinado se desincroniza cada vez más con el tiempo. Durante
        # colisión el período es más corto (fps_colision), así que los
        # huecos se cuentan contra ESE período, no el nominal.
        huecos = int((now - self._last_capture) / min_period) - 1
        self._last_capture += min_period * (huecos + 1)

        if self.guardar_frames:
            frame_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with self._lock:
                idx_base = self._frame_count
                self._frame_count += huecos + 1
                for h in range(huecos + 1):
                    self._frame_timestamps.append((idx_base + h, now, en_colision))
            cv2.imwrite(
                os.path.join(self.frames_dir, f"{self.prefijo_frame}-{idx_base}.png"),
                frame_bgr
            )
            if huecos > 0:
                origen = os.path.join(self.frames_dir, f"{self.prefijo_frame}-{idx_base}.png")
                for h in range(1, huecos + 1):
                    destino = os.path.join(self.frames_dir, f"{self.prefijo_frame}-{idx_base + h}.png")
                    shutil.copyfile(origen, destino)
            # Persistencia periódica (no en cada frame -- sería I/O
            # excesivo a 10-30 fps): si apagado_automatico mata el proceso
            # con pkill -9 antes de que finalize() corra, al menos se
            # conserva el registro hasta el último checkpoint.
            if idx_base % 50 == 0:
                self._guardar_timestamps()
        else:
            frame_rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            with self._lock:
                self.frames_buffer.append(frame_rgb)

    def _check_timing(self):
        elapsed = time.time() - self.start_time
        with self._lock:
            finalized = self._finalized
        if not finalized and elapsed >= self.t_final:
            with self._lock:
                self._finalized = True
            self.get_logger().warn(
                f"t_final={self.t_final}s alcanzado sin señal de meta — cerrando por respaldo"
            )
            threading.Thread(target=self.finalize, daemon=True).start()

    def _goal_reached_cb(self, msg):
        if not msg.data:
            return
        with self._lock:
            if self._goal_seen:
                return
            self._goal_seen = True
        self.get_logger().info(
            f"Meta final recibida en {self.topico_meta} — cerrando en {self.retardo_parada}s"
        )
        threading.Timer(self.retardo_parada, self._trigger_finalize).start()

    def _trigger_finalize(self):
        with self._lock:
            if self._finalized:
                return
            self._finalized = True
        self.finalize()

    def _guardar_timestamps(self):
        """Persiste (idx, t_real, en_colision) de cada frame a disco, para
        poder rearmar GIF/video con la duración real de cada uno incluso
        si el proceso muere antes de finalize() (apagado_automatico)."""
        path = os.path.join(self.frames_dir, 'timestamps.json')
        with self._lock:
            data = list(self._frame_timestamps)
        try:
            with open(path, 'w') as f:
                json.dump(data, f)
        except OSError as e:
            self.get_logger().warn(f"No se pudo guardar timestamps.json: {e!r}")

    def _calcular_duraciones(self, indices):
        """Duración de reproducción (s) de cada frame en `indices`, según
        su timestamp real: el intervalo real hasta el SIGUIENTE frame
        capturado, multiplicado por factor_camara_lenta si ese frame se
        tomó en modo colisión, o por factor_normal en caso contrario
        (factor_normal < 1.0 acelera el resto del video; 1.0 = velocidad
        real). El último frame usa 1/fps por defecto (no hay 'siguiente'
        real con el que medir el intervalo)."""
        with self._lock:
            ts = list(self._frame_timestamps)

        if not ts:
            # Sin registro de timestamps (proceso viejo, o detectar_colision
            # deshabilitado): duración fija de siempre, ningún cambio de
            # comportamiento respecto a antes de esta función existir.
            return [1.0 / self.fps for _ in indices]

        por_idx = {idx: (t, colision) for idx, t, colision in ts}
        duraciones = []
        for pos, i in enumerate(indices):
            t_i, colision_i = por_idx.get(i, (None, False))
            if t_i is None:
                duraciones.append(1.0 / self.fps)
                continue
            # Siguiente índice presente en la lista completa de timestamps
            # (no en `indices`, que puede estar submuestreado por
            # gif_max_frames) -- así el intervalo real no se infla al
            # submuestrear.
            siguientes = [t for idx2, t, _ in ts if idx2 > i]
            if siguientes:
                dt = min(siguientes) - t_i
            else:
                dt = 1.0 / self.fps
            dt = max(dt, 1e-3)   # nunca 0 -- imageio/ffmpeg lo rechazan
            factor = self.factor_camara_lenta if colision_i else self.factor_normal
            duraciones.append(max(dt * factor, 1e-3))
        return duraciones

    def finalize(self):
        try:
            if self.guardar_frames:
                with self._lock:
                    n_frames = self._frame_count
                self._guardar_timestamps()
                if n_frames == 0:
                    self.get_logger().warn("No se capturaron frames — revisa que /overhead_camera/image_raw esté publicando")
                else:
                    self.get_logger().info(
                        f"Frames guardados en: {self.frames_dir} "
                        f"({self.prefijo_frame}-0.png .. {self.prefijo_frame}-{n_frames - 1}.png, {n_frames} frames)"
                    )
                    self._build_gif_from_disk(n_frames)
                    if self.generar_video:
                        self._build_video_from_disk(n_frames)
            else:
                with self._lock:
                    frames = list(self.frames_buffer)
                if not frames:
                    self.get_logger().warn("No se capturaron frames — revisa que /overhead_camera/image_raw esté publicando")
                else:
                    self._save_gif(frames)
        except Exception as e:
            # Los frames en disco ya están a salvo — esto solo afecta el .gif de preview
            self.get_logger().error(f"No se pudo armar el GIF de preview: {e!r}")
        finally:
            if self.apagado_automatico:
                threading.Timer(1.0, self._shutdown_all).start()

    def _shutdown_all(self):
        self.get_logger().info("Cerrando simulación automáticamente (apagado_automatico)...")
        subprocess.Popen(
            'pkill -9 -f gzserver; pkill -9 -f gzclient; '
            'pkill -9 -f "ros2 launch"; pkill -9 -f navigate_waypoints_pva; '
            'pkill -9 -f navigate_individual; pkill -9 -f consenso_node; '
            'pkill -9 -f sphere_demo; pkill -9 -f vs_node; '
            'pkill -9 -f "simulador/lib/simulador/aire"; '
            'pkill -9 -f states_plotter; pkill -9 -f pva_plotter; '
            'pkill -9 -f camera_zoom; pkill -9 -f camera_cine; '
            'pkill -9 -f camera_orbit; pkill -9 -f camera_lap_switch; '
            'pkill -9 -f gif_recorder',
            shell=True
        )

    def _build_gif_from_disk(self, n_frames):
        indices = list(range(n_frames))
        if n_frames > self.gif_max_frames:
            step = n_frames / self.gif_max_frames
            indices = sorted({int(i * step) for i in range(self.gif_max_frames)})
            self.get_logger().info(
                f"GIF preview: submuestreando {n_frames} frames a {len(indices)} "
                f"(gif_max_frames={self.gif_max_frames}) — el set completo en "
                f"{self.frames_dir} no se toca"
            )

        # Duración real por frame (cámara lenta en los tramos de
        # colisión) -- calculada ANTES de submuestrear, sobre los índices
        # que efectivamente quedan, así el intervalo entre frames vecinos
        # sigue siendo el real y no el de un frame descartado.
        duraciones = self._calcular_duraciones(indices)

        frames = []
        duraciones_leidas = []
        for i, dur in zip(indices, duraciones):
            frame_path = os.path.join(self.frames_dir, f"{self.prefijo_frame}-{i}.png")
            frame_bgr = cv2.imread(frame_path)
            if frame_bgr is None:
                continue
            if self.gif_width > 0:
                h, w = frame_bgr.shape[:2]
                new_h = max(1, int(h * self.gif_width / w))
                frame_bgr = cv2.resize(frame_bgr, (self.gif_width, new_h), interpolation=cv2.INTER_AREA)
            frames.append(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
            duraciones_leidas.append(dur)
        self._save_gif(frames, duraciones_leidas)

    def _save_gif(self, frames, duraciones=None):
        if not frames:
            self.get_logger().warn("No se pudo armar el GIF: no hay frames legibles")
            return
        path = os.path.join(self.gifs_dir, self.gif_name)
        dur = duraciones if duraciones else (1.0 / self.fps)
        imageio.mimsave(path, frames, duration=dur)
        self.get_logger().info(f"GIF guardado: {path} ({len(frames)} frames)")

    def _build_video_from_disk(self, n_frames):
        """Arma un .mp4 (H.264) desde los PNG en disco vía ffmpeg, con la
        duración REAL de cada frame -- cámara lenta automática en los
        tramos donde hubo colisión (más frames por segundo real +
        reproducción más lenta), velocidad normal en el resto. Usa el
        formato 'concat demuxer' de ffmpeg, que soporta duración por
        archivo de entrada."""
        if shutil.which('ffmpeg') is None:
            self.get_logger().warn(
                "generar_video=True pero 'ffmpeg' no está en PATH — se omite el .mp4"
            )
            return

        indices = list(range(n_frames))
        duraciones = self._calcular_duraciones(indices)

        concat_path = os.path.join(self.frames_dir, 'concat_video.txt')
        lineas = []
        ultimo_valido = None
        for i, dur in zip(indices, duraciones):
            frame_path = os.path.join(self.frames_dir, f"{self.prefijo_frame}-{i}.png")
            if not os.path.exists(frame_path):
                continue
            # Rutas absolutas: ffmpeg resuelve el concat relativo al cwd
            # del proceso, no al del archivo de lista.
            abs_path = os.path.abspath(frame_path)
            lineas.append(f"file '{abs_path}'")
            lineas.append(f"duration {dur:.4f}")
            ultimo_valido = abs_path

        if not lineas or ultimo_valido is None:
            self.get_logger().warn("No se pudo armar el video: no hay frames legibles")
            return

        # El concat demuxer de ffmpeg IGNORA la duration del último
        # archivo listado (solo la usa como pista para el penúltimo) --
        # se repite la última línea 'file' para que sí se respete.
        lineas.append(f"file '{ultimo_valido}'")

        with open(concat_path, 'w') as f:
            f.write('\n'.join(lineas) + '\n')

        video_path = os.path.join(self.gifs_dir, self.video_name)
        cmd = [
            'ffmpeg', '-y', '-f', 'concat', '-safe', '0',
            '-i', concat_path,
            '-vsync', 'vfr',
            '-pix_fmt', 'yuv420p',
            '-vf', 'scale=trunc(iw/2)*2:trunc(ih/2)*2',
            '-movflags', 'faststart',
            video_path,
        ]
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
            if result.returncode == 0:
                self.get_logger().info(f"Video guardado: {video_path}")
            else:
                self.get_logger().error(
                    f"ffmpeg terminó con error ({result.returncode}): "
                    f"{result.stderr[-500:]}"
                )
        except subprocess.TimeoutExpired:
            self.get_logger().error("ffmpeg no terminó a tiempo (120s) — se omite el .mp4")
        except OSError as e:
            self.get_logger().error(f"No se pudo ejecutar ffmpeg: {e!r}")


def main(args=None):

    rclpy.init(args=args)
    node = GifRecorder()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        with node._lock:
            already_finalized = node._finalized
            node._finalized = True
        if not already_finalized:
            node.finalize()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
