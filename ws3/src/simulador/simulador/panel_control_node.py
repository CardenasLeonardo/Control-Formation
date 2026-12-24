#!/usr/bin/env python3
"""Panel de control tipo LabVIEW, una sola ventana con 2 pantallas (T-287,
reemplaza la primera entrega de T-285 de ventana única de solo monitoreo).

UN SOLO COMANDO para todo:
    ros2 run simulador panel_control

Requiere que el entorno ROS 2 ya esté sourced en la terminal donde se
ejecuta este comando (`source /opt/ros/humble/setup.bash && source
install/setup.bash`), porque el panel LANZA `ros2 launch` como subproceso
heredando ese mismo entorno (ver Pantalla 1, botón "Lanzar").

PANTALLA 1 — Configuración (antes de Gazebo):
  - Campo N robots (como T-285).
  - Selector de formación inicial (V / Hexágono / Línea, T-284).
  - Selector de escenario (T-308): "Solo formación" (de siempre, un
    mando) o "Formación + robot intruso" (T-306/T-307, segundo mando por
    /joy2 puerto 9002). Al elegir "Formación + robot intruso", el panel
    arranca de inmediato un SEGUNDO puente_mando propio (mismo mecanismo
    que el primero, ver más abajo) para que el segundo mando navegue y
    funcione desde antes de lanzar; al volver a "Solo formación" ese
    segundo puente se detiene. Se guarda en el mismo YAML que n_robots/
    formación.
  - Botón "Lanzar": guarda los tres al YAML y lanza
    `ros2 launch simulador <launch del escenario elegido>
     con_puente_mando:=false` como subprocess.Popen (vs_formacion_joystick
     .launch.py para "Solo formación", vs_formacion_dos_mandos.launch.py
     para el otro), porque ESTE panel ya tiene su(s) propio(s)
    puente(s)_mando corriendo desde que se abrió o se eligió el escenario
    (ver mecanismo de mando más abajo) — así nunca hay dos procesos
    escuchando el mismo puerto UDP a la vez. Tras lanzar, cambia a
    Pantalla 2 sin matar el subproceso de Gazebo.
  - Navegación con mando SOLO en esta pantalla: D-pad arriba/abajo (o
    stick izquierdo vertical, como respaldo si el mando no reporta el
    D-pad) mueve el cursor entre las casillas; D-pad izquierda/derecha
    también cambia de casilla; botón A entra a editar la casilla
    resaltada (arriba/abajo cambia su valor), A de nuevo confirma y B
    cancela la edición. Sobre "Lanzar", A lo activa directamente. La
    casilla activa se marca con borde y fondo de color (turquesa
    navegando, ámbar editando) y una píldora de estado indica si llega
    /joy, para que el mando se pueda usar sin mirar la terminal.

  Mecanismo de mando-antes-de-lanzar elegido: el panel lanza su PROPIO
  subproceso `ros2 run simulador puente_mando` en cuanto arranca (antes de
  que exista ningún ros2 launch), para poder leer /joy y navegar la
  Pantalla 1 con el mando desde el primer instante. Al presionar
  "Lanzar", ese puente_mando propio se termina (SIGTERM) y el launch
  completo arranca con con_puente_mando:=false, que crea su propio
  puente_mando (mismo puerto 9001, ya libre). Limitación: hay un hueco de
  medio segundo aproximadamente entre que se mata el puente propio y que
  el launch crea el suyo, durante el cual el mando no envía datos a
  ningún lado (mando_xinput.ps1 en Windows sigue enviando igual, solo que
  nadie escucha ese instante; no se pierde nada salvo esos paquetes).

PANTALLA 2 — Indicadores en vivo (igual que T-285): solo lectura, SIN
  control por mando (decisión de Leona: el mando solo navega Pantalla 1).

Cierre del panel con Gazebo corriendo: se pregunta confirmación antes de
terminar el subproceso de `ros2 launch` (opción seleccionada, la más
segura, para no perder una simulación en curso por accidente). Si Leona
confirma que sí, se envía SIGTERM al proceso del launch (que a su vez
termina sus nodos hijos); si no confirma, el panel se cierra y dicho proceso queda vivo e independiente,
igual que si Leona lo hubiera lanzado
ella misma en una terminal aparte.

Apariencia: cabecera con el logotipo de Cinvestav (imagen incluida en el
paquete, ver simulador/assets/cinvestav.png), tarjetas y píldora de estado
con la paleta institucional (turquesa #00928c). El logo se busca en
share/simulador/assets y, como respaldo, junto a este mismo módulo; si no
se encuentra o Tk no puede leerlo, la cabecera muestra el texto
"Cinvestav" y el panel funciona igual.
"""
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32, Int32
from multi_robot_interfaces.msg import RobotState

from simulador.config_panel import (
    leer_n_robots, leer_formacion_inicial, leer_escenario,
    escribir_configuracion,
    N_ROBOTS_DEFAULT, FORMACION_INICIAL_DEFAULT, ESCENARIO_DEFAULT)

try:
    import tkinter as tk
    from tkinter import ttk, messagebox
except ImportError:
    tk = None


FORMACIONES = {0: 'V', 1: 'Hexágono', 2: 'Línea'}
# T-308: escenario a lanzar — 0 = solo formación (launch/mando de siempre),
# 1 = formación + robot intruso (T-306/T-307, segundo mando/puente).
ESCENARIOS = {0: 'Solo formación', 1: 'Formación + robot intruso'}
LAUNCH_POR_ESCENARIO = {
    0: 'vs_formacion_joystick.launch.py',
    1: 'vs_formacion_dos_mandos.launch.py',
}
NOMBRE_LAUNCH = LAUNCH_POR_ESCENARIO[0]   # compatibilidad: default de siempre
PUERTO_MANDO_INTRUSO = 9002
# Orden de ejes/botones del driver 'joy' para un mando Xbox, que es el que
# replica scripts/mando_xinput.ps1 (ver puente_mando_node.py):
# ejes 0..7 = lx, ly, rx, ry, lt, rt, dpad_x, dpad_y; botones 0.. = A, B, X...
EJE_STICK_X = 0
EJE_STICK_Y = 1
EJE_DPAD_X = 6
EJE_DPAD_Y = 7
BOTON_A = 0
BOTON_B = 1
UMBRAL_DIRECCION = 0.5   # D-pad digital en {-1,0,1}; el stick necesita umbral

ETIQUETAS_CASILLA = {
    'n_robots': 'Número de robots',
    'formacion': 'Formación inicial',
    'escenario': 'Escenario',
    'lanzar': 'Lanzar',
}

# --- Identidad visual (turquesa del emblema Cinvestav) ----------------
TEAL = '#00928c'
TEAL_OSCURO = '#006b66'
TEAL_CLARO = '#e6f4f3'
AMBAR = '#d98300'
AMBAR_CLARO = '#fdf3e2'
VERDE = '#1e9e5a'
FONDO = '#eef2f2'
TARJETA = '#ffffff'
TEXTO = '#1f2d2e'
TEXTO_SUAVE = '#5b6b6c'
BORDE = '#dbe3e3'
FUENTE = 'DejaVu Sans'
NOMBRE_ARCHIVO_LOGO = 'cinvestav.png'


def _flanco_subida(valor, umbral=UMBRAL_DIRECCION):
    """True si |valor| supera el umbral (D-pad presionado en esa dirección).
    El D-pad llega digital en {-1,0,1}: el umbral solo distingue 'presionado'
    de ruido de línea base, no hace falta zona muerta proporcional."""
    return valor > umbral, valor < -umbral   # (arriba, abajo)


def leer_direccion(axes):
    """Direcciones activas en esta lectura del mando:
    (arriba, abajo, derecha, izquierda).

    Combina el D-pad (ejes 6/7) con el stick izquierdo (ejes 0/1): el stick
    solo se usa cuando el D-pad no marca nada en ese eje, de modo que un
    mando que no reporte el D-pad como ejes (o que lo reporte distinto)
    igual sirve para navegar el panel. Si hay componente vertical, se
    ignora la horizontal, para que un empuje en diagonal no cambie dos
    veces de casilla.

    Función pura (sin Tk ni ROS) para poder probarla sola.
    """
    def eje(indice):
        return axes[indice] if len(axes) > indice else 0.0

    vertical = eje(EJE_DPAD_Y)
    if abs(vertical) <= UMBRAL_DIRECCION:
        vertical = eje(EJE_STICK_Y)
    horizontal = eje(EJE_DPAD_X)
    if abs(horizontal) <= UMBRAL_DIRECCION:
        horizontal = eje(EJE_STICK_X)

    arriba, abajo = _flanco_subida(vertical)
    derecha, izquierda = _flanco_subida(horizontal)
    if arriba or abajo:
        derecha = izquierda = False
    return arriba, abajo, derecha, izquierda


def ruta_logo():
    """Ruta del logotipo Cinvestav incluido en el paquete, o None si no
    está instalado. Se prueba primero el share de ROS (caso normal de
    `ros2 run`) y luego junto al módulo (ejecución desde el árbol de
    fuentes, sin pasar por colcon build)."""
    candidatas = []
    try:
        from ament_index_python.packages import get_package_share_directory
        candidatas.append(os.path.join(
            get_package_share_directory('simulador'), 'assets',
            NOMBRE_ARCHIVO_LOGO))
    except Exception:
        pass
    candidatas.append(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'assets',
        NOMBRE_ARCHIVO_LOGO))
    for ruta in candidatas:
        if os.path.isfile(ruta):
            return ruta
    return None


class NavegacionPanel:
    """Máquina de estados de la navegación con mando de la Pantalla 1
    (T-297), sin ninguna dependencia de Tkinter ni de ROS: arriba/abajo
    mueve el cursor entre casillas; botón A entra a "editar" la casilla
    bajo el cursor; en modo editar, arriba/abajo cambia el valor de esa
    casilla; botón A de nuevo confirma y vuelve a modo navegar.

    'casillas' es una lista de nombres (en el orden en que se navegan).
    'incrementar'/'decrementar' son callables(nombre_casilla) -> None que
    aplican el cambio real (p. ej. sobre las variables de Tkinter); esta
    clase no conoce ni necesita conocer la UI."""

    NAVEGANDO = 'navegando'
    EDITANDO = 'editando'

    def __init__(self, casillas, incrementar, decrementar):
        if not casillas:
            raise ValueError('NavegacionPanel necesita al menos una casilla')
        self.casillas = list(casillas)
        self._incrementar = incrementar
        self._decrementar = decrementar
        self.estado = self.NAVEGANDO
        self.indice = 0

    @property
    def casilla_actual(self):
        return self.casillas[self.indice]

    def mover(self, delta):
        """Arriba (delta=+1) / abajo (delta=-1) del D-pad, ya como flanco
        (llamar solo una vez por pulsación, no por tick con el botón
        sostenido)."""
        if self.estado == self.NAVEGANDO:
            self.indice = (self.indice - delta) % len(self.casillas)
        else:
            if delta > 0:
                self._incrementar(self.casilla_actual)
            else:
                self._decrementar(self.casilla_actual)

    def confirmar(self):
        """Botón A, ya como flanco. Alterna NAVEGANDO <-> EDITANDO."""
        if self.estado == self.NAVEGANDO:
            self.estado = self.EDITANDO
        else:
            self.estado = self.NAVEGANDO


class PanelControlNode(Node):
    """Parte ROS: suscriptores pasivos de la Pantalla 2 + lectura de /joy
    para la navegación de la Pantalla 1. No publica ningún tópico de
    control: el mando solo decide qué widget tiene el foco en esta UI."""

    def __init__(self):
        super().__init__('panel_control')

        self.declare_parameter('topico_vmax_centroide', '/vmax_centroide_efectivo')
        self.declare_parameter('topico_vmax_robot', '/vmax_robot')
        self.declare_parameter('topico_formacion_index', '/formacion_index')
        self.declare_parameter('topico_estados_grafica', '/estados_robots_grafica')
        # T-310: velocidad lineal/angular efectiva del robot intruso
        # (T-306/T-309), solo relevantes cuando el escenario incluye al
        # intruso; se suscribe siempre (barato, un Float32 esporádico) y la
        # UI decide si mostrarlas según el escenario elegido en el panel.
        self.declare_parameter('topico_vmax_intruso', '/vmax_intruso')
        self.declare_parameter('topico_wmax_intruso', '/wmax_intruso')
        self.declare_parameter('timeout_robots', 2.0)

        g = lambda n: self.get_parameter(n).value

        self.vmax_centroide = None
        self.vmax_robot = None
        self.vmax_intruso = None
        self.wmax_intruso = None
        self.formacion_index = None
        self._robots_vistos = {}
        self.timeout_robots = float(g('timeout_robots'))

        # Estado del mando para la navegación de Pantalla 1, consultado por
        # la UI (no dispara acciones por sí solo: evita auto-repetición
        # descontrolada con flancos, ver PanelUI._poll_mando).
        self.ejes = []
        self.dpad_y = 0.0
        self.boton_a = 0
        self.boton_b = 0
        self._t_ultimo_joy = None

        self.create_subscription(
            Float32, str(g('topico_vmax_centroide')), self._on_vmax_centroide, 10)
        self.create_subscription(
            Float32, str(g('topico_vmax_robot')), self._on_vmax_robot, 10)
        self.create_subscription(
            Float32, str(g('topico_vmax_intruso')), self._on_vmax_intruso, 10)
        self.create_subscription(
            Float32, str(g('topico_wmax_intruso')), self._on_wmax_intruso, 10)
        self.create_subscription(
            Int32, str(g('topico_formacion_index')), self._on_formacion, 10)
        self.create_subscription(
            RobotState, str(g('topico_estados_grafica')), self._on_estado_robot, 10)
        self.create_subscription(Joy, '/joy', self._on_joy, 10)

        self.get_logger().info('panel_control — nodo ROS del panel iniciado')

    def _on_vmax_centroide(self, msg):
        self.vmax_centroide = float(msg.data)

    def _on_vmax_robot(self, msg):
        self.vmax_robot = float(msg.data)

    def _on_vmax_intruso(self, msg):
        self.vmax_intruso = float(msg.data)

    def _on_wmax_intruso(self, msg):
        self.wmax_intruso = float(msg.data)

    def _on_formacion(self, msg):
        self.formacion_index = int(msg.data)

    def _on_estado_robot(self, msg):
        self._robots_vistos[msg.id_robot] = time.monotonic()

    def _on_joy(self, msg):
        axes = msg.axes
        botones = msg.buttons
        self.ejes = list(axes)
        self.dpad_y = axes[EJE_DPAD_Y] if len(axes) > EJE_DPAD_Y else 0.0
        self.boton_a = botones[BOTON_A] if len(botones) > BOTON_A else 0
        self.boton_b = botones[BOTON_B] if len(botones) > BOTON_B else 0
        self._t_ultimo_joy = time.monotonic()

    def segundos_desde_joy(self):
        """Segundos desde el último mensaje de /joy, o None si no llegó
        ninguno todavía. Lo usa la UI para avisar si el mando no está
        llegando (puente o mando_xinput.ps1 sin correr, IP equivocada)."""
        if self._t_ultimo_joy is None:
            return None
        return time.monotonic() - self._t_ultimo_joy

    def contar_robots_activos(self):
        ahora = time.monotonic()
        return sum(1 for t in self._robots_vistos.values()
                  if ahora - t <= self.timeout_robots)


class GestorLanzamiento:
    """Encapsula los subprocesos (puente(s)_mando propio(s) y ros2 launch),
    sin nada de Tkinter, para poder probar la lógica de arranque/parada sin
    abrir ninguna ventana (se inyecta un 'popen' falso en las pruebas).

    T-308: el escenario elegido en la UI decide (a) qué launch corre
    'lanzar_simulacion' y (b) si además de iniciar_puente_propio() (mando
    de la formación, puerto 9001, igual que siempre) hace falta un SEGUNDO
    puente propio para el mando del robot intruso (puerto 9002,
    publicando /joy2) ANTES de lanzar — mismo mecanismo que el puente de
    la formación, para poder usar el segundo mando desde el primer
    instante. Si el escenario es 'solo formación', ese segundo puente
    nunca se inicia."""

    def __init__(self, popen=subprocess.Popen):
        self._popen = popen
        self.proc_puente = None
        self.proc_puente_intruso = None
        self.proc_launch = None

    def iniciar_puente_propio(self, puerto=9001):
        self.proc_puente = self._popen(
            ['ros2', 'run', 'simulador', 'puente_mando',
             '--ros-args', '-p', f'puerto:={puerto}'])

    def iniciar_puente_intruso(self, puerto=PUERTO_MANDO_INTRUSO,
                               topico_salida='/joy2'):
        self.proc_puente_intruso = self._popen(
            ['ros2', 'run', 'simulador', 'puente_mando',
             '--ros-args', '-p', f'puerto:={puerto}',
             '-p', f'topico_salida:={topico_salida}'])

    def _terminar(self, proc, timeout=3.0):
        if proc is None or proc.poll() is not None:
            return
        proc.send_signal(signal.SIGTERM)
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            proc.kill()

    def lanzar_simulacion(self, escenario=0):
        """Mata el/los puente(s) propio(s) y arranca el launch del
        escenario elegido con con_puente_mando:=false, en ese orden, para
        no duplicar el bind de ningún puerto UDP."""
        self._terminar(self.proc_puente)
        self.proc_puente = None
        self._terminar(self.proc_puente_intruso)
        self.proc_puente_intruso = None
        nombre_launch = LAUNCH_POR_ESCENARIO.get(escenario, NOMBRE_LAUNCH)
        self.proc_launch = self._popen(
            ['ros2', 'launch', 'simulador', nombre_launch,
             'con_puente_mando:=false'])

    def launch_corriendo(self):
        return self.proc_launch is not None and self.proc_launch.poll() is None

    def terminar_todo(self):
        self._terminar(self.proc_launch)
        self._terminar(self.proc_puente)
        self._terminar(self.proc_puente_intruso)
        self.proc_launch = None
        self.proc_puente = None
        self.proc_puente_intruso = None


class PanelUI:
    """Capa Tkinter: una sola ventana, dos Frame intercambiables
    (pantalla_config / pantalla_indicadores). Separada de PanelControlNode
    y GestorLanzamiento para poder probar sin abrir ventanas."""

    PERIODO_REFRESCO_MS = 200
    PERIODO_MANDO_MS = 100

    def __init__(self, nodo, gestor):
        if tk is None:
            raise RuntimeError(
                'tkinter no está disponible en este entorno; instala '
                'python3-tk (apt install python3-tk) para usar el panel.')
        self.nodo = nodo
        self.gestor = gestor

        self.root = tk.Tk()
        self.root.title('Panel de control — Control de Formaciones')
        self.root.configure(background=FONDO)
        self.root.protocol('WM_DELETE_WINDOW', self._on_cerrar)
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(2, weight=1)

        self._configurar_estilos()
        self._construir_cabecera()
        self._construir_pie()

        self.contenedor = ttk.Frame(self.root, padding=(16, 6, 16, 0))
        self.contenedor.grid(row=2, column=0, sticky='nsew')
        self.contenedor.columnconfigure(0, weight=1)

        self._construir_pantalla_config()
        self._construir_pantalla_indicadores()

        # T-297: 'lanzar' es una casilla más de la navegación (sin modo
        # editar: botón A sobre ella, en NAVEGANDO, activa "Lanzar"
        # directamente en vez de entrar a EDITANDO). Se construye ANTES de
        # mostrar la pantalla, porque _mostrar_pantalla_config ya resalta
        # la casilla actual.
        self.nav = NavegacionPanel(
            casillas=['n_robots', 'formacion', 'escenario', 'lanzar'],
            incrementar=self._incrementar_casilla,
            decrementar=self._decrementar_casilla,
        )
        self._mostrar_pantalla_config()
        # T-308: si la configuración guardada ya eligió el escenario con
        # intruso, el puente del segundo mando debe estar corriendo desde
        # que se abre el panel (mismo mecanismo que T-287 para el primero).
        self._sincronizar_puente_intruso(self.var_escenario.get())

        self._prev_arriba = False
        self._prev_abajo = False
        self._prev_derecha = False
        self._prev_izquierda = False
        self._prev_boton_a = 0
        self._prev_boton_b = 0

        self._centrar_ventana()
        self.root.after(self.PERIODO_MANDO_MS, self._poll_mando)

    # ------------------------------------------------------------------
    # Estilo y estructura visual
    # ------------------------------------------------------------------
    def _configurar_estilos(self):
        """Tema 'clam' + paleta institucional. Se elige clam porque permite
        pintar campos y botones ttk (el tema por defecto de Linux ignora
        buena parte de los colores y el panel se veía gris de sistema)."""
        self.estilo = ttk.Style(self.root)
        try:
            self.estilo.theme_use('clam')
        except tk.TclError:
            pass
        self.estilo.configure('.', font=(FUENTE, 10), background=FONDO,
                              foreground=TEXTO)
        self.estilo.configure('TFrame', background=FONDO)
        self.estilo.configure('TLabel', background=FONDO, foreground=TEXTO)
        self.estilo.configure(
            'TSpinbox', fieldbackground=TARJETA, background=TARJETA,
            foreground=TEXTO, bordercolor=BORDE, arrowcolor=TEAL_OSCURO,
            lightcolor=TARJETA, darkcolor=TARJETA, insertcolor=TEXTO,
            padding=4)
        self.estilo.map('TSpinbox', bordercolor=[('focus', TEAL)],
                        fieldbackground=[('readonly', TARJETA)],
                        foreground=[('readonly', 'focus', TEXTO),
                                    ('readonly', TEXTO), ('focus', TEXTO)],
                        selectbackground=[('!disabled', TEAL)],
                        selectforeground=[('!disabled', '#ffffff')])
        self.estilo.configure(
            'TCombobox', fieldbackground=TARJETA, background=TARJETA,
            foreground=TEXTO, bordercolor=BORDE, arrowcolor=TEAL_OSCURO,
            lightcolor=TARJETA, darkcolor=TARJETA, padding=4)
        # Nota: clam mapea por defecto foreground a BLANCO para el estado
        # readonly+focus; si no se sobreescribe, el texto del Combobox
        # desaparece justo cuando la navegación le da el foco (parecía
        # vacío al entrar a modo editar).
        self.estilo.map(
            'TCombobox', bordercolor=[('focus', TEAL)],
            fieldbackground=[('readonly', TARJETA)],
            background=[('readonly', TARJETA), ('active', TARJETA)],
            foreground=[('readonly', 'focus', TEXTO),
                        ('readonly', TEXTO), ('focus', TEXTO)],
            selectbackground=[('!disabled', TEAL)],
            selectforeground=[('!disabled', '#ffffff')])
        # El desplegable del Combobox lo dibuja Tk, no ttk: se pinta aparte
        # para que no salga el azul de selección por defecto.
        self.root.option_add('*TCombobox*Listbox.background', TARJETA)
        self.root.option_add('*TCombobox*Listbox.foreground', TEXTO)
        self.root.option_add('*TCombobox*Listbox.selectBackground', TEAL)
        self.root.option_add('*TCombobox*Listbox.selectForeground', '#ffffff')
        self.estilo.configure(
            'Accion.TButton', background=TEAL, foreground='#ffffff',
            font=(FUENTE, 10, 'bold'), borderwidth=0, focuscolor=TEAL,
            padding=(16, 9))
        self.estilo.map(
            'Accion.TButton',
            background=[('pressed', TEAL_OSCURO), ('active', TEAL_OSCURO),
                        ('disabled', '#b9c6c6')],
            foreground=[('disabled', '#f0f3f3')])

    def _construir_cabecera(self):
        """Banda blanca con el logo de Cinvestav, el nombre del proyecto y
        una etiqueta que recuerda que el panel se maneja con mando."""
        cabecera = tk.Frame(self.root, bg=TARJETA)
        cabecera.grid(row=0, column=0, sticky='we')
        cabecera.columnconfigure(1, weight=1)

        self._logo_img = self._cargar_logo(alto=42)
        if self._logo_img is not None:
            tk.Label(cabecera, image=self._logo_img, bg=TARJETA).grid(
                row=0, column=0, rowspan=2, padx=(18, 16), pady=13)
        else:
            tk.Label(cabecera, text='Cinvestav', bg=TARJETA, fg=TEAL,
                     font=(FUENTE, 13, 'bold')).grid(
                row=0, column=0, rowspan=2, padx=(18, 16), pady=13)

        tk.Label(cabecera, text='Control de Formaciones', bg=TARJETA,
                 fg=TEXTO, font=(FUENTE, 15, 'bold'), anchor='w').grid(
            row=0, column=1, sticky='sw', pady=(14, 0))
        tk.Label(cabecera,
                 text='Estructuras Virtuales  ·  Cinvestav Unidad Tamaulipas',
                 bg=TARJETA, fg=TEXTO_SUAVE, font=(FUENTE, 9), anchor='w').grid(
            row=1, column=1, sticky='nw', pady=(0, 13))

        tk.Label(cabecera, text='  Mando Xbox  ', bg=TEAL_CLARO,
                 fg=TEAL_OSCURO, font=(FUENTE, 9, 'bold')).grid(
            row=0, column=2, rowspan=2, padx=(12, 18))

        tk.Frame(self.root, bg=TEAL, height=3).grid(
            row=1, column=0, sticky='we')

    def _construir_pie(self):
        pie = tk.Frame(self.root, bg=FONDO)
        pie.grid(row=3, column=0, sticky='we', padx=18, pady=(6, 10))
        tk.Label(
            pie, bg=FONDO, fg=TEXTO_SUAVE, font=(FUENTE, 8), anchor='w',
            justify='left',
            text='D-pad o stick izquierdo: mover el cursor  ·  A: editar / '
                 'confirmar  ·  B: cancelar   (solo en Configuración)').grid(
            row=0, column=0, sticky='w')
        pie.columnconfigure(0, weight=1)

    def _cargar_logo(self, alto=42):
        """Logo escalado a 'alto' px, o None. Con Pillow se escala con
        suavizado; sin Pillow se usa tk.PhotoImage con subsample entero.
        Cualquier fallo se traduce en None y la cabecera cae al texto."""
        ruta = ruta_logo()
        if ruta is None:
            return None
        try:
            from PIL import Image, ImageTk
            imagen = Image.open(ruta)
            ancho = max(1, round(imagen.width * alto / imagen.height))
            imagen = imagen.resize((ancho, alto), Image.LANCZOS)
            return ImageTk.PhotoImage(imagen)
        except Exception:
            pass
        try:
            imagen = tk.PhotoImage(file=ruta)
            factor = max(1, round(imagen.height() / alto))
            return imagen.subsample(factor, factor)
        except Exception:
            return None

    def _centrar_ventana(self):
        """Tamaño el que pide el contenido y ventana centrada al abrir."""
        self.root.update_idletasks()
        ancho = max(560, self.root.winfo_reqwidth())
        alto = max(400, self.root.winfo_reqheight())
        self.root.minsize(480, 380)
        x = max(0, (self.root.winfo_screenwidth() - ancho) // 2)
        y = max(0, (self.root.winfo_screenheight() - alto) // 3)
        self.root.geometry(f'{ancho}x{alto}+{x}+{y}')

    # ------------------------------------------------------------------
    # Pantalla 1: configuración
    # ------------------------------------------------------------------
    def _construir_pantalla_config(self):
        self.frame_config = ttk.Frame(self.contenedor)

        tarjeta = tk.Frame(self.frame_config, bg=TARJETA,
                           highlightthickness=1, highlightbackground=BORDE)
        tarjeta.grid(row=0, column=0, sticky='we', pady=(4, 10))
        tarjeta.columnconfigure(0, weight=1)

        tk.Label(tarjeta, text='Configuración inicial', bg=TARJETA, fg=TEXTO,
                 font=(FUENTE, 12, 'bold'), anchor='w').grid(
            row=0, column=0, sticky='we', padx=16, pady=(12, 0))
        tk.Label(tarjeta,
                 text='Cuántos robots simular y cómo formarlos antes de '
                      'lanzar Gazebo.',
                 bg=TARJETA, fg=TEXTO_SUAVE, font=(FUENTE, 9), anchor='w',
                 justify='left', wraplength=420).grid(
            row=1, column=0, sticky='we', padx=16, pady=(0, 8))

        # Cada casilla navegable vive en su propia fila tk.Frame: los
        # widgets ttk IGNORAN configure(background=...), así que el cursor
        # del mando se pinta sobre el marco (borde + fondo). Era la causa
        # de que el panel pareciera no responder al mando.
        self.filas_foco = {}
        self._widgets_foco = {}
        self._etiquetas_foco = {}

        marco = self._fila_foco(tarjeta, 'n_robots', 2, 'Número de robots',
                                pady=(0, 2))
        self.var_n_robots = tk.IntVar(value=leer_n_robots())
        self.spin_n_robots = ttk.Spinbox(
            marco, from_=1, to=20, textvariable=self.var_n_robots, width=6)
        self.spin_n_robots.grid(row=0, column=1, sticky='e', padx=(6, 8),
                                pady=7)
        self._widgets_foco['n_robots'] = self.spin_n_robots

        marco = self._fila_foco(tarjeta, 'formacion', 3, 'Formación inicial',
                                pady=(2, 0))
        self.var_formacion = tk.IntVar(value=leer_formacion_inicial())
        self.combo_formacion = ttk.Combobox(
            marco, state='readonly', width=12,
            values=[FORMACIONES[i] for i in sorted(FORMACIONES)])
        self.combo_formacion.current(self.var_formacion.get())
        self.combo_formacion.grid(row=0, column=1, sticky='e', padx=(6, 8),
                                  pady=7)
        self._widgets_foco['formacion'] = self.combo_formacion

        marco = self._fila_foco(tarjeta, 'escenario', 4, 'Escenario',
                                pady=(2, 0))
        self.var_escenario = tk.IntVar(value=leer_escenario())
        self.combo_escenario = ttk.Combobox(
            marco, state='readonly', width=20,
            values=[ESCENARIOS[i] for i in sorted(ESCENARIOS)])
        self.combo_escenario.current(self.var_escenario.get())
        self.combo_escenario.grid(row=0, column=1, sticky='e', padx=(6, 8),
                                  pady=7)
        self.combo_escenario.bind(
            '<<ComboboxSelected>>',
            lambda e: (self.var_escenario.set(self.combo_escenario.current()),
                       self._sincronizar_puente_intruso(
                           self.combo_escenario.current())))
        self._widgets_foco['escenario'] = self.combo_escenario

        marco = self._fila_foco(tarjeta, 'lanzar', 5, '', pady=(10, 12))
        self.btn_lanzar = ttk.Button(
            marco, text='Lanzar simulación', command=self._on_lanzar,
            style='Accion.TButton')
        self.btn_lanzar.grid(row=0, column=0, columnspan=2, sticky='we',
                             padx=8, pady=4)
        self._widgets_foco['lanzar'] = self.btn_lanzar

        # Píldora de estado: señal del mando + casilla/modo actual,
        # actualizada por _poll_mando. Así se ve en la ventana si el mando
        # está llegando, sin mirar la terminal.
        self.pill_mando = tk.Frame(self.frame_config, bg=TEAL_CLARO)
        self.pill_mando.grid(row=1, column=0, sticky='we')
        self.pill_mando.columnconfigure(1, weight=1)
        self.dot_mando = tk.Label(self.pill_mando, text='●', bg=TEAL_CLARO,
                                  fg=TEAL, font=(FUENTE, 9))
        self.dot_mando.grid(row=0, column=0, padx=(10, 6), pady=6)
        self.lbl_mando = tk.Label(
            self.pill_mando, text='', bg=TEAL_CLARO, fg=TEXTO,
            font=(FUENTE, 9), anchor='w', justify='left', wraplength=560)
        self.lbl_mando.grid(row=0, column=1, sticky='we', padx=(0, 10), pady=6)

        self.lbl_estado = tk.Label(self.frame_config, text='', bg=FONDO,
                                   fg=TEAL_OSCURO, font=(FUENTE, 9),
                                   anchor='w', justify='left', wraplength=440)
        self.lbl_estado.grid(row=2, column=0, sticky='we', pady=(6, 0))

    def _fila_foco(self, padre, nombre, fila, texto, pady=(0, 0)):
        """Crea la fila resaltable de una casilla navegable y devuelve el
        marco donde colocar su campo. La fila es tk.Frame (no ttk) porque
        tk.Frame sí respeta background/highlightbackground en cualquier
        tema; la etiqueta también es tk.Label para poder pintar su fondo
        del mismo color que la fila seleccionada."""
        marco = tk.Frame(padre, bg=TARJETA, bd=0, highlightthickness=2,
                         highlightbackground=TARJETA, highlightcolor=TARJETA)
        marco.grid(row=fila, column=0, sticky='we', padx=12, pady=pady)
        marco.columnconfigure(0, weight=1)
        etiqueta = None
        if texto:
            etiqueta = tk.Label(marco, text=texto, bg=TARJETA, fg=TEXTO,
                                font=(FUENTE, 10), anchor='w')
            etiqueta.grid(row=0, column=0, sticky='w', padx=(8, 6), pady=7)
        self.filas_foco[nombre] = marco
        self._etiquetas_foco[nombre] = etiqueta
        return marco

    def _mostrar_pantalla_config(self):
        self.frame_indicadores.grid_forget()
        self.frame_config.grid(row=0, column=0, sticky='nsew')
        self._actualizar_resaltado_foco()

    # ------------------------------------------------------------------
    # Pantalla 2: indicadores en vivo
    # ------------------------------------------------------------------
    def _construir_pantalla_indicadores(self):
        self.frame_indicadores = ttk.Frame(self.contenedor)
        self.frame_indicadores.columnconfigure(0, weight=1)
        self.frame_indicadores.columnconfigure(1, weight=1)

        tk.Label(self.frame_indicadores, text='Monitoreo en tiempo real',
                 bg=FONDO, fg=TEXTO, font=(FUENTE, 13, 'bold'),
                 anchor='w').grid(row=0, column=0, columnspan=2, sticky='we',
                                  pady=(6, 0))
        tk.Label(self.frame_indicadores,
                 text='Datos vivos de la simulación en curso.',
                 bg=FONDO, fg=TEXTO_SUAVE, font=(FUENTE, 9), anchor='w').grid(
            row=1, column=0, columnspan=2, sticky='we', pady=(0, 10))

        self.tarjeta_vmax_centroide, self.lbl_vmax_centroide = self._tarjeta_metrica(
            self.frame_indicadores, 2, 0,
            'Velocidad · Estructura Virtual')
        self.tarjeta_vmax_robot, self.lbl_vmax_robot = self._tarjeta_metrica(
            self.frame_indicadores, 2, 1, 'Velocidad · Robots')
        self.tarjeta_formacion_viva, self.lbl_formacion_viva = self._tarjeta_metrica(
            self.frame_indicadores, 3, 0, 'Formación activa')
        self.tarjeta_n_robots, self.lbl_n_robots = self._tarjeta_metrica(
            self.frame_indicadores, 3, 1, 'Robots activos')

        # T-310: velocidad lineal/angular del robot intruso (T-306/T-309).
        # Solo tienen sentido cuando el escenario elegido incluye al
        # intruso: se construyen siempre (más simple que reconstruir la UI
        # al cambiar de escenario) pero _mostrar_pantalla_indicadores
        # decide si se muestran (grid) u ocultan (grid_forget) según
        # self.var_escenario — más limpio visualmente que dejarlas
        # visibles con 'N/A' permanente cuando no aplican.
        self.tarjeta_vmax_intruso, self.lbl_vmax_intruso = self._tarjeta_metrica(
            self.frame_indicadores, 4, 0, 'Velocidad lineal · Intruso')
        self.tarjeta_wmax_intruso, self.lbl_wmax_intruso = self._tarjeta_metrica(
            self.frame_indicadores, 4, 1, 'Velocidad angular · Intruso')

        tk.Label(
            self.frame_indicadores,
            text='Pantalla de solo lectura: el mando no controla nada aquí.',
            bg=FONDO, fg=TEXTO_SUAVE, font=(FUENTE, 8), anchor='w'
        ).grid(row=5, column=0, columnspan=2, sticky='we', pady=(2, 0))

        self.root.after(self.PERIODO_REFRESCO_MS, self._refrescar_indicadores)

    def _tarjeta_metrica(self, padre, fila, columna, titulo):
        """Tarjeta blanca con el nombre de la métrica en pequeño y el valor
        en grande. Devuelve la etiqueta del valor (la que refresca
        _refrescar_indicadores)."""
        tarjeta = tk.Frame(padre, bg=TARJETA, highlightthickness=1,
                           highlightbackground=BORDE)
        grid_kwargs = dict(row=fila, column=columna, sticky='nsew',
                           padx=(0, 6) if columna == 0 else (6, 0),
                           pady=(0, 8))
        tarjeta.grid(**grid_kwargs)
        tarjeta._grid_kwargs_t308 = grid_kwargs   # para re-mostrarla tras ocultarla
        tarjeta.columnconfigure(0, weight=1)
        tk.Label(tarjeta, text=titulo.upper(), bg=TARJETA, fg=TEXTO_SUAVE,
                 font=(FUENTE, 7, 'bold'), anchor='w').grid(
            row=0, column=0, sticky='we', padx=12, pady=(10, 0))
        valor = tk.Label(tarjeta, text='—', bg=TARJETA, fg=TEAL_OSCURO,
                         font=(FUENTE, 17, 'bold'), anchor='w')
        valor.grid(row=1, column=0, sticky='we', padx=12, pady=(0, 10))
        return tarjeta, valor

    def _mostrar_pantalla_indicadores(self):
        self.frame_config.grid_forget()
        self.frame_indicadores.grid(row=0, column=0, sticky='nsew')
        self._actualizar_visibilidad_intruso()

    def _actualizar_visibilidad_intruso(self):
        """T-310: las tarjetas de velocidad del intruso solo se muestran
        si el escenario elegido en Pantalla 1 es 'Formación + robot
        intruso' (índice 1); en 'Solo formación' se ocultan por completo
        (más limpio que dejarlas en 'N/A' permanente, que sugeriría un
        dato faltante en vez de una métrica que no aplica a este
        escenario)."""
        muestra_intruso = self.var_escenario.get() == 1
        for tarjeta in (self.tarjeta_vmax_intruso, self.tarjeta_wmax_intruso):
            if muestra_intruso:
                tarjeta.grid(**tarjeta._grid_kwargs_t308)
            else:
                tarjeta.grid_forget()

    def _refrescar_indicadores(self):
        n = self.nodo

        def fmt(v, unidad=''):
            return f'{v:.2f}{unidad}' if v is not None else 'N/A'

        self.lbl_vmax_centroide.config(text=fmt(n.vmax_centroide, ' m/s'))
        self.lbl_vmax_robot.config(text=fmt(n.vmax_robot, ' m/s'))

        if n.formacion_index is None:
            texto_formacion = 'N/A (esperando /formacion_index)'
        else:
            texto_formacion = FORMACIONES.get(
                n.formacion_index, f'desconocida ({n.formacion_index})')
        self.lbl_formacion_viva.config(text=texto_formacion)

        self.lbl_n_robots.config(text=str(n.contar_robots_activos()))

        self.lbl_vmax_intruso.config(text=fmt(n.vmax_intruso, ' m/s'))
        self.lbl_wmax_intruso.config(text=fmt(n.wmax_intruso, ' rad/s'))

        self.root.after(self.PERIODO_REFRESCO_MS, self._refrescar_indicadores)

    # ------------------------------------------------------------------
    # Navegación por mando (solo Pantalla 1) — T-297
    # ------------------------------------------------------------------
    def _leer_n_robots(self):
        """n_robots como entero válido en [1, 20]. Si el IntVar tiene texto
        inválido (p. ej. lo editó a mano en el Spinbox), se corrige al
        default en vez de dejar que una TclError rompa la navegación."""
        try:
            n = int(self.var_n_robots.get())
        except (tk.TclError, ValueError):
            n = N_ROBOTS_DEFAULT
        n = max(1, min(20, n))
        self.var_n_robots.set(n)
        return n

    def _incrementar_casilla(self, nombre):
        if nombre == 'n_robots':
            self.var_n_robots.set(min(20, self._leer_n_robots() + 1))
        elif nombre == 'formacion':
            i = (self.combo_formacion.current() + 1) % len(FORMACIONES)
            self.combo_formacion.current(i)
            self.var_formacion.set(i)
        elif nombre == 'escenario':
            i = (self.combo_escenario.current() + 1) % len(ESCENARIOS)
            self.combo_escenario.current(i)
            self.var_escenario.set(i)
            self._sincronizar_puente_intruso(i)
        # 'lanzar' no tiene valor que incrementar (botón, no casilla de dato).

    def _decrementar_casilla(self, nombre):
        if nombre == 'n_robots':
            self.var_n_robots.set(max(1, self._leer_n_robots() - 1))
        elif nombre == 'formacion':
            i = (self.combo_formacion.current() - 1) % len(FORMACIONES)
            self.combo_formacion.current(i)
            self.var_formacion.set(i)
        elif nombre == 'escenario':
            i = (self.combo_escenario.current() - 1) % len(ESCENARIOS)
            self.combo_escenario.current(i)
            self.var_escenario.set(i)
            self._sincronizar_puente_intruso(i)

    def _actualizar_resaltado_foco(self):
        """Marca la casilla bajo el cursor: turquesa en NAVEGANDO, ámbar en
        EDITANDO, con borde y fondo de la fila. Se resalta la fila
        (tk.Frame) y su etiqueta (tk.Label), no el widget ttk, porque los
        widgets ttk ignoran background; además se le da el foco de teclado
        al campo."""
        actual = self.nav.casilla_actual
        editando = self.nav.estado == NavegacionPanel.EDITANDO
        color = AMBAR if editando else TEAL
        fondo = AMBAR_CLARO if editando else TEAL_CLARO
        for nombre, marco in self.filas_foco.items():
            activo = nombre == actual
            marco.configure(
                highlightbackground=color if activo else TARJETA,
                highlightcolor=color if activo else TARJETA,
                bg=fondo if activo else TARJETA)
            etiqueta = self._etiquetas_foco.get(nombre)
            if etiqueta is not None:
                etiqueta.configure(bg=fondo if activo else TARJETA,
                                   fg=TEAL_OSCURO if activo else TEXTO)
        # Al recibir el foco, ttk selecciona todo el texto del campo: se
        # limpia la selección para que el valor se lea normal (si no, el
        # Combobox parece vacío en modo editar).
        try:
            widget = self._widgets_foco[actual]
            widget.focus_set()
            widget.selection_clear()
        except (tk.TclError, AttributeError):
            pass
        self._actualizar_estado_mando()

    def _actualizar_estado_mando(self):
        """Píldora de estado: si llega /joy y qué casilla/modo está activo.
        Ámbar cuando no hay señal (para que salte a la vista), turquesa con
        punto verde cuando el mando está llegando."""
        seg = self.nodo.segundos_desde_joy()
        if seg is None:
            texto_mando = ('Mando sin señal — abre mando_xinput.ps1 en '
                           'Windows apuntando a la IP de WSL')
            punto, fondo = AMBAR, AMBAR_CLARO
        elif seg > 1.0:
            texto_mando = f'Mando sin señal hace {seg:.1f} s'
            punto, fondo = AMBAR, AMBAR_CLARO
        else:
            texto_mando = 'Mando conectado'
            punto, fondo = VERDE, TEAL_CLARO

        casilla = ETIQUETAS_CASILLA.get(self.nav.casilla_actual,
                                        self.nav.casilla_actual)
        if self.nav.estado == NavegacionPanel.EDITANDO:
            modo = f'Editando {casilla} · ▲▼ cambia · A confirma, B cancela'
        else:
            modo = f'Cursor en {casilla} · A edita'
        self.pill_mando.configure(bg=fondo)
        self.dot_mando.configure(bg=fondo, fg=punto)
        self.lbl_mando.configure(bg=fondo, text=f'{texto_mando}   ·   {modo}')

    def _poll_mando(self):
        # Solo se procesa el mando mientras la Pantalla 1 está visible. El
        # try/finally es deliberado: si un error (p. ej. un valor inválido
        # en un widget) escapara, Tkinter se comería el callback y esta
        # cadena de after() moriría para siempre, dejando el mando sin
        # efecto hasta reiniciar el panel.
        try:
            if self.frame_config.winfo_ismapped():
                arriba, abajo, derecha, izquierda = leer_direccion(self.nodo.ejes)
                anterior = (arriba and not self._prev_arriba) or \
                           (izquierda and not self._prev_izquierda)
                siguiente = (abajo and not self._prev_abajo) or \
                            (derecha and not self._prev_derecha)
                if anterior:
                    self.nav.mover(+1)
                    self._actualizar_resaltado_foco()
                elif siguiente:
                    self.nav.mover(-1)
                    self._actualizar_resaltado_foco()
                self._prev_arriba = arriba
                self._prev_abajo = abajo
                self._prev_derecha = derecha
                self._prev_izquierda = izquierda

                boton_a = self.nodo.boton_a
                boton_b = self.nodo.boton_b
                if boton_a and not self._prev_boton_a:
                    if (self.nav.estado == NavegacionPanel.NAVEGANDO
                            and self.nav.casilla_actual == 'lanzar'):
                        self._on_lanzar()
                    else:
                        self.nav.confirmar()
                        self._actualizar_resaltado_foco()
                if (boton_b and not self._prev_boton_b
                        and self.nav.estado == NavegacionPanel.EDITANDO):
                    self.nav.confirmar()   # B: salir de edición
                    self._actualizar_resaltado_foco()
                self._prev_boton_a = boton_a
                self._prev_boton_b = boton_b
                self._actualizar_estado_mando()
        except Exception as e:   # nunca dejar morir el sondeo del mando
            print(f'[panel_control] error procesando el mando: {e}',
                  file=sys.stderr)
        finally:
            self.root.after(self.PERIODO_MANDO_MS, self._poll_mando)

    # ------------------------------------------------------------------
    # Acciones
    # ------------------------------------------------------------------
    def _sincronizar_puente_intruso(self, escenario):
        """T-308: arranca/detiene el segundo puente_mando (robot intruso,
        puerto 9002, /joy2) según el escenario elegido, ANTES de lanzar —
        para que el segundo mando funcione desde el primer instante si se
        eligió 'Formación + robot intruso', igual que el primer puente
        (T-287). Solo tiene efecto mientras el launch no ha arrancado
        (si ya está corriendo, el propio launch maneja sus puentes)."""
        if self.gestor.launch_corriendo():
            return
        necesita_intruso = (escenario == 1)
        tiene_intruso = (self.gestor.proc_puente_intruso is not None
                         and self.gestor.proc_puente_intruso.poll() is None)
        if necesita_intruso and not tiene_intruso:
            self.gestor.iniciar_puente_intruso()
        elif not necesita_intruso and tiene_intruso:
            self.gestor._terminar(self.gestor.proc_puente_intruso)
            self.gestor.proc_puente_intruso = None

    def _on_lanzar(self):
        n = self._leer_n_robots()
        formacion = self.combo_formacion.current()
        escenario = self.combo_escenario.current()
        try:
            escribir_configuracion(n, formacion, escenario=escenario)
        except Exception as e:
            messagebox.showerror('Error al guardar configuración', str(e))
            return

        self.gestor.lanzar_simulacion(escenario=escenario)
        self.lbl_estado.config(
            text=f'Lanzado: n_robots={n}, formación={FORMACIONES.get(formacion)}, '
                 f'escenario={ESCENARIOS.get(escenario)}.')
        self._mostrar_pantalla_indicadores()

    def _on_cerrar(self):
        if self.gestor.launch_corriendo():
            if messagebox.askyesno(
                'Cerrar panel',
                '¿Detener también la simulación (Gazebo y los nodos)?\n\n'
                'Si eliges "No", el panel se cierra y la simulación sigue '
                'corriendo sola.'):
                self.gestor.terminar_todo()
        else:
            self.gestor.terminar_todo()   # por si quedó el puente propio sin usar
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def _hilo_ros(nodo, detener):
    while not detener.is_set():
        rclpy.spin_once(nodo, timeout_sec=0.05)


def main(args=None):
    rclpy.init(args=args)
    nodo = PanelControlNode()
    gestor = GestorLanzamiento()
    gestor.iniciar_puente_propio()

    detener = threading.Event()
    hilo = threading.Thread(target=_hilo_ros, args=(nodo, detener), daemon=True)
    hilo.start()

    try:
        ui = PanelUI(nodo, gestor)
        ui.run()
    finally:
        detener.set()
        hilo.join(timeout=1.0)
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
