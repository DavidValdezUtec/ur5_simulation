"""Panel de calibracion en tiempo real del filtro pasa-bajos de 1er orden
del sensor de Fuerza/Torque:

    y[k] = a * x[k] + (1 - a) * y[k - 1],    a in (0, 1]

Permite visualizar simultaneamente la señal cruda (leida del sensor) y la
señal filtrada en los 6 ejes (Fx, Fy, Fz, Tx, Ty, Tz), modificar la
constante 'a' (force_filter_alpha) con un slider / spinbox en tiempo real,
ver la frecuencia de corte equivalente fc [Hz], constante de tiempo tau [ms]
y reduccion de ruido RMS, y persistir el valor calibrado por robot.

Fuentes de datos (conmutacion automatica por robot):
  1. Si feedback_node (/rN/force_feedback_publisher) esta corriendo, lee
     /<rN>/force_feedback_publisher/filter_state (100 Hz, filtrado en C++ a
     la tasa nativa del sensor) y le envia 'force_filter_alpha' en caliente
     via SetParameters.
  2. Si feedback_node NO esta corriendo (p. ej. solo esta levantado el robot
     o el nodo externo del sensor del UR5), lee directamente el topico
     WrenchStamped del sensor y aplica la misma ecuacion del filtro en vivo,
     para poder calibrar 'a' antes siquiera de iniciar la teleoperacion.

En pausa (o con 'Recalcular sobre ventana' activo), mover 'a' recalcula al
instante la curva filtrada sobre el tramo crudo capturado en pantalla.

Se usa:
  - Como pestaña 'Force Filter' dentro de Graficas (modo Desarrollo).
  - Como ventana flotante 'VentanaCalibradorFT' desde el boton 'Filtro F/T'
    de la barra superior (disponible tambien en modo Teleoperacion).
  - De forma independiente por terminal: ros2 run ur5_panel calibrador_ft
"""
import math
import threading
import time

from geometry_msgs.msg import WrenchStamped
import numpy as np
import pyqtgraph as pg
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)
from rcl_interfaces.msg import Parameter as RosParameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import QoSProfile
from std_msgs.msg import Float64MultiArray

ROBOT_IDS = ("r1", "r2")
REDIBUJO_MS = 33            # ~30 fps
VENTANA_INICIAL_S = 10
VENTANA_MAX_S = 60
MAX_MUESTRAS = VENTANA_MAX_S * 150
SIN_DATOS_S = 1.0
DECIMACION_RAW_S = 0.01     # max 100 Hz hacia el buffer cuando lee WrenchStamped directo

# Columnas en el buffer circular por muestra:
#   0: t
#   1..6:  Fx_raw, Fy_raw, Fz_raw, Tx_raw, Ty_raw, Tz_raw
#   7..12: Fx_filt, Fy_filt, Fz_filt, Tx_filt, Ty_filt, Tz_filt
COL_T = 0
RAW_COLS = tuple(range(1, 7))
FILT_COLS = tuple(range(7, 13))
NUM_COLS = 13

GRAFICOS_FT = (
    ("Fx", "N", 1, 7),
    ("Fy", "N", 2, 8),
    ("Fz", "N", 3, 9),
    ("Tx", "Nm", 4, 10),
    ("Ty", "Nm", 5, 11),
    ("Tz", "Nm", 6, 12),
)
RANGO_MIN_FT = {"N": 0.5, "Nm": 0.05}

FONDO = "#23272e"
TEXTO = "#e6e6e6"
PEN_RAW = pg.mkPen(color=(255, 107, 107, 135), width=1)
PEN_FILT = pg.mkPen("#00e676", width=2)


def _aplicar_lpf_serie(raw_2d, alpha):
    """Aplica y[k] = a*x[k] + (1-a)*y[k-1] fila a fila sobre un arreglo (N, 6)."""
    if len(raw_2d) == 0:
        return raw_2d.copy()
    a = float(np.clip(alpha, 0.0, 1.0))
    if a >= 1.0:
        return raw_2d.copy()
    out = np.empty_like(raw_2d)
    out[0] = raw_2d[0]
    uno_menos_a = 1.0 - a
    for k in range(1, len(raw_2d)):
        out[k] = a * raw_2d[k] + uno_menos_a * out[k - 1]
    return out


class BufferFT:
    """Buffer circular thread-safe para las 6 componentes crudas y 6 filtradas."""

    def __init__(self, n=MAX_MUESTRAS):
        self._lock = threading.Lock()
        self.data = np.zeros((n, NUM_COLS))
        self.i = 0
        self.lleno = False
        self.fs_hz = 0.0
        self.fuente = ""
        self.last_state_msg_mono = 0.0
        self.last_raw_rx_mono = 0.0
        self.last_raw_buf_mono = 0.0
        self.local_filt = None

    def agregar(self, t, raw6, filt6, fs_hz, fuente):
        with self._lock:
            fila = self.data[self.i]
            fila[COL_T] = t
            fila[1:7] = raw6
            fila[7:13] = filt6
            self.i = (self.i + 1) % len(self.data)
            if self.i == 0:
                self.lleno = True
            if fs_hz > 0.0:
                self.fs_hz = fs_hz
            self.fuente = fuente

    def muestras_y_meta(self):
        with self._lock:
            if not self.lleno:
                copia = self.data[:self.i].copy()
            else:
                copia = np.concatenate((self.data[self.i:], self.data[:self.i]))
            ultima = None if (not self.lleno and self.i == 0) else float(self.data[self.i - 1, COL_T])
            return copia, ultima, self.fs_hz, self.fuente

    def ultima_t(self):
        with self._lock:
            if not self.lleno and self.i == 0:
                return None
            return float(self.data[self.i - 1, COL_T])

    def limpiar(self):
        with self._lock:
            self.i = 0
            self.lleno = False
            self.local_filt = None


class MonitorFiltroFT:
    """Nodo ROS2 en hilo propio (como EstadoNode en estado.py) para no competir
    con el hilo principal de Qt/RViz cuando llegan topicos F/T a 500 Hz.
    Ademas solo mantiene suscripciones activas mientras la ventana del
    calibrador esta abierta."""

    def __init__(self, initial_alphas=None, initial_topics=None, on_alpha_saved=None):
        self.node = rclpy.create_node("ur5_panel_filtro_ft")
        self.t0 = time.monotonic()
        self.on_alpha_saved = on_alpha_saved
        self._listeners = []
        self._activa = False

        self.alphas = {
            r: float((initial_alphas or {}).get(r, 0.2)) for r in ROBOT_IDS
        }
        self.buffers = {r: BufferFT() for r in ROBOT_IDS}
        self.raw_topics = {
            r: ((initial_topics or {}).get(r) or f"/{r}/force_torque_sensor_broadcaster/wrench")
            for r in ROBOT_IDS
        }
        for r in ROBOT_IDS:
            if not self.raw_topics[r].startswith("/"):
                self.raw_topics[r] = "/" + self.raw_topics[r]

        self._raw_subs = {}
        self._state_subs = {}
        self._param_clients = {
            r: self.node.create_client(
                SetParameters, f"/{r}/force_feedback_publisher/set_parameters"
            )
            for r in ROBOT_IDS
        }

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def set_captura_activa(self, activa):
        """Crea o destruye las suscripciones F/T segun si la ventana esta visible."""
        if self.node is None or activa == self._activa:
            return
        self._activa = activa
        if activa:
            for r in ROBOT_IDS:
                self._state_subs[r] = self.node.create_subscription(
                    Float64MultiArray,
                    f"/{r}/force_feedback_publisher/filter_state",
                    lambda msg, r=r: self._on_filter_state(r, msg),
                    10,
                )
                self._suscribir_raw(r)
        else:
            for sub in list(self._state_subs.values()) + list(self._raw_subs.values()):
                try:
                    self.node.destroy_subscription(sub)
                except Exception:
                    pass
            self._state_subs.clear()
            self._raw_subs.clear()

    def _suscribir_raw(self, robot_id):
        if self.node is None:
            return
        if robot_id in self._raw_subs:
            try:
                self.node.destroy_subscription(self._raw_subs[robot_id])
            except Exception:
                pass
            del self._raw_subs[robot_id]
        self.buffers[robot_id].local_filt = None
        if self._activa:
            self._raw_subs[robot_id] = self.node.create_subscription(
                WrenchStamped,
                self.raw_topics[robot_id],
                lambda msg, r=robot_id: self._on_raw_wrench(r, msg),
                QoSProfile(depth=1),
            )

    def add_alpha_listener(self, callback):
        self._listeners.append(callback)

    def set_raw_topic(self, robot_id, topic):
        topic = (topic or "").strip()
        if not topic:
            topic = f"/{robot_id}/force_torque_sensor_broadcaster/wrench"
        if not topic.startswith("/"):
            topic = "/" + topic
        if self.raw_topics.get(robot_id) == topic and (not self._activa or robot_id in self._raw_subs):
            return
        self.raw_topics[robot_id] = topic
        self._suscribir_raw(robot_id)

    def cerrar(self):
        if self.node is None:
            return
        self.set_captura_activa(False)
        self.executor.shutdown(timeout_sec=1.0)
        self._thread.join(timeout=1.0)
        self.node.destroy_node()
        self.node = None

    def set_alpha(self, robot_id, valor, persistir=True):
        valor = float(np.clip(valor, 0.001, 1.0))
        self.alphas[robot_id] = valor

        client = self._param_clients.get(robot_id)
        if client is not None and client.service_is_ready():
            req = SetParameters.Request()
            p = RosParameter()
            p.name = "force_filter_alpha"
            p.value = ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE,
                double_value=valor,
            )
            req.parameters = [p]
            client.call_async(req)

        if persistir and self.on_alpha_saved is not None:
            self.on_alpha_saved(robot_id, valor)

        for cb in self._listeners:
            cb(robot_id, valor)

    def _on_filter_state(self, robot_id, msg):
        if len(msg.data) < 14:
            return
        mono = time.monotonic()
        buf = self.buffers[robot_id]
        buf.last_state_msg_mono = mono
        raw6 = msg.data[0:6]
        filt6 = msg.data[6:12]
        fs_hz = msg.data[12]
        buf.agregar(mono - self.t0, raw6, filt6, fs_hz, f"/{robot_id}/force_feedback_publisher")

    def _on_raw_wrench(self, robot_id, msg):
        mono = time.monotonic()
        buf = self.buffers[robot_id]
        # Si feedback_node esta publicando filter_state recientemente, usar esa
        # fuente (que filtra en C++ a frecuencia completa sin submuestrear).
        if (mono - buf.last_state_msg_mono) < 0.4:
            return

        f = msg.wrench.force
        tr = msg.wrench.torque
        raw6 = np.array([f.x, f.y, f.z, tr.x, tr.y, tr.z], dtype=float)
        if not np.all(np.isfinite(raw6[:3])):
            return
        raw6 = np.where(np.isfinite(raw6), raw6, 0.0)

        if buf.last_raw_rx_mono > 0.0:
            dt = mono - buf.last_raw_rx_mono
            if 1e-5 < dt < 0.5:
                inst_hz = 1.0 / dt
                buf.fs_hz = inst_hz if buf.fs_hz <= 0.0 else (0.05 * inst_hz + 0.95 * buf.fs_hz)
        buf.last_raw_rx_mono = mono

        a = self.alphas[robot_id]
        if buf.local_filt is None or a >= 1.0:
            buf.local_filt = raw6.copy()
        else:
            buf.local_filt = a * raw6 + (1.0 - a) * buf.local_filt

        if (mono - buf.last_raw_buf_mono) >= DECIMACION_RAW_S:
            buf.last_raw_buf_mono = mono
            buf.agregar(
                mono - self.t0,
                raw6,
                buf.local_filt,
                buf.fs_hz,
                f"directo ({self.raw_topics[robot_id]})",
            )


class PestanaFiltroFT(QWidget):
    """Widget de graficas F/T (cruda vs filtrada) + calibracion en vivo de 'a'.
    Puede embeberse como pestaña de Graficas o dentro de VentanaCalibradorFT."""

    def __init__(self, monitor_ft, standalone_controls=False, on_redraw_requested=None, parent=None):
        super().__init__(parent)
        self.monitor = monitor_ft
        self.on_redraw_requested = on_redraw_requested
        self._actualizando_ui = False

        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(4)

        # --- Fila 1: Robot, topico directo y leyenda / controles de ventana ---
        fila_sup = QHBoxLayout()
        fila_sup.addWidget(QLabel("Robot:"))
        self.robot = QComboBox()
        self.robot.addItems([f"Robot {r[1:]} ({r})" for r in ROBOT_IDS])
        self.robot.setFixedWidth(120)
        fila_sup.addWidget(self.robot)

        fila_sup.addWidget(QLabel("Tópico sensor:"))
        self.topic_combo = QComboBox()
        self.topic_combo.setEditable(True)
        self.topic_combo.setMinimumWidth(250)
        self.topic_combo.setToolTip(
            "Tópico WrenchStamped usado cuando feedback_node no está corriendo "
            "(ej. para calibrar el sensor antes de teleoperar).")
        fila_sup.addWidget(self.topic_combo)
        self.boton_aplicar_topico = QPushButton("Suscribir")
        self.boton_aplicar_topico.clicked.connect(self._aplicar_topico)
        fila_sup.addWidget(self.boton_aplicar_topico)

        fila_sup.addStretch()
        leyenda = QLabel(
            "<span style='color:#ff6b6b'>━ cruda (sensor)</span>&nbsp;&nbsp;"
            "<span style='color:#00e676'>━ filtrada</span>")
        fila_sup.addWidget(leyenda)

        self.ventana_spin = None
        self.boton_pausa_propio = None
        if standalone_controls:
            fila_sup.addSpacing(8)
            fila_sup.addWidget(QLabel("Ventana"))
            self.ventana_spin = QSpinBox()
            self.ventana_spin.setRange(2, VENTANA_MAX_S)
            self.ventana_spin.setValue(VENTANA_INICIAL_S)
            self.ventana_spin.setSuffix(" s")
            fila_sup.addWidget(self.ventana_spin)

            self.boton_pausa_propio = QPushButton("Pausar")
            self.boton_pausa_propio.setCheckable(True)
            self.boton_pausa_propio.toggled.connect(
                lambda p: self.boton_pausa_propio.setText("Reanudar" if p else "Pausar"))
            fila_sup.addWidget(self.boton_pausa_propio)

            boton_limpiar = QPushButton("Limpiar")
            boton_limpiar.clicked.connect(self._limpiar_actual)
            fila_sup.addWidget(boton_limpiar)

        layout.addLayout(fila_sup)

        # --- Fila 2: Slider + SpinBox de 'a' (force_filter_alpha) + metricas ---
        fila_cal = QHBoxLayout()
        fila_cal.addWidget(QLabel("<b>Constante a (α):</b>"))

        self.slider_alpha = QSlider(Qt.Horizontal)
        self.slider_alpha.setRange(1, 1000)  # 0.001 .. 1.000
        self.slider_alpha.setMinimumWidth(180)
        self.slider_alpha.setToolTip(
            "Filtro pasa-bajos 1er orden: y[k] = a*x[k] + (1-a)*y[k-1].\n"
            "Menor 'a' = más suavizado (menor ruido, mayor retardo).\n"
            "a = 1.0 = sin filtro.")
        fila_cal.addWidget(self.slider_alpha, 1)

        self.spin_alpha = QDoubleSpinBox()
        self.spin_alpha.setDecimals(4)
        self.spin_alpha.setRange(0.001, 1.0)
        self.spin_alpha.setSingleStep(0.005)
        self.spin_alpha.setFixedWidth(85)
        fila_cal.addWidget(self.spin_alpha)

        self.check_recalcular = QCheckBox("Previsualizar en ventana")
        self.check_recalcular.setChecked(False)
        self.check_recalcular.setToolTip(
            "Recalcula al vuelo la curva filtrada sobre el historial visible "
            "al mover 'a' (en Pausa se activa siempre para comparar valores de 'a' "
            "sobre la misma captura).")
        fila_cal.addWidget(self.check_recalcular)

        self.metricas_label = QLabel()
        self.metricas_label.setObjectName("graficas_info")
        self.metricas_label.setMinimumWidth(0)
        self._ultimas_metricas = None
        fila_cal.addWidget(self.metricas_label)

        self.info = QLabel()
        self.info.setObjectName("graficas_info")
        self.info.setMinimumWidth(0)
        self._ultimo_info = None
        fila_cal.addWidget(self.info)
        layout.addLayout(fila_cal)

        # --- Grilla 3x2 de graficas (Fx, Fy, Fz | Tx, Ty, Tz) ---
        self.lienzo = pg.GraphicsLayoutWidget()
        self.lienzo.setBackground(FONDO)
        layout.addWidget(self.lienzo, 1)

        self.plots = []
        primero = None
        fuente = QFont()
        fuente.setPointSize(7)
        for i, (titulo, unidad, col_raw, col_filt) in enumerate(GRAFICOS_FT):
            plot = self.lienzo.addPlot(row=i % 3, col=i // 3)
            plot.setTitle(f"{titulo} [{unidad}]", color=TEXTO, size="8pt")
            plot.showGrid(x=True, y=True, alpha=0.2)
            plot.setMenuEnabled(False)
            for eje in ("left", "bottom"):
                plot.getAxis(eje).setStyle(tickFont=fuente)
                plot.getAxis(eje).enableAutoSIPrefix(False)
            plot.getAxis("left").setWidth(48)
            if i % 3 == 2:
                plot.setLabel("bottom", "t [s]", color=TEXTO)
            else:
                plot.getAxis("bottom").setStyle(showValues=False)
            if primero is None:
                primero = plot
            else:
                plot.setXLink(primero)
            curva_raw = plot.plot(pen=PEN_RAW)
            curva_filt = plot.plot(pen=PEN_FILT)
            self.plots.append((plot, curva_raw, curva_filt, col_raw, col_filt, RANGO_MIN_FT[unidad]))

        # Conexiones
        self.robot.currentIndexChanged.connect(self._on_robot_cambiado)
        self.slider_alpha.valueChanged.connect(self._on_slider_alpha)
        self.spin_alpha.valueChanged.connect(self._on_spin_alpha)
        self.monitor.add_alpha_listener(self._on_alpha_externo)

        self._sincronizar_robot_ui()

        if standalone_controls:
            self._timer = QTimer(self)
            self._timer.timeout.connect(self._tick_standalone)
            self._timer.start(REDIBUJO_MS)

    def robot_id(self):
        return ROBOT_IDS[self.robot.currentIndex()]

    def _sincronizar_robot_ui(self):
        r = self.robot_id()
        self._actualizando_ui = True
        a = self.monitor.alphas[r]
        self.spin_alpha.setValue(a)
        self.slider_alpha.setValue(max(1, min(1000, int(round(a * 1000)))))

        topico_actual = self.monitor.raw_topics.get(r, f"/{r}/force_torque_sensor_broadcaster/wrench")
        opciones = [
            f"/{r}/force_torque_sensor_broadcaster/wrench",
            f"/{r}/ft_sensor/wrench",
        ]
        if topico_actual not in opciones:
            opciones.insert(0, topico_actual)
        self.topic_combo.clear()
        self.topic_combo.addItems(opciones)
        self.topic_combo.setCurrentText(topico_actual)
        self._actualizando_ui = False
        self._actualizar_texto_metricas(self.monitor.buffers[r].fs_hz, None, None)

    def _on_robot_cambiado(self, _idx):
        self._sincronizar_robot_ui()
        if self.ventana_spin is not None:
            self._tick_standalone(forzar=True)

    def _aplicar_topico(self):
        r = self.robot_id()
        self.monitor.set_raw_topic(r, self.topic_combo.currentText())
        self.monitor.buffers[r].limpiar()

    def _on_slider_alpha(self, val_int):
        if self._actualizando_ui:
            return
        valor = val_int / 1000.0
        self._actualizando_ui = True
        self.spin_alpha.setValue(valor)
        self._actualizando_ui = False
        self.monitor.set_alpha(self.robot_id(), valor)
        if self.ventana_spin is not None and self.boton_pausa_propio.isChecked():
            self._tick_standalone(forzar=True)
        elif self.on_redraw_requested is not None:
            self.on_redraw_requested()

    def _on_spin_alpha(self, valor):
        if self._actualizando_ui:
            return
        self._actualizando_ui = True
        self.slider_alpha.setValue(max(1, min(1000, int(round(valor * 1000)))))
        self._actualizando_ui = False
        self.monitor.set_alpha(self.robot_id(), valor)
        if self.ventana_spin is not None and self.boton_pausa_propio.isChecked():
            self._tick_standalone(forzar=True)
        elif self.on_redraw_requested is not None:
            self.on_redraw_requested()

    def _on_alpha_externo(self, robot_id, valor):
        if robot_id != self.robot_id() or self._actualizando_ui:
            return
        self._actualizando_ui = True
        self.spin_alpha.setValue(valor)
        self.slider_alpha.setValue(max(1, min(1000, int(round(valor * 1000)))))
        self._actualizando_ui = False

    def _limpiar_actual(self):
        for buf in self.monitor.buffers.values():
            buf.limpiar()
        self._tick_standalone(forzar=True)

    def _tick_standalone(self, forzar=False):
        if not self.isVisible():
            return
        pausado = self.boton_pausa_propio.isChecked()
        if pausado and not forzar:
            return
        ahora = time.monotonic() - self.monitor.t0
        buf = self.monitor.buffers[self.robot_id()]
        t_ref = buf.ultima_t() if pausado and buf.ultima_t() is not None else ahora
        self.dibujar(buf, t_ref, self.ventana_spin.value(), pausado=pausado)

    def _actualizar_texto_metricas(self, fs_hz, raw_f, filt_f):
        a = self.monitor.alphas[self.robot_id()]
        fs = fs_hz if fs_hz > 0.0 else 500.0
        if a >= 0.9999:
            fc_txt = "sin filtro"
        else:
            fc = -fs * math.log(1.0 - a) / (2.0 * math.pi)
            tau_ms = 1000.0 / (2.0 * math.pi * max(fc, 1e-6))
            fc_txt = f"fc≈{fc:.1f} Hz (τ≈{tau_ms:.0f} ms @ {fs:.0f} Hz)"

        ruido_txt = ""
        if raw_f is not None and len(raw_f) >= 8:
            # Estimador por primeras diferencias: mide ruido de alta frecuencia
            # sin contaminarse por variaciones lentas cuando se empuja el sensor.
            sigma_raw = float(np.linalg.norm(np.std(np.diff(raw_f, axis=0), axis=0) / math.sqrt(2.0)))
            sigma_filt = float(np.linalg.norm(np.std(np.diff(filt_f, axis=0), axis=0) / math.sqrt(2.0)))
            red = (1.0 - sigma_filt / sigma_raw) * 100.0 if sigma_raw > 1e-6 else 0.0
            ruido_txt = f" | σ_HF: {sigma_raw:.2f}→{sigma_filt:.2f} N ({red:+.0f}%)"

        texto = f"{fc_txt}{ruido_txt}"
        if texto != self._ultimas_metricas:
            self._ultimas_metricas = texto
            self.metricas_label.setText(texto)

    def dibujar(self, buffer, ahora, ventana_s, pausado=False):
        datos, ultima, fs_hz, fuente = buffer.muestras_y_meta()
        if pausado and ultima is not None:
            ahora = ultima
        if len(datos):
            datos = datos[datos[:, COL_T] >= ahora - ventana_s]
        t = datos[:, COL_T] if len(datos) else np.empty(0)

        recalcular = (pausado or self.check_recalcular.isChecked()) and len(datos) > 0
        if recalcular:
            filt_override = _aplicar_lpf_serie(datos[:, 1:7], self.monitor.alphas[self.robot_id()])
        else:
            filt_override = None

        for idx, (plot, c_raw, c_filt, col_raw, col_filt, rango_min) in enumerate(self.plots):
            if len(datos):
                y_raw = datos[:, col_raw]
                y_filt = filt_override[:, idx] if filt_override is not None else datos[:, col_filt]
            else:
                y_raw = np.empty(0)
                y_filt = np.empty(0)
            c_raw.setData(t, y_raw)
            c_filt.setData(t, y_filt)
            if len(t):
                bajo = min(float(y_raw.min()), float(y_filt.min()))
                alto = max(float(y_raw.max()), float(y_filt.max()))
                if alto - bajo < rango_min:
                    centro = 0.5 * (alto + bajo)
                    plot.setYRange(centro - 0.5 * rango_min, centro + 0.5 * rango_min, padding=0)
                else:
                    plot.enableAutoRange(axis="y")

        if len(datos):
            raw_f = datos[:, 1:4]
            filt_f = filt_override[:, 0:3] if filt_override is not None else datos[:, 7:10]
            self._actualizar_texto_metricas(fs_hz, raw_f, filt_f)
        else:
            self._actualizar_texto_metricas(fs_hz, None, None)

        if not pausado and (ultima is None or (ahora - ultima) > SIN_DATOS_S):
            texto_info = f"sin datos ({self.monitor.raw_topics[self.robot_id()]})"
        else:
            texto_info = fuente or "activo"
        if texto_info != self._ultimo_info:
            self._ultimo_info = texto_info
            self.info.setText(texto_info)


class VentanaCalibradorFT(QWidget):
    """Ventana flotante independiente para calibrar el filtro F/T en cualquier
    modo (incluido Teleoperacion mientras se usa el Geomagic Touch)."""

    cerrada = pyqtSignal()

    def __init__(self, monitor_ft):
        super().__init__()
        self.monitor_ft = monitor_ft
        self.setWindowTitle("Calibración de Filtro Fuerza/Torque (Tiempo Real)")
        self.resize(1050, 650)
        pg.setConfigOptions(antialias=False, foreground=TEXTO)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        self.panel = PestanaFiltroFT(monitor_ft, standalone_controls=True, parent=self)
        layout.addWidget(self.panel)

    def showEvent(self, event):
        self.monitor_ft.set_captura_activa(True)
        super().showEvent(event)

    def closeEvent(self, event):
        self.monitor_ft.set_captura_activa(False)
        self.cerrada.emit()
        event.accept()


def main():
    """Ejecución autónoma: ros2 run ur5_panel calibrador_ft"""
    import sys
    from ur5_panel import config_store

    rclpy.init()
    app = QApplication(sys.argv)

    # Intentar leer configuración guardada del usuario para valores iniciales y persistencia
    cfg = config_store.load_config({
        "r1": {"ft_topic": "", "controller": {"force_filter_alpha": "0.2"}},
        "r2": {"ft_topic": "", "controller": {"force_filter_alpha": "0.2"}},
    })
    alphas = {
        r: float(cfg[r].get("controller", {}).get("force_filter_alpha", 0.2))
        for r in ROBOT_IDS
    }
    topics = {
        r: (cfg[r].get("ft_topic", "").strip()
            or (f"/{r}/ft_sensor/wrench"
                if cfg[r].get("mode") == "real" and cfg[r].get("ur_type") == "ur5"
                else f"/{r}/force_torque_sensor_broadcaster/wrench"))
        for r in ROBOT_IDS
    }

    def guardar_alpha(robot_id, valor):
        actual = config_store.load_config(cfg)
        actual.setdefault(robot_id, {}).setdefault("controller", {})["force_filter_alpha"] = f"{valor:.4f}"
        config_store.save_config(actual)

    monitor_ft = MonitorFiltroFT(
        initial_alphas=alphas,
        initial_topics=topics,
        on_alpha_saved=guardar_alpha,
    )
    ventana = VentanaCalibradorFT(monitor_ft)
    ventana.show()
    codigo = app.exec_()
    monitor_ft.cerrar()
    rclpy.try_shutdown()
    sys.exit(codigo)


if __name__ == "__main__":
    main()
