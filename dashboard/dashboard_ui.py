"""PyQt5/PyQtGraph dashboard for the PSoC-5LP spectrum analyzer.

Place this file beside protocol.py and serial_worker.py.
"""

from __future__ import annotations

import csv
import math
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

import numpy as np
import pyqtgraph as pg
from scipy import signal

from PyQt5.QtCore import Qt, QTimer, QRectF, QPointF
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QRadialGradient, QKeySequence
from PyQt5.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QDial,
    QFrame,
    QGroupBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSizePolicy,
    QRadioButton,
    QSpinBox,
    QSplitter,
    QScrollArea,
    QShortcut,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from protocol import ACK_ACCEPTED, ACK_APPLIED, ConfigAck, DiagnosticFrame
from protocol import (
    Q30_SCALE,
    SUPPORTED_SAMPLE_RATES,
    TelemetryFrame,
    encode_set_config,
    validate_biquad,
    validate_cutoff,
)
from serial_worker import SerialWorker, list_serial_ports
from peak_analysis import estimate_peaks
from validation_panel import ValidationPanel
from config_view_state import configuration_view
from peak_label_layout import place_peak_label
from accuracy import FREQ_LIMIT


FFT_SIZE = 128
NUM_BINS = 65
WATERFALL_ROWS = 240
UI_REFRESH_MS = 16  # Up to ~60 display refreshes per second.
CONFIG_DEBOUNCE_MS = 250


# ---------------------------------------------------------------------------
# Filter design helpers
# ---------------------------------------------------------------------------

def design_quantized_biquad(fs_hz: int, fc_hz: int) -> tuple[int, int, int, int, int]:
    """Design a 2nd-order Butterworth LPF and quantize b0,b1,b2,a1,a2 to Q2.30."""
    validate_cutoff(fc_hz, fs_hz)

    b, a = signal.butter(2, fc_hz, btype="lowpass", fs=fs_hz, output="ba")
    b = np.asarray(b, dtype=np.float64) / float(a[0])
    a = np.asarray(a, dtype=np.float64) / float(a[0])

    values = (b[0], b[1], b[2], a[1], a[2])
    coefficients = tuple(int(np.rint(value * Q30_SCALE)) for value in values)

    if any(value < -(1 << 31) or value >= (1 << 31) for value in coefficients):
        raise ValueError("A quantized filter coefficient is outside signed int32 range.")

    validate_biquad(coefficients)
    return coefficients  # type: ignore[return-value]


def quantized_filter_response(
    fs_hz: int,
    coefficients_q30: tuple[int, int, int, int, int],
    fc_hz: Optional[int] = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Return the Q2.30 response on a dense logarithmic frequency grid.

    The selected cutoff is inserted as an exact grid point. This matters for
    low cutoffs (for example 100 Hz at a 100 kHz sample rate), which a uniform
    1,024-point sweep would undersample.
    """
    b0, b1, b2, a1, a2 = coefficients_q30
    b = np.asarray([b0, b1, b2], dtype=np.float64) / Q30_SCALE
    a = np.asarray([1.0, a1 / Q30_SCALE, a2 / Q30_SCALE], dtype=np.float64)

    minimum_hz = max(0.01, fs_hz * 1e-7)
    frequency_grid = np.geomspace(minimum_hz, fs_hz / 2.0, 4096)
    if fc_hz is not None:
        frequency_grid = np.append(frequency_grid, float(fc_hz))
    frequency_grid = np.unique(np.concatenate(([0.0], frequency_grid)))
    angular_grid = 2.0 * np.pi * frequency_grid / fs_hz
    _, response = signal.freqz(b, a, worN=angular_grid)
    magnitude_db = 20.0 * np.log10(np.maximum(np.abs(response), 1e-12))
    return frequency_grid, magnitude_db


# ---------------------------------------------------------------------------
# Spectrum analysis helpers
# ---------------------------------------------------------------------------

def parabolic_peaks(magnitudes_mV, fs_hz, max_peaks=3):
    """Compatibility wrapper for the window-specific peak estimator."""
    return estimate_peaks(magnitudes_mV, fs_hz, max_peaks)


def calculate_thd_snr(
    magnitudes_mV: np.ndarray, fs_hz: int, peaks: list[dict[str, float | int]]
) -> tuple[Optional[float], Optional[float]]:
    """Estimate THD and SNR from one-sided spectrum magnitudes.

    THD sums the nearest spectral-bin neighborhoods around harmonics of the
    strongest detected peak. SNR compares the fundamental neighborhood against
    the remaining non-DC, non-harmonic bins. These are dashboard estimates, not
    a substitute for a calibrated instrument's window-corrected analyzer.
    """
    values = np.asarray(magnitudes_mV, dtype=np.float64)
    if values.size != NUM_BINS or not peaks or fs_hz <= 0:
        return None, None

    fundamental = peaks[0]
    f0 = float(fundamental["frequency_hz"])
    if f0 <= 0:
        return None, None

    bin_hz = fs_hz / FFT_SIZE
    fundamental_bin = int(round(f0 / bin_hz))
    if not 1 <= fundamental_bin < NUM_BINS:
        return None, None

    harmonic_bins: set[int] = set()
    harmonic_power = 0.0
    fundamental_power = float(values[fundamental_bin] ** 2)

    # The ±1-bin neighborhoods allow for leakage and fractional-bin tones.
    for harmonic in range(2, int((fs_hz / 2) // f0) + 1):
        centre = int(round(harmonic * f0 / bin_hz))
        if centre >= NUM_BINS:
            break
        bins = range(max(1, centre - 1), min(NUM_BINS, centre + 2))
        for index in bins:
            harmonic_bins.add(index)
    for index in harmonic_bins:
        harmonic_power += float(values[index] ** 2)

    thd = None
    if fundamental_power > 0.0:
        thd = 100.0 * math.sqrt(harmonic_power / fundamental_power)

    excluded = set(harmonic_bins)
    excluded.update(range(max(1, fundamental_bin - 1), min(NUM_BINS, fundamental_bin + 2)))
    noise_power = sum(float(values[index] ** 2) for index in range(1, NUM_BINS) if index not in excluded)
    snr = None
    if noise_power > 0.0 and fundamental_power > 0.0:
        snr = 10.0 * math.log10(fundamental_power / noise_power)
    elif fundamental_power > 0.0:
        snr = float("inf")

    return thd, snr


def display_spectrum_values(magnitudes_mV_peak: np.ndarray, mode: str) -> np.ndarray:
    """Convert the firmware's mV-peak bins into the selected display units."""
    values = np.asarray(magnitudes_mV_peak, dtype=np.float64)
    if mode == "V RMS":
        return values / (1000.0 * math.sqrt(2.0))
    if mode == "dBV":
        volts_rms = values / (1000.0 * math.sqrt(2.0))
        return 20.0 * np.log10(np.maximum(volts_rms, 1e-12))
    return values


# ---------------------------------------------------------------------------
# Reusable UI widgets
# ---------------------------------------------------------------------------

class MetricCard(QFrame):
    def __init__(self, title: str, value: str = "—", parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("MetricCard")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(9, 6, 9, 6)
        layout.setSpacing(3)
        self.title_label = QLabel(title.upper())
        self.title_label.setObjectName("MetricTitle")
        self.title_label.setWordWrap(True)
        self.value_label = QLabel(value)
        self.value_label.setObjectName("MetricValue")
        self.value_label.setSizePolicy(QSizePolicy.MinimumExpanding,QSizePolicy.Minimum)
        self.value_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.title_label)
        layout.addWidget(self.value_label)

    def set_value(self, value: str) -> None:
        self.value_label.setText(value)

    def setToolTip(self, text):
        super().setToolTip(text)
        self.title_label.setToolTip(text); self.value_label.setToolTip(text)


# ---------------------------------------------------------------------------
# Main window
# ---------------------------------------------------------------------------

class InstrumentDial(QDial):
    """Interactive QDial painted as a compact vintage instrument knob."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setNotchesVisible(False)
        self.setWrapping(False)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setMinimumSize(62, 62)
        self.setMaximumSize(78, 78)

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt override name
        del event
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        side = min(self.width(), self.height())
        painter.translate((self.width() - side) / 2.0, (self.height() - side) / 2.0)
        painter.scale(side / 116.0, side / 116.0)
        cx = cy = 58.0

        # Outer bezel.
        painter.setPen(QPen(QColor("#454A45"), 2.0))
        painter.setBrush(QColor("#858A83"))
        painter.drawEllipse(9, 9, 98, 98)
        painter.setPen(QPen(QColor("#C9CBC4"), 1.2))
        painter.setBrush(QColor("#AEB2AA"))
        painter.drawEllipse(15, 15, 86, 86)

        # Eleven scale ticks around the knob.
        painter.setPen(QPen(QColor("#414740"), 1.5))
        for tick in range(11):
            angle = -135.0 + tick * 27.0
            painter.save()
            painter.translate(cx, cy)
            painter.rotate(angle)
            painter.drawLine(0, -47, 0, -41 if tick % 2 == 0 else -43)
            painter.restore()

        # Knob body with a soft metallic radial gradient.
        gradient = QRadialGradient(43, 39, 57)
        gradient.setColorAt(0.0, QColor("#F3F3EC"))
        gradient.setColorAt(0.42, QColor("#C5C8C0"))
        gradient.setColorAt(0.82, QColor("#858B83"))
        gradient.setColorAt(1.0, QColor("#555C55"))
        painter.setPen(QPen(QColor("#525850"), 1.8))
        painter.setBrush(gradient)
        painter.drawEllipse(23, 23, 70, 70)

        fraction = (self.value() - self.minimum()) / max(1, self.maximum() - self.minimum())
        angle = -135.0 + fraction * 270.0
        painter.save()
        painter.translate(cx, cy)
        painter.rotate(angle)
        painter.setPen(QPen(QColor("#26362B"), 4.0, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(0, -7, 0, -31)
        painter.setPen(QPen(QColor("#F6F6F0"), 1.0))
        painter.drawLine(1, -8, 1, -29)
        painter.restore()

        painter.setPen(QPen(QColor("#626A61"), 1.0))
        painter.setBrush(QColor("#A6AAA2"))
        painter.drawEllipse(53, 53, 10, 10)
        painter.end()


class SpectrumDashboard(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("PSoC-5LP Real-Time Spectrum Analyzer")
        self.resize(1500, 900)
        self.setMinimumSize(760, 500)

        self.worker = SerialWorker(parent=self)
        self.worker.telemetry_received.connect(self._on_telemetry_received)
        self.worker.connection_changed.connect(self._on_connection_changed)
        self.worker.status_message.connect(self._set_status)
        self.worker.error_occurred.connect(self._on_worker_error)
        self.worker.statistics_updated.connect(self._on_statistics)
        self.worker.command_sent.connect(self._on_command_sent)
        self.worker.config_ack_received.connect(self._on_config_ack)
        self.worker.diagnostic_received.connect(self._on_diagnostic)
        self._stats_previous = None
        self._pending_transaction = None
        self._next_transaction = 1
        self._applied_config = None
        self._requested_config = None
        self._last_config_change = 0.0
        self._host_rate = None
        self._plot_fs = None
        self._history_key = None
        self._displayed_frame = None
        self._displayed_at = None
        self._displayed_mode = None
        self._view_state = None
        self._config_phase = "LOCAL"
        self._overlay_key = None
        self._reference_items = []
        self._cursor_hz = None

        self.connected = False
        self.connected_port = ""
        self.latest_frame: Optional[TelemetryFrame] = None
        self.pending_frame: Optional[TelemetryFrame] = None
        self.latest_magnitudes_mV = np.zeros(NUM_BINS, dtype=np.float64)
        self.max_hold_mV = np.zeros(NUM_BINS, dtype=np.float64)
        self.max_hold_enabled = False
        self.display_frozen = False
        self.waterfall = np.zeros((WATERFALL_ROWS, NUM_BINS), dtype=np.float32)
        self._last_ui_frame_sequence: Optional[int] = None
        self._last_frame_wall_time = time.monotonic()

        self._build_ui()
        self._apply_stylesheet()
        # Reserve height for real data, not just the initial placeholder.
        for card in self._performance_cards:
            card.value_label.setMinimumHeight(2 * card.value_label.fontMetrics().lineSpacing() + 3)
        for label in self._signal_labels:
            label.setMinimumHeight(3 * label.fontMetrics().lineSpacing() + 16)
        self._populate_ports()
        self._update_cutoff_limits()
        self._refresh_filter_views()

        self.config_timer = QTimer(self)
        self.config_timer.setSingleShot(True)
        self.config_timer.timeout.connect(self._config_timeout)

        self.render_timer = QTimer(self)
        self.render_timer.timeout.connect(self._render_pending_frame)
        self.render_timer.start(UI_REFRESH_MS)

        # The worker owns all serial operations and idles until a port is selected.
        self.worker.start()

    # ------------------------------------------------------------------
    # UI construction
    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        root = QWidget()
        root.setObjectName("InstrumentChassis")
        outer = QVBoxLayout(root)
        outer.setContentsMargins(16, 12, 16, 12)
        outer.setSpacing(9)

        # Instrument nameplate and connection state.
        header = QHBoxLayout()
        title_col = QVBoxLayout()
        title_col.setSpacing(1)
        title = QLabel("Spectrum analyzer  /  PSoC 5LP")
        title.setObjectName("InstrumentTitle")
        subtitle = QLabel("128-point fixed-point FFT   ·   65 bins   ·   USB CDC")
        subtitle.setObjectName("InstrumentSubtitle")
        title_col.addWidget(title)
        title_col.addWidget(subtitle)
        header.addLayout(title_col)
        header.addStretch(1)
        self.setup_button = QPushButton("Hide setup")
        self.setup_button.setCheckable(True)
        self.setup_button.setChecked(True)
        header.addWidget(self.setup_button)
        self.stats_button = QPushButton("Hide stats")
        self.stats_button.setCheckable(True); self.stats_button.setChecked(True)
        header.addWidget(self.stats_button)
        self.connection_badge = QLabel("● DISCONNECTED")
        self.connection_badge.setObjectName("ConnectionBadge")
        self.connection_badge.setAlignment(Qt.AlignCenter)
        header.addWidget(self.connection_badge, alignment=Qt.AlignVCenter)
        outer.addLayout(header)

        # The complete acquisition path runs left-to-right across the fascia.
        self.setup_panel = self._build_instrument_controls()
        outer.addWidget(self.setup_panel)
        self.setup_button.toggled.connect(self._toggle_setup)

        # Permanent main trace. Auxiliary tools never replace it.
        self.config_readout = QLabel("LOCAL SETTINGS • device state unknown")
        self.config_readout.setObjectName("ConfigReadout")
        self.config_readout.setWordWrap(True)
        outer.addWidget(self.config_readout)
        # Horizontal split: tools consume width, never the trace's height.
        self.splitter = QSplitter(Qt.Horizontal)
        self.splitter.setChildrenCollapsible(False)
        self.splitter.setHandleWidth(8)
        top = QWidget(); top.setMinimumWidth(535); top.setMinimumHeight(345)
        central = QVBoxLayout(top)
        central.setContentsMargins(0,0,0,0); central.setSpacing(7)
        self.meter_panel = self._build_meter_panel()
        central.addWidget(self.meter_panel, 0)
        central.addWidget(self._build_spectrum_tab(), 1)
        self.splitter.addWidget(top)
        self.tabs = QTabWidget()
        self.tabs.setObjectName("DisplayTabs")
        self.tabs.setMinimumWidth(440)
        self.tabs.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Expanding)
        tab_bar = self.tabs.tabBar()
        tab_bar.setElideMode(Qt.ElideNone)
        tab_bar.setExpanding(False)
        tab_bar.setUsesScrollButtons(True)
        self.validation = ValidationPanel(self)
        scroll = QScrollArea(); scroll.setWidgetResizable(True); scroll.setFrameShape(QFrame.NoFrame)
        scroll.setWidget(self.validation)
        self.tabs.addTab(scroll, "Accuracy")
        self.tabs.addTab(self._build_waterfall_tab(), "Waterfall")
        self.tabs.addTab(self._build_filter_tab(), "LPF response")
        diagnostics_scroll=QScrollArea(); diagnostics_scroll.setWidgetResizable(True); diagnostics_scroll.setFrameShape(QFrame.NoFrame)
        diagnostics_scroll.setWidget(self._build_diagnostics_tab())
        self.tabs.addTab(diagnostics_scroll, "Diagnostics")
        self.tabs.currentChanged.connect(self._on_tab_changed)
        for i, tip in enumerate(("Reference-based live validation; spectrum stays visible", "History of displayed snapshots, not every acquired frame", "Applied and draft quantized digital filter response", "Device counters and DWT timing")):
            self.tabs.setTabToolTip(i, tip)
        self.splitter.addWidget(self.tabs)
        self.splitter.setStretchFactor(0,3); self.splitter.setStretchFactor(1,2)
        self.tabs.hide()
        outer.addWidget(self.splitter,1)

        # Display/capture controls are grouped in one place.
        display_group = QGroupBox("DISPLAY  /  CAPTURE")
        display_group.setObjectName("InstrumentGroup")
        display_row = QHBoxLayout(display_group)
        display_row.setContentsMargins(10, 8, 10, 8)
        display_row.setSpacing(7)

        units_label = QLabel("UNITS")
        units_label.setObjectName("PanelLabel")
        display_row.addWidget(units_label)
        self.units_combo = QComboBox()
        self.units_combo.addItems(["mV peak", "V RMS", "dBV"])
        self.units_combo.setFixedWidth(105)
        self.units_combo.currentTextChanged.connect(self._units_changed)
        display_row.addWidget(self.units_combo)

        self.max_hold_checkbox = QCheckBox("MAX HOLD")
        self.max_hold_checkbox.setChecked(False)
        self.max_hold_checkbox.toggled.connect(self._on_max_hold_toggled)
        display_row.addWidget(self.max_hold_checkbox)

        self.freeze_checkbox = QCheckBox("FREEZE")
        self.freeze_checkbox.toggled.connect(self._on_freeze_toggled)
        display_row.addWidget(self.freeze_checkbox)

        self.reset_zoom_button = QPushButton("FULL SPAN")
        self.reset_zoom_button.clicked.connect(self._fit_spectrum)
        display_row.addWidget(self.reset_zoom_button)
        self.lock_y_checkbox=QCheckBox("Hold Y scale")
        self.lock_y_checkbox.toggled.connect(lambda checked: self.spectrum_plot.enableAutoRange(axis=pg.ViewBox.YAxis,enable=not checked))
        display_row.addWidget(self.lock_y_checkbox)
        self.overlay_checkbox = QCheckBox("LPF overlay")
        self.overlay_checkbox.setChecked(True)
        self.overlay_checkbox.toggled.connect(lambda _: self._refresh_overlays(force=True))
        display_row.addWidget(self.overlay_checkbox)
        self.tools_button = QPushButton("LAB TOOLS ›"); self.tools_button.setCheckable(True)
        self.tools_button.toggled.connect(self._toggle_tools)
        display_row.addWidget(self.tools_button)
        self.accuracy_button = QPushButton("ACCURACY")
        self.accuracy_button.clicked.connect(self._open_accuracy)
        display_row.addWidget(self.accuracy_button)
        display_row.addStretch(1)
        self.screenshot_button = QPushButton("PNG")
        self.screenshot_button.clicked.connect(self._save_png)
        display_row.addWidget(self.screenshot_button)
        self.clear_hold_button = QPushButton("CLEAR HOLD")
        self.clear_hold_button.clicked.connect(self._clear_max_hold)
        display_row.addWidget(self.clear_hold_button)
        self.export_button = QPushButton("CSV")
        self.export_button.setObjectName("AccentButton")
        self.export_button.clicked.connect(self._export_csv)
        display_row.addWidget(self.export_button)
        outer.addWidget(display_group, 0)

        # Performance/transport readouts form the lower instrument strip.
        performance = QGroupBox("SYSTEM PERFORMANCE  /  COMMUNICATION")
        performance.setObjectName("InstrumentGroup")
        performance_layout = QGridLayout(performance)
        performance_layout.setContentsMargins(10, 8, 10, 8)
        performance_layout.setHorizontalSpacing(8)
        performance_layout.setVerticalSpacing(4)
        self.card_fs = MetricCard("Sampling rate")
        self.card_update = MetricCard("DSP spectra/s")
        self.card_host = MetricCard("Host spectra/s")
        self.card_score = MetricCard("DSP score")
        self.card_host_score = MetricCard("Host score")
        self.card_latency = MetricCard("DSP time / margin")
        self.card_dropped = MetricCard("Sequence gaps")
        self._performance_cards=(self.card_fs, self.card_update, self.card_host, self.card_score, self.card_host_score, self.card_latency, self.card_dropped)
        for column, card in enumerate(self._performance_cards):
            performance_layout.addWidget(card, 0, column)
        self.protocol_stats = QLabel("Frames: 0  |  CRC errors: 0  |  Format errors: 0")
        self.protocol_stats.setObjectName("ProtocolDiagnostics")
        performance_layout.addWidget(self.protocol_stats, 1, 0, 1, 7)
        self.utilization_label = QLabel("DSP throughput utilization: —")
        self.utilization_label.setWordWrap(True)
        performance_layout.addWidget(self.utilization_label, 2, 0, 1, 7)
        outer.addWidget(performance)
        self.performance_panel=performance
        self.stats_button.toggled.connect(self._toggle_stats)

        status_row = QHBoxLayout()
        self.status_label = QLabel("READY  ·  Connect the PSoC to begin receiving telemetry.")
        self.status_label.setObjectName("StatusLabel")
        self.status_label.setWordWrap(True)
        self.error_label = QLabel("")
        self.error_label.setObjectName("ErrorLabel")
        self.error_label.setWordWrap(True)
        status_row.addWidget(self.status_label, stretch=1)
        status_row.addWidget(self.error_label)
        outer.addLayout(status_row)

        # On a smaller / high-DPI screen, scroll rather than clip children.
        self.workspace_scroll = QScrollArea()
        self.workspace_scroll.setWidgetResizable(True)
        self.workspace_scroll.setFrameShape(QFrame.NoFrame)
        self.workspace_scroll.setWidget(root)
        self.setCentralWidget(self.workspace_scroll)
        self._install_help()
        self.setup_button.setToolTip("Collapse the setup controls to enlarge the live trace. Draft and applied settings remain visible in the configuration strip.")
        self.stats_button.setToolTip("Collapse the performance strip for more graph space. Counters continue updating.")
        QShortcut(QKeySequence("F5"),self,activated=self._fit_spectrum)
        QShortcut(QKeySequence("Ctrl+Shift+A"),self,activated=self._open_accuracy)

    def _build_instrument_controls(self) -> QWidget:
        fascia = QWidget()
        row = QHBoxLayout(fascia)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(9)

        # 01 — USB CDC input.
        connection = QGroupBox("01  ·  USB CDC INPUT")
        connection.setObjectName("InstrumentGroup")
        connection.setMinimumWidth(205)
        connection_layout = QVBoxLayout(connection)
        connection_layout.setContentsMargins(10, 12, 10, 10)
        connection_layout.setSpacing(5)
        port_row = QHBoxLayout()
        port_row.setSpacing(5)
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(0)
        self.port_combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.port_combo.setMinimumContentsLength(12)
        self.port_combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.scan_button = QPushButton("SCAN")
        self.scan_button.setFixedWidth(66)
        self.scan_button.clicked.connect(self._populate_ports)
        port_row.addWidget(self.port_combo, stretch=1)
        port_row.addWidget(self.scan_button)
        connection_layout.addLayout(port_row)
        self.connect_button = QPushButton("CONNECT DEVICE")
        self.connect_button.setObjectName("PrimaryButton")
        self.connect_button.clicked.connect(self._toggle_connection)
        connection_layout.addWidget(self.connect_button)
        self.connection_detail = QLabel("USB FULL-SPEED  ·  CDC SERIAL")
        self.connection_detail.setObjectName("PanelHint")
        connection_layout.addWidget(self.connection_detail)
        connection_layout.addStretch(1)
        row.addWidget(connection, stretch=3)

        # 02 — Sampling rate radio buttons.
        acquisition = QGroupBox("02  ·  ACQUISITION RATE")
        acquisition.setObjectName("InstrumentGroup")
        acquisition.setMinimumWidth(280)
        acquisition_layout = QVBoxLayout(acquisition)
        acquisition_layout.setContentsMargins(10, 12, 10, 10)
        acquisition_layout.setSpacing(5)
        rate_caption = QLabel("SELECT ADC SAMPLING FREQUENCY")
        rate_caption.setObjectName("PanelLabel")
        acquisition_layout.addWidget(rate_caption)
        rate_row = QHBoxLayout()
        rate_row.setSpacing(8)
        self.sample_rate_group = QButtonGroup(self)
        self.sample_rate_group.setExclusive(True)
        self.sample_rate_buttons = {}
        for rate in SUPPORTED_SAMPLE_RATES:
            button = QRadioButton(f"{rate // 1000} kHz")
            button.setObjectName("RateRadio")
            self.sample_rate_group.addButton(button, int(rate))
            self.sample_rate_buttons[int(rate)] = button
            button.toggled.connect(lambda checked, fs=int(rate): self._on_sample_rate_toggled(fs, checked))
            rate_row.addWidget(button)
        default_rate = int(SUPPORTED_SAMPLE_RATES[-1])
        self.sample_rate_buttons[default_rate].setChecked(True)
        acquisition_layout.addLayout(rate_row)
        self.sample_rate_readout = QLabel(f"REQUESTED  ·  {default_rate / 1000:g} kHz")
        self.sample_rate_readout.setObjectName("PanelHint")
        acquisition_layout.addWidget(self.sample_rate_readout)
        acquisition_layout.addStretch(1)
        row.addWidget(acquisition, stretch=4)

        # 03 — Configurable second-order Butterworth LPF.
        filter_group = QGroupBox("03  ·  DIGITAL LOW-PASS FILTER")
        filter_group.setObjectName("InstrumentGroup")
        filter_layout = QHBoxLayout(filter_group)
        filter_layout.setContentsMargins(10, 12, 10, 10)
        filter_layout.setSpacing(7)

        filter_switch_col = QVBoxLayout()
        self.lpf_checkbox = QCheckBox("LPF draft ON")
        self.lpf_checkbox.setObjectName("InstrumentToggle")
        self.lpf_checkbox.setChecked(False)
        self.lpf_checkbox.toggled.connect(self._on_config_changed)
        filter_switch_col.addWidget(self.lpf_checkbox)
        order_label = QLabel("BUTTERWORTH  ·  ORDER 2")
        order_label.setObjectName("PanelHint")
        filter_switch_col.addWidget(order_label)
        self.apply_button = QPushButton("APPLY TO DEVICE")
        self.apply_button.setObjectName("PrimaryButton")
        self.apply_button.clicked.connect(self._transmit_configuration)
        filter_switch_col.addWidget(self.apply_button)
        self.revert_button = QPushButton("REVERT DRAFT")
        self.revert_button.clicked.connect(self._revert_draft)
        self.revert_button.setEnabled(False)
        apply_row=QHBoxLayout()
        filter_switch_col.removeWidget(self.apply_button)
        apply_row.addWidget(self.apply_button)
        apply_row.addWidget(self.revert_button)
        filter_switch_col.addLayout(apply_row)
        filter_switch_col.addStretch(1)
        filter_layout.addLayout(filter_switch_col)

        dial_col = QVBoxLayout()
        dial_col.setAlignment(Qt.AlignHCenter)
        dial_caption = QLabel("CUTOFF CONTROL")
        dial_caption.setObjectName("PanelLabel")
        dial_col.addWidget(dial_caption, alignment=Qt.AlignHCenter)
        self.cutoff_dial = InstrumentDial()
        self.cutoff_dial.setRange(100, 45000)
        self.cutoff_dial.setSingleStep(100)
        self.cutoff_dial.setPageStep(500)
        self.cutoff_dial.setValue(10000)
        self.cutoff_dial.valueChanged.connect(self._on_dial_cutoff_changed)
        dial_col.addWidget(self.cutoff_dial, alignment=Qt.AlignHCenter)
        filter_layout.addLayout(dial_col)

        value_col = QVBoxLayout()
        value_col.setSpacing(5)
        value_col.addWidget(QLabel("CUTOFF FREQUENCY"))
        self.cutoff_value_label = QLabel("10,000 Hz")
        self.cutoff_value_label.setObjectName("CutoffReadout")
        value_col.addWidget(self.cutoff_value_label)
        self.cutoff_spin = QSpinBox()
        self.cutoff_spin.setRange(100, 45000)
        self.cutoff_spin.setSingleStep(100)
        self.cutoff_spin.setSuffix(" Hz")
        self.cutoff_spin.setValue(10000)
        self.cutoff_spin.setMinimumWidth(100); self.cutoff_spin.setMaximumWidth(130)
        self.cutoff_spin.valueChanged.connect(self._on_spin_cutoff_changed)
        value_col.addWidget(self.cutoff_spin)
        coeff_heading = QLabel("Q2.30 COEFFICIENTS")
        coeff_heading.setObjectName("PanelHint")
        coeff_heading.hide()
        self.coefficient_label = QLabel("Coefficients will appear here.")
        self.coefficient_label.setObjectName("CoefficientBox")
        self.coefficient_label.setWordWrap(True)
        self.coefficient_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.coefficient_label.hide()
        value_col.addStretch(1)
        filter_layout.addLayout(value_col, stretch=1)

        row.addWidget(filter_group, stretch=6)
        return fascia

    def _build_meter_panel(self) -> QWidget:
        panel = QFrame()
        panel.setObjectName("MeterPanel")
        layout = QGridLayout(panel)
        layout.setContentsMargins(7, 6, 7, 6)
        layout.setHorizontalSpacing(6); layout.setVerticalSpacing(3)
        self.metric_peak = QLabel("● P1\n— Hz\n— mV pk")
        self.metric_peak_2 = QLabel("▲ P2\n— Hz\n— mV pk")
        self.metric_peak_3 = QLabel("■ P3\n— Hz\n— mV pk")
        self.metric_thd = QLabel("THD (est.)\n—\n%")
        self.metric_snr = QLabel("SNR (est.)\n—\ndB")
        self._signal_labels=(self.metric_peak,self.metric_peak_2,self.metric_peak_3,self.metric_thd,self.metric_snr)
        for col,label in enumerate(self._signal_labels):
            label.setObjectName("DigitalMeter")
            label.setAlignment(Qt.AlignLeft|Qt.AlignVCenter)
            label.setWordWrap(False)
            label.setSizePolicy(QSizePolicy.MinimumExpanding,QSizePolicy.Minimum)
            layout.addWidget(label,0,col)
            layout.setColumnStretch(col, 2 if col < 3 else 1)
        self.frame_label = QLabel("WAITING FOR TELEMETRY")
        self.frame_label.setObjectName("PanelHint")
        self.frame_label.setWordWrap(True)
        layout.addWidget(self.frame_label,1,0,1,5)
        return panel

    def _build_spectrum_tab(self) -> QWidget:
        page = QWidget()
        page.setObjectName("CRTPage")
        layout = QVBoxLayout(page)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(4)

        self.spectrum_plot = pg.PlotWidget()
        self.spectrum_plot.setBackground("#fdfcf6")
        self.spectrum_plot.setMinimumHeight(245)
        self.spectrum_plot.showGrid(x=True, y=True, alpha=0.20)
        self.spectrum_plot.setLabel("bottom", "FREQUENCY", units="Hz", color="#3c4649")
        self.spectrum_plot.setLabel("left", "MAGNITUDE", units="mV peak", color="#3c4649")
        self.spectrum_plot.setTitle("LIVE ONE-SIDED SPECTRUM  ·  DC TO NYQUIST", color="#283c47", size="11pt")
        plot_item = self.spectrum_plot.getPlotItem()
        plot_item.setMenuEnabled(False)
        plot_item.setClipToView(True)
        plot_item.setDownsampling(auto=True, mode="peak")
        plot_item.getAxis("bottom").setPen(pg.mkPen("#60748b"))
        plot_item.getAxis("left").setPen(pg.mkPen("#60748b"))
        plot_item.getAxis("bottom").setTextPen(pg.mkPen("#3c4649"))
        plot_item.getAxis("left").setTextPen(pg.mkPen("#3c4649"))
        plot_item.getAxis("bottom").setTickFont(QFont("Consolas", 9))
        plot_item.getAxis("left").setTickFont(QFont("Consolas", 9))
        plot_item.getAxis("left").enableAutoSIPrefix(False)
        self.spectrum_plot.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)

        # Preserve all raw bins; markers show independently estimated peaks.
        self.spectrum_glow_curve = self.spectrum_plot.plot(
            [], [], pen=pg.mkPen(22, 62, 99, 0, width=1)
        )
        # Fixed external legend avoids covering peaks near plot boundaries.
        self.spectrum_curve = self.spectrum_plot.plot(
            [], [], pen=pg.mkPen("#174e76", width=2.0), symbol="o", symbolSize=4, symbolBrush="#174e76", symbolPen=None, name="Raw FFT bins"
        )
        self.max_hold_curve = self.spectrum_plot.plot(
            [], [], pen=pg.mkPen("#77766a", width=1.4, style=Qt.DashLine), name="Max hold"
        )
        self.max_hold_curve.hide()
        self.peak_scatter = pg.ScatterPlotItem(
            size=9, pen=pg.mkPen("#FFE5E2", width=1), brush=pg.mkBrush("#FF665F")
        )
        self.spectrum_plot.addItem(self.peak_scatter)
        plot_item.vb.setDefaultPadding(0.08)
        # Labels use screen-space placement and never affect data autoranging.
        self._peak_label_positions = []
        self.peak_text_items = []
        for color in ("#ac3c35", "#94601b", "#28766e"):
            label = pg.TextItem(anchor=(0, 0), color=color,
                                fill=pg.mkBrush(253, 252, 246, 245),
                                border=pg.mkPen(color, width=1))
            label.setFont(QFont("Segoe UI", 9))
            label.setZValue(30)
            self.spectrum_plot.addItem(label, ignoreBounds=True)
            label.hide()
            self.peak_text_items.append(label)
        plot_item.vb.sigRangeChanged.connect(self._position_peak_labels)
        plot_item.vb.sigResized.connect(self._position_peak_labels)
        # Independent dB axis: overlays never rescale or alter measured bins.
        self.gain_view = pg.ViewBox(enableMenu=False)
        plot_item.showAxis("right")
        plot_item.scene().addItem(self.gain_view)
        plot_item.getAxis("right").linkToView(self.gain_view)
        plot_item.getAxis("right").setLabel("LPF model",units="dB",color="#4b6251")
        plot_item.getAxis("right").setTextPen(pg.mkPen("#4b6251"))
        self.gain_view.setXLink(plot_item.vb); self.gain_view.setYRange(-80,3,padding=0)
        self.gain_view.setMouseEnabled(x=False,y=False)
        self.gain_view.setZValue(-10)
        self.gain_view.setAcceptedMouseButtons(Qt.NoButton)
        self.gain_view.setAcceptHoverEvents(False)
        def sync():
            self.gain_view.setGeometry(plot_item.vb.sceneBoundingRect())
            self.gain_view.linkedViewChanged(plot_item.vb,self.gain_view.XAxis)
        plot_item.vb.sigResized.connect(sync); sync()
        self.applied_gain = pg.PlotCurveItem(pen=pg.mkPen("#34744c",width=2))
        self.draft_gain = pg.PlotCurveItem(pen=pg.mkPen("#ac650c",width=2,style=Qt.DashLine))
        for item in (self.applied_gain,self.draft_gain): self.gain_view.addItem(item)
        self.applied_cutoff = pg.InfiniteLine(angle=90,pen=pg.mkPen("#34744c",width=2),label="APPLIED fc",labelOpts={"position":.9,"color":"#34744c"})
        self.draft_cutoff = pg.InfiniteLine(angle=90,pen=pg.mkPen("#ac650c",width=2,style=Qt.DashLine),label="DRAFT fc",labelOpts={"position":.78,"color":"#92520a"})
        self.draft_nyquist = pg.InfiniteLine(angle=90,pen=pg.mkPen("#ac650c",style=Qt.DotLine),label="DRAFT Nyquist",labelOpts={"position":.18,"color":"#92520a"})
        self.cursor_line = pg.InfiniteLine(angle=90,pen=pg.mkPen("#565f64",style=Qt.DotLine))
        for item in (self.applied_cutoff,self.draft_cutoff,self.draft_nyquist,self.cursor_line):
            self.spectrum_plot.addItem(item,ignoreBounds=True); item.hide()
        self.reference_scatter = pg.ScatterPlotItem(size=12,symbol="d",pen=pg.mkPen("#824b95",width=2),brush=pg.mkBrush(0,0,0,0))
        self.spectrum_plot.addItem(self.reference_scatter,ignoreBounds=True)
        self.match_scatter=pg.ScatterPlotItem(size=10,symbol="o")
        self.spectrum_plot.addItem(self.match_scatter,ignoreBounds=True)
        self.spectrum_plot.scene().sigMouseClicked.connect(self._pick_bin)
        layout.addWidget(self.spectrum_plot, stretch=1)
        self.trace_legend = QLabel("Blue: FFT  ·  Grey dashed: max hold  ·  Green: applied LPF  ·  Amber: draft  ·  Purple: reference")
        self.trace_legend.setWordWrap(True); self.trace_legend.setObjectName("PanelHint")
        legend_row = QHBoxLayout(); legend_row.setContentsMargins(0, 0, 0, 0)
        legend_row.addWidget(self.trace_legend, 1)
        self.peak_labels_checkbox = QCheckBox("Peak labels")
        self.peak_labels_checkbox.setChecked(True)
        self.peak_labels_checkbox.setToolTip("Show estimated frequency and amplitude beside P1–P3 in the selected display units. Labels move inside the visible plot; the readouts above remain available.")
        self.peak_labels_checkbox.toggled.connect(self._position_peak_labels)
        legend_row.addWidget(self.peak_labels_checkbox, 0)
        layout.addLayout(legend_row)
        self.trace_legend.setToolTip("Blue raw FFT bins; grey dashed max hold; green applied filter model; amber dashed draft design; purple reference regions and diamonds; colored rings indicate validation matches. Peak shapes correspond to P1/P2/P3 readouts above the trace.")
        self.cursor_readout = QLabel("Click trace to inspect a raw FFT bin.  F5: full span.")
        self.cursor_readout.setObjectName("PanelHint"); self.cursor_readout.setWordWrap(True); layout.addWidget(self.cursor_readout)
        return page



    def _build_waterfall_tab(self) -> QWidget:
        page = QWidget()
        page.setObjectName("CRTPage")
        layout = QVBoxLayout(page)
        layout.setContentsMargins(6, 6, 6, 6)
        self.waterfall_plot = pg.PlotWidget()
        self.waterfall_plot.setBackground("#fbfaf2")
        self.waterfall_plot.showGrid(x=True, y=True, alpha=0.20)
        self.waterfall_plot.setLabel("bottom", "FREQUENCY", units="Hz", color="#3c4649")
        self.waterfall_plot.setLabel("left", "DISPLAY HISTORY", units="snapshots", color="#3c4649")
        self.waterfall_plot.setTitle("WATERFALL · DISPLAY SNAPSHOTS", color="#283c47", size="11pt")
        self.waterfall_image = pg.ImageItem(axisOrder="row-major")
        phosphor_map = pg.ColorMap(
            pos=[0.0, 0.18, 0.42, 0.68, 1.0],
            color=[(3, 10, 5), (12, 53, 25), (25, 130, 62), (150, 205, 65), (250, 245, 175)],
        )
        self.waterfall_image.setLookupTable(phosphor_map.getLookupTable())
        self.waterfall_plot.addItem(self.waterfall_image)
        self.waterfall_image.setImage(self.waterfall, autoLevels=False, levels=(0, 1000))
        layout.addWidget(self.waterfall_plot)
        return page

    def _build_filter_tab(self) -> QWidget:
        page = QWidget()
        page.setObjectName("CRTPage")
        layout = QVBoxLayout(page)
        layout.setContentsMargins(6, 6, 6, 6)
        self.filter_plot = pg.PlotWidget()
        self.filter_plot.setBackground("#fbfaf2")
        self.filter_plot.showGrid(x=True, y=True, alpha=0.24)
        self.filter_plot.setLabel("bottom", "FREQUENCY", units="Hz", color="#3c4649")
        self.filter_plot.setLabel("left", "MAGNITUDE", units="dB", color="#3c4649")
        self.filter_plot.setTitle("QUANTIZED 2ND-ORDER BUTTERWORTH RESPONSE  ·  Q2.30", color="#283c47", size="11pt")
        filter_item = self.filter_plot.getPlotItem()
        filter_item.setMenuEnabled(False)
        for axis_name in ("bottom", "left"):
            axis = filter_item.getAxis(axis_name)
            axis.setPen(pg.mkPen("#60748b"))
            axis.setTextPen(pg.mkPen("#3c4649"))
        self.filter_plot.addLegend(labelTextColor="#343d41")
        self.filter_curve = self.filter_plot.plot([], [], pen=pg.mkPen("#ac650c", width=2,style=Qt.DashLine),name="Draft model")
        self.filter_applied_curve = self.filter_plot.plot([],[],pen=pg.mkPen("#34744c",width=2),name="Applied model")
        self.cutoff_line = pg.InfiniteLine(
            angle=90, movable=False, pen=pg.mkPen("#a35b0b", width=1.5, style=Qt.DashLine)
        )
        self.filter_plot.addItem(self.cutoff_line)
        layout.addWidget(self.filter_plot, stretch=1)
        self.filter_info_label = QLabel("Transfer response calculated from the quantized Q2.30 coefficients.")
        self.filter_info_label.setObjectName("PanelHint")
        layout.addWidget(self.filter_info_label)
        self.coefficient_label.setParent(page)
        self.coefficient_label.show()
        layout.addWidget(self.coefficient_label)
        return page

    @staticmethod
    def _section_label(text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName("SectionHeading")
        return label

    @staticmethod
    def _legend_dot(color: str, text: str) -> QWidget:
        widget = QWidget()
        row = QHBoxLayout(widget)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(6)
        dot = QLabel("●")
        dot.setStyleSheet(f"color: {color}; font-size: 13px;")
        row.addWidget(dot)
        label = QLabel(text)
        label.setObjectName("SmallMuted")
        row.addWidget(label)
        return widget

    def _build_diagnostics_tab(self):
        page=QWidget(); layout=QVBoxLayout(page); layout.setContentsMargins(14,14,14,14)
        heading=QLabel("Device diagnostics"); heading.setObjectName("SectionTitle"); layout.addWidget(heading)
        self.diagnostic_label=QLabel("Awaiting diagnostic report"); self.diagnostic_label.setWordWrap(True); self.diagnostic_label.setTextInteractionFlags(Qt.TextSelectableByMouse); layout.addWidget(self.diagnostic_label)
        self.stage_label=QLabel("Stage timing: —"); self.stage_label.setWordWrap(True); layout.addWidget(self.stage_label)
        self.usb_profile_label=QLabel("USB endpoint timing: —"); self.usb_profile_label.setWordWrap(True); layout.addWidget(self.usb_profile_label)
        note=QLabel("Counters are cumulative since firmware boot. USB queue drops can accumulate when the host is not reading. Stage elapsed times include preemption; timing headroom is not CPU idle percentage."); note.setWordWrap(True); note.setObjectName("PanelHint"); layout.addWidget(note)
        layout.addStretch(1); return page

    def _on_tab_changed(self, index):
        if index==1 and self.latest_frame is not None:
            self._update_waterfall(self.latest_frame.fs_hz)

    def _toggle_tools(self, enabled):
        self.tabs.setVisible(enabled)
        self.tools_button.setText("LAB TOOLS ‹" if enabled else "LAB TOOLS ›")
        if enabled:
            width=self.splitter.width()
            drawer=max(440,min(620,int(width*.40)))
            self.splitter.setSizes([max(535,width-drawer),drawer])

    def _toggle_setup(self, visible):
        self.setup_panel.setVisible(visible)
        self.setup_button.setText("Hide setup" if visible else "Show setup")

    def _toggle_stats(self, visible):
        self.performance_panel.setVisible(visible)
        self.stats_button.setText("Hide stats" if visible else "Show stats")

    def _open_accuracy(self):
        self.tools_button.setChecked(True); self.tabs.setCurrentIndex(0)

    def _save_png(self):
        filename,_=QFileDialog.getSaveFileName(self,"Save instrument screenshot",str(Path.home()/f"analyzer_{datetime.now():%Y%m%d_%H%M%S}.png"),"PNG (*.png)")
        if filename and not self.grab().save(filename,"PNG"): QMessageBox.warning(self,"Save failed","Could not save PNG.")

    def _apply_stylesheet(self) -> None:
        # Use native Fusion tabs (no custom QTabBar rules that break DPI metrics).
        self.setStyleSheet("""
            QMainWindow, QWidget#InstrumentChassis {background:#dedbd0;color:#23333b;}
            QWidget {color:#23333b;font-family:'Segoe UI','Arial';font-size:9pt;}
            QGroupBox#InstrumentGroup {font-weight:600;}
            #InstrumentTitle {font-size:17pt;font-weight:700;color:#203b4c;}
            #InstrumentSubtitle,#PanelHint,#ProtocolDiagnostics {color:#4e5858;font-size:9pt;}
            #SectionTitle {font-size:13pt;font-weight:700;color:#203b4c;}
            #PanelLabel,#MeterPanelTitle {color:#45504f;font-size:9pt;font-weight:700;}
            #CutoffReadout {color:#203b4c;font-size:15pt;font-weight:700;font-family:Consolas;}
            #CoefficientBox {background:#f8f6eb;border:1px solid #aaa99a;padding:5px;font-family:Consolas;font-size:9pt;}
            QPushButton {background:qlineargradient(x1:0,y1:0,x2:0,y2:1,stop:0 #faf9f1,stop:1 #d0cfc3);border:1px solid #858980;border-radius:2px;padding:5px 8px;font-weight:600;}
            QPushButton:hover {background:#fdfcf5;border-color:#365f79;}
            QPushButton:pressed,QPushButton:checked {background:#c2ced1;}
            QPushButton:disabled {color:#8b8c84;background:#dedcd3;}
            #PrimaryButton {background:#315b70;border:1px solid #1e3f50;color:white;}
            #PrimaryButton:hover {background:#42728a;}
            #PrimaryButton:disabled {background:#c5c8c3;color:#777d78;}
            #AccentButton {background:#d5e1e3;border:1px solid #69828a;}
            QComboBox,QSpinBox,QDoubleSpinBox,QLineEdit {background:#fffdf4;color:#24363b;border:1px solid #969b92;border-radius:1px;padding:3px;min-height:19px;selection-background-color:#396c87;}
            QComboBox QAbstractItemView {background:#fffdf4;selection-background-color:#396c87;selection-color:white;}
            QRadioButton,QCheckBox {spacing:5px;}
            #MeterPanel {background:#ebe8dc;border:1px solid #999b91;}
            #DigitalMeter {background:#f8f7e8;color:#203f4c;border:1px inset #a4a79a;padding:5px;font-family:Consolas;font-size:10pt;}
            #CRTPage {background:#e2dfd4;border:1px solid #9b9e95;}
            #StatusLabel {color:#374e59;font-weight:600;}
            #ErrorLabel {color:#a02520;font-weight:600;}
            #MetricCard {background:#faf8ec;border:1px inset #a4a79a;}
            #MetricTitle {color:#4c5756;font-size:9pt;font-weight:600;}
            #MetricValue {color:#203f4c;font-family:Consolas;font-size:11pt;font-weight:700;}
            QTableWidget {background:#fffdf5;alternate-background-color:#f0eee4;gridline-color:#c5c4b9;selection-background-color:#c5dbe6;selection-color:#20333e;border:1px solid #a0a398;}
            QHeaderView::section {background:#dfdfd4;color:#283c47;padding:4px;border:1px solid #aaa99b;}
            #ConnectionBadge {background:#ead6ce;color:#8c2f24;border:1px solid #ae8173;padding:5px 9px;font-weight:700;}
            #ConfigReadout {background:#f7f2de;border:1px solid #a99e7c;padding:5px;font-family:Consolas;font-size:9pt;}
            QToolTip {background:#fffceb;color:#182c36;border:1px solid #857b60;padding:5px;font-size:10pt;}
            QSplitter::handle:horizontal {background:#b9b8ac;width:8px;}
            QSplitter::handle:horizontal:hover {background:#8296a0;}
        """)

    def _install_help(self):
        from instrument_help import HELP
        for name,tip in HELP.items():
            widget=getattr(self,name,None)
            if widget is not None:
                widget.setToolTip(tip)
                if isinstance(widget,MetricCard):
                    widget.title_label.setToolTip(tip); widget.value_label.setToolTip(tip)
        for rate,button in self.sample_rate_buttons.items():
            button.setToolTip(f"Draft Fs = {rate:,} Hz. Δf = Fs/128 = {rate/128:.3f} Hz; Nyquist = Fs/2 = {rate/2:,.0f} Hz. Apply to change hardware.")

    def _pick_bin(self,event):
        if event.button()!=Qt.LeftButton or self._displayed_frame is None: return
        vb=self.spectrum_plot.getPlotItem().vb
        if not vb.sceneBoundingRect().contains(event.scenePos()): return
        self._cursor_hz=float(vb.mapSceneToView(event.scenePos()).x())
        self._update_cursor(self._displayed_frame)

    def _update_cursor(self,frame):
        if self._cursor_hz is None: return
        k=int(np.clip(round(self._cursor_hz/(frame.fs_hz/128)),0,64))
        f=frame.frequencies_hz[k]; a=frame.magnitudes_mV[k]
        self.cursor_line.setValue(f); self.cursor_line.show()
        self.cursor_readout.setText(f"CURSOR  bin {k:02d}  |  {f:,.3f} Hz  |  {a:.3f} mV peak (raw bin; not interpolated)")

    def _revert_draft(self):
        if self._applied_config is None or self._pending_transaction is not None: return
        fs,en,fc,_=self._applied_config
        self.sample_rate_buttons[fs].setChecked(True); self.cutoff_spin.setValue(fc); self.lpf_checkbox.setChecked(en)
        self._on_config_changed()

    def _draft_tuple(self):
        fs=self._sample_rate_hz(); fc=self.cutoff_spin.value()
        key=(fs,self.lpf_checkbox.isChecked(),fc)
        cached=getattr(self,"_draft_cache",None)
        if cached is None or cached[:3]!=key: self._draft_cache=(*key,design_quantized_biquad(fs,fc))
        return self._draft_cache

    def _refresh_overlays(self,force=False):
        if not hasattr(self,"overlay_checkbox"): return
        try: draft=self._draft_tuple()
        except (ValueError,OverflowError): return
        f=self.latest_frame; shown=self._displayed_frame
        fresh=self.connected and f is not None and time.monotonic()-self._last_frame_wall_time<=.5
        ack=self._applied_config
        confirmed,dirty,phase=configuration_view(draft,ack,(f.fs_hz,f.lpf_active) if f else None,fresh,self._pending_transaction,self._config_phase)
        enabled=self.overlay_checkbox.isChecked()
        key=(draft,ack,confirmed,enabled,self._pending_transaction,self._config_phase, None if f is None else (f.fs_hz,f.lpf_active),None if shown is None else (shown.fs_hz,shown.lpf_active),self.display_frozen)
        if not force and key==self._overlay_key: return
        self._overlay_key=key
        def desc(c): return f"Fs {c[0]/1000:g} kHz / LPF {'ON' if c[1] else 'OFF'} / fc {c[2]:,} Hz"
        active=desc(ack) if confirmed else (f"Fs {f.fs_hz/1000:g} kHz / LPF {'ON' if f.lpf_active else 'OFF'} / fc unconfirmed" if fresh else "no fresh telemetry")
        self.config_readout.setStyleSheet("background:#e2ead8;color:#245c37;" if confirmed and not dirty and self._pending_transaction is None else "background:#f7ecd0;color:#70501c;")
        self.config_readout.setText(f"{phase}   |   DRAFT (local): {desc(draft)}   |   ACTIVE: {active}" + (f"   |   ACK: {desc(ack)}" if ack and not confirmed else ""))
        self.revert_button.setEnabled(bool(ack and dirty and self._pending_transaction is None))
        self.apply_button.setEnabled(self.connected and self._pending_transaction is None)
        for w in (*self.sample_rate_buttons.values(),self.lpf_checkbox,self.cutoff_spin,self.cutoff_dial):
            w.setEnabled(self._pending_transaction is None)
        show_actual=bool(confirmed and shown and not self.display_frozen and (shown.fs_hz,shown.lpf_active)==ack[:2])
        for curve in (self.applied_gain,self.draft_gain,self.filter_applied_curve): curve.setData([],[])
        for item in (self.applied_cutoff,self.draft_cutoff,self.draft_nyquist): item.hide()
        if confirmed:
            x,y=quantized_filter_response(ack[0],ack[3],ack[2]); y=y if ack[1] else np.zeros_like(y)
            self.filter_applied_curve.setData(x,y)
            if enabled and show_actual:
                self.applied_gain.setData(x,np.maximum(y,-80))
                if ack[1]: self.applied_cutoff.setValue(ack[2]); self.applied_cutoff.show()
        if enabled and dirty:
            x,y=quantized_filter_response(draft[0],draft[3],draft[2])
            self.draft_gain.setData(x,np.maximum(y,-80))
            self.draft_cutoff.setValue(draft[2]); self.draft_cutoff.show()
            if shown is not None and draft[0]!=shown.fs_hz:
                self.draft_nyquist.setValue(draft[0]/2); self.draft_nyquist.show()
        self.gain_view.setVisible(enabled)
        self.spectrum_plot.getPlotItem().showAxis("right",show=enabled)
        self.filter_plot.setXRange(0,max(draft[0],ack[0] if ack else 0)/2,padding=.02)
        if shown is None: self.spectrum_plot.setXRange(0,(f.fs_hz if fresh else draft[0])/2,padding=.01)

    def set_validation_overlay(self,refs):
        for item in self._reference_items: self.spectrum_plot.removeItem(item)
        self._reference_items=[]
        mode=self.units_combo.currentText() if hasattr(self,"units_combo") else "mV peak"
        spots=[]
        for i,r in enumerate(refs):
            if self.latest_frame is not None:
                tol=FREQ_LIMIT * self.latest_frame.fs_hz/128
                region=pg.LinearRegionItem(values=(r.frequency_hz-tol,r.frequency_hz+tol),movable=False,brush=pg.mkBrush(130,75,149,18),pen=pg.mkPen(None))
                region.setZValue(-5); self.spectrum_plot.addItem(region,ignoreBounds=True); self._reference_items.append(region)
            y=float(display_spectrum_values(np.array([r.expected_mV_peak]),mode)[0])
            line=pg.InfiniteLine(pos=r.frequency_hz,angle=90,pen=pg.mkPen("#824b95",style=Qt.DotLine),label=f"R{i+1}",labelOpts={"position":.48,"color":"#824b95"})
            self.spectrum_plot.addItem(line,ignoreBounds=True); self._reference_items.append(line)
            spots.append({"pos":(r.frequency_hz,y)})
        self.reference_scatter.setData(spots=spots)
        self.match_scatter.setData(spots=[])

    def set_validation_matches(self,rows):
        mode=self.units_combo.currentText()
        spots=[]
        for row in rows:
            if row['measured_hz'] is None: continue
            y=float(display_spectrum_values(np.array([row['measured_mV_peak']]),mode)[0])
            color='#24633a' if row['status']=='PASS' else '#a32925' if row['status']=='FAIL' else '#9b5d0b'
            spots.append(dict(pos=(row['measured_hz'],y),pen=pg.mkPen(color,width=2),brush=pg.mkBrush(0,0,0,0)))
        self.match_scatter.setData(spots=spots)

    def _populate_ports(self) -> None:
        current = self.port_combo.currentData() if hasattr(self, "port_combo") else None
        self.port_combo.blockSignals(True)
        self.port_combo.clear()
        try:
            ports = list_serial_ports()
        except Exception as exc:
            ports = []
            self._set_status(f"Could not enumerate serial ports: {exc}")

        for item in ports:
            display = f"{item['device']}  ·  {item['description']}"
            self.port_combo.addItem(display, item["device"])

        if current:
            index = self.port_combo.findData(current)
            if index >= 0:
                self.port_combo.setCurrentIndex(index)
        self.port_combo.blockSignals(False)

        if not ports:
            self.port_combo.addItem("No serial ports found", "")

    def _toggle_connection(self) -> None:
        if self.connected:
            self.worker.disconnect_device()
            return

        port = self.port_combo.currentData()
        if not port:
            QMessageBox.information(self, "No serial port", "Connect the PSoC board and scan for serial ports.")
            return
        self.error_label.clear()
        self._set_status(f"Opening {port}…")
        if not self.worker.connect_to_port(str(port)):
            self._set_status("Connection request could not be queued.")

    def _on_connection_changed(self, connected: bool, port: str) -> None:
        self.connected = bool(connected)
        self._stats_previous = None
        self._host_rate = None
        self._applied_config = None
        self._requested_config = None
        self._config_phase = "LOCAL"
        self._pending_transaction=None; self.config_timer.stop()
        self.latest_frame = self.pending_frame = self._displayed_frame = None
        self._history_key = self._plot_fs = None
        self._diag_previous = None
        self.validation.abort("Connection changed; capture stopped.")
        self.validation._preview_key=None
        self.card_host.set_value("—")
        self.card_host_score.set_value("—")
        for card in (self.card_fs,self.card_update,self.card_score,self.card_latency,self.card_dropped): card.set_value("—")
        self.diagnostic_label.setText("Device counters: awaiting diagnostic report")
        self.stage_label.setText("Stage timing: —")
        self.usb_profile_label.setText("USB endpoint timing: —")
        self.utilization_label.setText("Awaiting fresh device telemetry")
        self.max_hold_mV.fill(0); self.waterfall.fill(0)
        self.spectrum_curve.setData([], []); self.spectrum_glow_curve.setData([], []); self.max_hold_curve.setData([], [])
        self._draw_peak_markers([], "mV peak")
        self.waterfall_image.setImage(self.waterfall,autoLevels=False,levels=(0,1000))
        for label in (self.metric_peak,self.metric_peak_2,self.metric_peak_3,self.metric_thd,self.metric_snr): label.setText(label.text().split("\n",1)[0]+"\n—\n—")
        self.frame_label.setText("WAITING FOR TELEMETRY")
        self.connected_port = port if connected else ""
        self.connect_button.setText("Disconnect" if connected else "Connect")
        self.connection_badge.setText(f"● DEVICE READY  ·  {port}" if connected else "● DISCONNECTED")
        self.connection_badge.setStyleSheet(
            "background:#d9e7d6;color:#245c37;border:1px solid #7e9c7c;padding:6px 10px;font-weight:700;"
            if connected else "background:#ead6ce;color:#8c2f24;border:1px solid #ae8173;padding:6px 10px;font-weight:700;"
        )
        self.connection_detail.setText(
            f"USB CDC ACTIVE  ·  {port}" if connected else "USB FULL-SPEED  ·  CDC SERIAL"
        )
        if connected:
            self._set_status(f"DEVICE CONNECTED  ·  {port}  ·  Press APPLY TO DEVICE to commit settings.")
        else:
            self.config_timer.stop()
            self._pending_transaction = None
            self.apply_button.setEnabled(True)
            self._set_status("DEVICE DISCONNECTED  ·  Acquisition telemetry stopped.")
        self.set_validation_overlay([]); self.cursor_line.hide(); self._cursor_hz=None
        self._refresh_overlays(force=True)

    def _on_worker_error(self, message: str) -> None:
        self.error_label.clear()
        self._set_status(message)

    def _on_command_sent(self, _packet: bytes) -> None:
        if self._pending_transaction is not None:
            if self._config_phase.startswith("QUEUED"): self._config_phase="SENT / waiting for ACK"; self._refresh_overlays(force=True)
            self._set_status("Configuration transmitted; waiting for device acknowledgement.")

    def _config_timeout(self) -> None:
        self._pending_transaction = None
        self._applied_config = None
        self._requested_config = None
        self.apply_button.setEnabled(True)
        self._config_phase="TIMEOUT"; self._refresh_overlays(force=True)
        self._set_status("No configuration ACK received. Device state unknown; inspect telemetry before retrying.")

    def _on_config_ack(self, ack: ConfigAck) -> None:
        if ack.transaction_id != self._pending_transaction:
            return
        if ack.status == ACK_ACCEPTED:
            self._config_phase="ACCEPTED / waiting for frame boundary"; self._refresh_overlays(force=True)
            self._set_status("Configuration accepted; waiting for safe DSP boundary.")
            self.config_timer.start(3000)
            return
        self.config_timer.stop()
        self._pending_transaction = None
        self.apply_button.setEnabled(True)
        if ack.status == ACK_APPLIED:
            self._config_phase="APPLIED ACK"
            requested = self._requested_config
            self._applied_config = requested if requested and requested[:3]==(ack.active_fs_hz,ack.active_lpf,ack.cutoff_hz) else None
            if self._applied_config is None: self._config_phase="ACK MISMATCH"
            self._last_config_change = time.monotonic()
            self.latest_frame = None
            self._host_rate = None; self._stats_previous = None
            self._set_status(f"APPLIED · {ack.active_fs_hz:,} Hz · LPF {'ON' if ack.active_lpf else 'OFF'} · cutoff {ack.cutoff_hz:,} Hz")
            self.max_hold_mV.fill(0)
            self.waterfall.fill(0)
            self.max_hold_curve.setData([],[])
            self.waterfall_image.setImage(self.waterfall,autoLevels=False,levels=(0,1000))
            self.pending_frame = None
        else:
            self._config_phase="REJECTED"
            self._applied_config = None
            self._set_status(f"Configuration not applied · status {ack.status}, detail {ack.detail}")

        self._refresh_overlays(force=True)

    def _on_diagnostic(self, frame: DiagnosticFrame) -> None:
        d = frame.values
        hz = d["cpu_hz"]
        times = "DWT unavailable" if not hz else " | ".join(
            f"{name}: {d[key]*1e6/hz:.1f} µs" for name, key in
            (("Copy", "copy_cycles"), ("LPF", "lpf_cycles"), ("DC", "dc_cycles"),
             ("Window", "window_cycles"), ("FFT", "fft_cycles"), ("Magnitude", "magnitude_cycles"),
             ("USB", "usb_last_cycles")))
        self.diagnostic_label.setText(
            f"DMA notify drops {d['dma_notification_drops']:,} · overruns {d['dma_overruns']:,} · "
            f"transition discards {d['transition_drops']:,} · copy failures {d['copy_failures']:,} · "
            f"DSP completed {d['dsp_completed']:,} · USB queue drops {d['usb_queue_drops']:,} · "
            f"USB sent {d['usb_sent']:,} · config TX discards {d['config_tx_drops']:,} · "
            f"reconnect drops {d['reconnect_drops']:,} · ACK drops {d['ack_drops']:,}\n{times}")
        self.stage_label.setText("Latest stage timing · " + times)
        prev = getattr(self, "_diag_previous", None)
        if prev and "usb_diag_cycle" in d and "usb_diag_cycle" in prev and hz:
            delta = lambda k: (d[k]-prev[k]) & 0xffffffff
            dt=delta("usb_diag_cycle")/hz
            if 0<dt<5:
                def mean(total,count):
                    n=delta(count)
                    return f"{delta(total)*1e6/hz/n:.1f} µs" if n else "—"
                self.usb_profile_label.setText(f"USB · arm→IRQ {mean('usb_arm_irq_cycles_sum','usb_packet_matches')} · IRQ→service {mean('usb_irq_service_cycles_sum','usb_packet_matches')} · IRQ→rearm {mean('usb_irq_rearm_cycles_sum','usb_rearm_samples')} · unmatched {delta('usb_packet_unmatched')}")
        self._diag_previous = d.copy()
        self.diagnostic_label.setToolTip(
            "Counters cumulative since boot; overrun and copy failures can overlap. USB queue drops may occur without host reads.\n"
            f"Minimum unused stack words: DSP {d['dsp_stack_words']}, USB {d['usb_stack_words']} · "
            f"Max DSP time {d['dsp_max_us']} µs; stage elapsed cycles include preemption.")

    def _on_statistics(self, stats: dict) -> None:
        now = stats.get('timestamp_monotonic',time.monotonic())
        count = stats.get('valid_frames', 0)
        prev = self._stats_previous
        key = self._history_key
        self._host_rate = ((count-prev[1])/(now-prev[0]) if self.connected and prev and key is not None and key==prev[2] and now>prev[0] and count>=prev[1] else None)
        self._stats_previous = (now,count,key) if self.connected else None
        rx = '—' if self._host_rate is None else f'{self._host_rate:,.1f}'
        self.protocol_stats.setText(f"Host RX {rx}/s  |  Frames {count:,}  |  CRC {stats.get('crc_errors',0):,}  |  Format {stats.get('format_errors',0):,}")
        self.card_dropped.set_value(f"{stats.get('sequence_gaps',0):,}")
        self._update_host_cards()

    def _update_host_cards(self):
        f=self.latest_frame; rate=self._host_rate
        if not self.connected or f is None or rate is None or time.monotonic()-self._last_frame_wall_time>.5:
            self.card_host.set_value('—'); self.card_host_score.set_value('—'); return
        theoretical=f.fs_hz/128
        self.card_host.set_value(f'{rate:,.1f} /s\nmax {theoretical:,.1f}')
        self.card_host_score.set_value(f'{rate*f.fs_hz:,.0f}')
        self.card_host_score.setToolTip(f'Host-validated spectra/s × sampling rate; nominal maximum {f.fs_hz**2/128:,.0f}. Short-window measurements may exceed 100%.')

    # ------------------------------------------------------------------
    # Configuration controls
    # ------------------------------------------------------------------

    def _sample_rate_hz(self) -> int:
        rate = self.sample_rate_group.checkedId()
        return int(rate if rate > 0 else SUPPORTED_SAMPLE_RATES[-1])

    def _update_cutoff_limits(self) -> None:
        fs_hz = self._sample_rate_hz()
        maximum = int(fs_hz * 45 / 100)
        previous = self.cutoff_spin.value()
        clamped = min(max(previous, 100), maximum)
        self.cutoff_spin.blockSignals(True)
        self.cutoff_dial.blockSignals(True)
        self.cutoff_spin.setRange(100, maximum)
        self.cutoff_dial.setRange(100, maximum)
        self.cutoff_spin.setValue(clamped)
        self.cutoff_dial.setValue(clamped)
        self.cutoff_spin.blockSignals(False)
        self.cutoff_dial.blockSignals(False)
        self.cutoff_value_label.setText(f"{clamped:,} Hz")
        self.sample_rate_readout.setText(f"REQUESTED  ·  {fs_hz / 1000:g} kHz")

    def _on_dial_cutoff_changed(self, value: int) -> None:
        self.cutoff_spin.blockSignals(True)
        self.cutoff_spin.setValue(value)
        self.cutoff_spin.blockSignals(False)
        self.cutoff_value_label.setText(f"{value:,} Hz")
        self._on_config_changed()

    def _on_spin_cutoff_changed(self, value: int) -> None:
        self.cutoff_dial.blockSignals(True)
        self.cutoff_dial.setValue(value)
        self.cutoff_dial.blockSignals(False)
        self.cutoff_value_label.setText(f"{value:,} Hz")
        self._on_config_changed()

    def _on_sample_rate_toggled(self, fs_hz: int, checked: bool) -> None:
        del fs_hz
        if not checked:
            return
        # The default radio button is selected while the fascia is still being
        # constructed. Defer dependent-control updates until those widgets exist.
        if hasattr(self, "cutoff_spin") and hasattr(self, "cutoff_dial"):
            self._update_cutoff_limits()
        if hasattr(self, "config_timer"):
            self._on_config_changed()

    def _on_config_changed(self, *_args) -> None:
        if not hasattr(self, "config_timer"):
            return
        if self._pending_transaction is None: self._config_phase="LOCAL"
        self._refresh_filter_views()
        if self.connected:
            self._set_status("DRAFT EDITED  ·  Press APPLY TO DEVICE to commit it.")
        else:
            self._set_status("LOCAL CONFIGURATION  ·  Connect the PSoC to transmit changes.")

    def _transmit_configuration(self) -> None:
        if not self.connected:
            self._set_status("Configuration is ready locally; connect the PSoC to transmit it.")
            return

        if self._pending_transaction is not None:
            return
        fs_hz = self._sample_rate_hz()
        fc_hz = self.cutoff_spin.value()
        enabled = self.lpf_checkbox.isChecked()

        try:
            coefficients = design_quantized_biquad(fs_hz, fc_hz)
            transaction = self._next_transaction
            packet = encode_set_config(fs_hz, fc_hz, enabled, coefficients, transaction)
        except (ValueError, OverflowError) as exc:
            self._on_worker_error(f"Cannot create configuration packet: {exc}")
            return

        if self.worker.send_command(packet):
            self.validation.abort("Configuration sent; capture stopped.")
            self.set_validation_overlay([]); self.validation._preview_key=None
            self._requested_config = (fs_hz, enabled, fc_hz, coefficients)
            self._pending_transaction = transaction
            self._config_phase="QUEUED / waiting to send"
            self._refresh_overlays(force=True)
            self._next_transaction = transaction % 255 + 1
            self.apply_button.setEnabled(False)
            self.config_timer.start(3000)
            state = "enabled" if enabled else "bypassed"
            self._set_status(f"Configuration queued: fs={fs_hz:,} Hz, fc={fc_hz:,} Hz, LPF {state}.")
        else:
            self._set_status("Configuration could not be queued for transmission.")

    def _refresh_filter_views(self) -> None:
        if not hasattr(self, "coefficient_label"):
            return
        fs_hz = self._sample_rate_hz()
        fc_hz = self.cutoff_spin.value()
        try:
            coefficients = design_quantized_biquad(fs_hz, fc_hz)
            coeff_text = "\n".join(
                f"{name} = {value:+d}"
                for name, value in zip(("b0", "b1", "b2", "a1", "a2"), coefficients)
            )
            self.coefficient_label.setText(coeff_text)
            frequency, response_db = quantized_filter_response(fs_hz, coefficients, fc_hz)
            self.filter_curve.setData(frequency, response_db)
            self.cutoff_line.setValue(fc_hz)
            self.filter_plot.setXRange(0, fs_hz / 2, padding=0.02)
            min_db = max(-100.0, float(np.min(response_db)) - 3.0)
            self.filter_plot.setYRange(min_db, 3.0, padding=0.02)
            state = "ENABLED" if self.lpf_checkbox.isChecked() else "BYPASSED"
            self.filter_info_label.setText(
                f"Draft design: fs = {fs_hz:,} Hz  ·  fc = {fc_hz:,} Hz  ·  LPF {state}  ·  "
                f"quantized gain at cutoff = {np.interp(fc_hz, frequency, response_db):.3f} dB"
            )
        except (ValueError, FloatingPointError) as exc:
            self.coefficient_label.setText(f"FILTER DESIGN ERROR: {exc}")
            self.filter_curve.setData([], [])
        self._refresh_overlays(force=True)

    def _on_telemetry_received(self, frame: TelemetryFrame) -> None:
        # Keep only the newest frame for plotting; the worker's parser still
        # accounts for every received frame and all sequence discontinuities.
        self._last_frame_wall_time = time.monotonic()
        key=(frame.fs_hz,frame.lpf_active)
        if self._history_key != key:
            self.max_hold_mV.fill(0); self.waterfall.fill(0)
            self._history_key=key; self._host_rate=None; self._stats_previous=None
            if self._applied_config and self._applied_config[:2]!=key: self._applied_config=None
        self.latest_frame = frame
        self.pending_frame = frame

    def _render_pending_frame(self) -> None:
        stale=not self.connected or self.latest_frame is None or time.monotonic()-self._last_frame_wall_time>.5
        state='NO LIVE DATA' if stale else 'FROZEN SNAPSHOT' if self.display_frozen else 'LIVE'
        if state!=self._view_state:
            self._view_state=state
            self.spectrum_plot.setTitle(f'{state}  |  TRACE A · raw 128-point FFT',color='#283c47',size='11pt')
            if stale:
                self.utilization_label.setText('No fresh telemetry · displayed trace, if any, is historical')
                self._update_host_cards()
                for card in (self.card_fs,self.card_update,self.card_score,self.card_latency): card.set_value("—")
        self._refresh_overlays()
        if self.display_frozen or self.pending_frame is None or stale:
            return
        frame = self.pending_frame
        self.pending_frame = None
        self.validation.sample(frame, np.asarray(frame.magnitudes_mV), self._last_frame_wall_time)
        self._render_frame(frame)

    def _units_changed(self,*_args):
        self.lock_y_checkbox.setChecked(False)
        self.spectrum_plot.enableAutoRange(axis=pg.ViewBox.YAxis,enable=True)
        self._redraw_current_frame()

    def _redraw_current_frame(self, *_args) -> None:
        if self.latest_frame is not None and not self.display_frozen:
            self._render_frame(self.latest_frame, update_history=False)

    def _render_frame(self, frame: TelemetryFrame, update_history: bool = True) -> None:
        magnitudes = np.asarray(frame.magnitudes_mV, dtype=np.float64)
        if magnitudes.size != NUM_BINS:
            return
        self._displayed_frame = frame
        self._displayed_at = datetime.now().astimezone().isoformat()
        self._displayed_mode = self.units_combo.currentText()
        self._displayed_config = self._applied_config if self._applied_config and self._applied_config[:2]==(frame.fs_hz,frame.lpf_active) else None
        self.latest_magnitudes_mV = magnitudes

        if update_history:
            if self.max_hold_enabled:
                self.max_hold_mV = np.maximum(self.max_hold_mV, magnitudes)
            self.waterfall = np.roll(self.waterfall, -1, axis=0)
            self.waterfall[-1, :] = magnitudes.astype(np.float32)

        frequencies = np.asarray(frame.frequencies_hz, dtype=np.float64)
        mode = self.units_combo.currentText()
        displayed = display_spectrum_values(magnitudes, mode)
        if getattr(self,"_plot_units",None)!=mode:
            self.spectrum_plot.setLabel("left", "Magnitude", units=mode,color="#3c4649")
            self._plot_units=mode
        self.spectrum_glow_curve.setData(frequencies, displayed)
        self.spectrum_curve.setData(frequencies, displayed)

        if self.max_hold_checkbox.isChecked():
            max_display = display_spectrum_values(self.max_hold_mV, mode)
            self.max_hold_curve.setData(frequencies, max_display)
            self.max_hold_curve.setVisible(True)
        else:
            self.max_hold_curve.setVisible(False)

        peaks = parabolic_peaks(magnitudes, frame.fs_hz)
        self._draw_peak_markers(peaks, mode)
        self._update_cursor(frame)
        self._refresh_overlays()
        thd, snr = calculate_thd_snr(magnitudes, frame.fs_hz, peaks)
        self._update_signal_metrics(frame, peaks, thd, snr)

        self.card_fs.set_value(f"{frame.fs_hz / 1000:.1f} kHz")
        theoretical = frame.fs_hz / 128
        utilization = 100 * frame.update_rate_hz / theoretical
        self.card_update.set_value(f"{frame.update_rate_hz:,} /s\nmax {theoretical:,.2f}")
        self.card_update.setToolTip(f"Firmware integer rate estimate. Utilization = 100 × DSP spectra/s ÷ (Fs/128) = {utilization:.2f}%. Does not measure host receipt.")
        score = frame.fs_hz * frame.update_rate_hz
        self.card_score.set_value(f"{score:,}\nmax {frame.fs_hz**2 / 128:,.0f}")
        self.card_score.setToolTip(
            f"Performance score = sampling rate × spectrum update rate\n"
            f"{frame.fs_hz:,} × {frame.update_rate_hz:,} = {score:,}"
        )
        interval=1e6/theoretical
        margin=100*(1-frame.dsp_time_us/interval)
        self.card_latency.set_value(f"{frame.dsp_time_us:,} µs\n{margin:.1f}% margin")
        self.card_latency.setToolTip("Frame interval = 128/Fs × 1e6 µs. Margin = 100 × (1 − DSP elapsed time / interval). Includes preemption; excludes copy and separate USB work. Not CPU idle %.")
        self.utilization_label.setText(f"Active: {frame.fs_hz:,} Hz · LPF {'ON' if frame.lpf_active else 'OFF'} · bin {theoretical:.3f} Hz · frame {interval:,.0f} µs · DSP throughput {min(utilization,100):.1f}% · plot refresh ≈60 Hz max")
        self._update_host_cards()
        self.frame_label.setText(f"FRAME {frame.sequence:03d}  ·  NYQUIST {frame.nyquist_hz:,.0f} Hz")
        if self._plot_fs != frame.fs_hz:
            self.spectrum_plot.setXRange(0, frame.nyquist_hz, padding=0.01)
            self._cursor_hz=None; self.cursor_line.hide()
            self.cursor_readout.setText("Click trace to inspect a raw FFT bin. F5: full span.")
            self._plot_fs = frame.fs_hz

        if update_history and self.tabs.isVisible() and self.tabs.currentIndex()==1:
            self._update_waterfall(frame.fs_hz)

    def _draw_peak_markers(self, peaks: list[dict[str, float | int]], mode: str) -> None:
        spots = []
        styles = [("o", "#ac3c35"), ("t", "#b36e16"), ("s", "#28766e")]
        for rank,item in enumerate(peaks[:3]):
            x = float(item["frequency_hz"])
            amplitude = float(item["amplitude_mV_peak"])
            y = float(display_spectrum_values(np.asarray([amplitude]), mode)[0])
            symbol,color=styles[rank]
            spots.append({"pos": (x, y), "data": item, "symbol":symbol,
                          "brush":pg.mkBrush(color), "pen":pg.mkPen("#fdfcf6",width=1)})
        self.peak_scatter.setData(spots=spots)
        self._peak_label_positions = [spot["pos"] for spot in spots]
        for rank, label in enumerate(self.peak_text_items):
            if rank >= len(spots):
                label.hide()
                continue
            x, y = spots[rank]["pos"]
            if mode == "V RMS":
                amplitude_text = f"{y:.5g} V RMS"
            elif mode == "dBV":
                amplitude_text = f"{y:.2f} dBV"
            else:
                amplitude_text = f"{y:,.2f} mV pk"
            text = f"P{rank + 1}  {x:,.2f} Hz\n{amplitude_text}"
            if label.textItem.toPlainText() != text:
                label.setText(text)
        self._position_peak_labels()

    def _position_peak_labels(self, *_args) -> None:
        """Place fixed-size annotations in scene pixels, clamped inside the plot.

        Re-run on pan/zoom/resize, including while a trace is frozen. The peak
        data, raw trace, Y scale and reference matching are not altered.
        """
        if not hasattr(self, "peak_labels_checkbox"):
            return
        vb = self.spectrum_plot.getPlotItem().vb
        bounds = vb.sceneBoundingRect().adjusted(5, 5, -5, -5)
        points = [vb.mapViewToScene(QPointF(x, y)) for x, y in self._peak_label_positions]
        occupied = [QRectF(p.x()-7, p.y()-7, 14, 14) for p in points]
        for rank, label in enumerate(self.peak_text_items):
            if (not self.peak_labels_checkbox.isChecked() or rank >= len(points)
                    or not vb.sceneBoundingRect().contains(points[rank])):
                label.hide()
                continue
            point = points[rank]
            size = label.textItem.boundingRect().size()
            w, h = size.width(), size.height()
            if w > bounds.width() or h > bounds.height() or w <= 0 or h <= 0:
                label.hide()
                continue
            rect = place_peak_label(point.x(), point.y(), w, h,
                                    (bounds.left(), bounds.top(), bounds.right(), bounds.bottom()),
                                    [(r.left(), r.top(), r.right(), r.bottom()) for r in occupied])
            if rect is None:
                # In exceptionally tight zooms keep higher-ranked labels legible.
                # All peaks still have their complete readout above the graph.
                label.hide()
                continue
            x, y = rect
            view_point = vb.mapSceneToView(QPointF(x, y))
            label.setPos(view_point.x(), view_point.y())
            label.show()
            occupied.append(QRectF(x-2, y-2, w+4, h+4))

    def _update_signal_metrics(
        self,
        frame: TelemetryFrame,
        peaks: list[dict[str, float | int]],
        thd: Optional[float],
        snr: Optional[float],
    ) -> None:
        del frame
        labels = (self.metric_peak, self.metric_peak_2, self.metric_peak_3)
        for rank, label in enumerate(labels):
            if rank < len(peaks):
                peak = peaks[rank]
                frequency = float(peak["frequency_hz"])
                amplitude = float(peak["amplitude_mV_peak"])
                label.setText(f"{chr(9679) if rank==0 else chr(9650) if rank==1 else chr(9632)} P{rank+1}\n{frequency:,.2f} Hz\n{amplitude:.3f} mV pk")
            else:
                label.setText(f"{chr(9679) if rank==0 else chr(9650) if rank==1 else chr(9632)} P{rank+1}\n— Hz\n— mV pk")
        self.metric_thd.setText("THD (est.)\n—\n%" if thd is None else f"THD (est.)\n{thd:.3f}\n%")
        if snr is None:
            snr_text = "SNR (est.)\n—\ndB"
        elif math.isinf(snr):
            snr_text = "SNR (est.)\n∞\ndB"
        else:
            snr_text = f"SNR (est.)\n{snr:.2f}\ndB"
        self.metric_snr.setText(snr_text)

    def _update_waterfall(self, fs_hz: int) -> None:
        upper = max(1.0, float(np.percentile(self.waterfall, 99.5)))
        self.waterfall_image.setImage(
            self.waterfall,
            autoLevels=False,
            levels=(0.0, upper),
        )
        self.waterfall_image.setRect(QRectF(0.0, 0.0, fs_hz / 2.0, float(WATERFALL_ROWS)))
        self.waterfall_plot.setXRange(0, fs_hz / 2.0, padding=0.0)
        self.waterfall_plot.setYRange(0, WATERFALL_ROWS, padding=0.0)

    # ------------------------------------------------------------------
    # Display actions and export
    # ------------------------------------------------------------------

    def _on_overlay_toggled(self, enabled: bool) -> None:
        """Legacy compatibility hook; the filter now has its own display tab."""
        del enabled

    def _on_max_hold_toggled(self, enabled: bool) -> None:
        self.max_hold_enabled = bool(enabled)
        self.max_hold_mV.fill(0)
        if enabled and self._displayed_frame is not None:
            self.max_hold_mV = np.asarray(self._displayed_frame.magnitudes_mV,dtype=float).copy()
        self.max_hold_curve.setVisible(enabled)
        if enabled and self._displayed_frame is not None: self._redraw_current_frame()

    def _on_freeze_toggled(self, frozen: bool) -> None:
        self.display_frozen = bool(frozen)
        if frozen:
            self.validation.abort("Display frozen; capture stopped.")
            self.set_validation_overlay([]); self.validation._preview_key=None
        self.units_combo.setEnabled(not frozen)
        if not frozen and self.latest_frame is not None:
            self._render_frame(self.latest_frame)
        self._refresh_overlays(force=True)
        self._set_status("Display frozen." if frozen else "Live display resumed.")

    def _fit_spectrum(self):
        if self._displayed_frame is not None:
            self.spectrum_plot.setXRange(0,self._displayed_frame.nyquist_hz,padding=.01)
        else: self.spectrum_plot.setXRange(0,self._sample_rate_hz()/2,padding=.01)
        self.lock_y_checkbox.setChecked(False)
        self.spectrum_plot.enableAutoRange(axis=pg.ViewBox.YAxis,enable=True)

    def _clear_max_hold(self) -> None:
        self.max_hold_mV.fill(0.0)
        self.max_hold_curve.setData([], [])
        self._set_status("Max-hold history cleared.")

    def _export_csv(self) -> None:
        if self._displayed_frame is None:
            QMessageBox.information(self, "No telemetry", "Wait for at least one valid spectrum frame before exporting.")
            return

        suggested = f"spectrum_{datetime.now():%Y%m%d_%H%M%S}.csv"
        filename, _ = QFileDialog.getSaveFileName(
            self,
            "Export spectrum data",
            str(Path.home() / suggested),
            "CSV files (*.csv)",
        )
        if not filename:
            return

        frame = self._displayed_frame
        mode = self._displayed_mode or self.units_combo.currentText()
        magnitudes = np.asarray(frame.magnitudes_mV, dtype=np.float64)
        displayed = display_spectrum_values(magnitudes, mode)
        peaks = parabolic_peaks(magnitudes, frame.fs_hz)
        thd, snr = calculate_thd_snr(magnitudes, frame.fs_hz, peaks)

        try:
            with open(filename, "w", newline="", encoding="utf-8") as csv_file:
                writer = csv.writer(csv_file)
                writer.writerow(["# PSoC-5LP Spectrum Analyzer export"])
                writer.writerow(["display_frame_timestamp_local", self._displayed_at])
                writer.writerow(["export_timestamp_local", datetime.now().astimezone().isoformat()])
                writer.writerow(["sample_rate_hz", frame.fs_hz])
                writer.writerow(["update_rate_hz", frame.update_rate_hz])
                writer.writerow(["dsp_time_us", frame.dsp_time_us])
                writer.writerow(["lpf_active", int(frame.lpf_active)])
                cfg=getattr(self,"_displayed_config",None)
                writer.writerow(["acknowledged_cutoff_hz",cfg[2] if cfg else "unconfirmed"])
                writer.writerow(["acknowledged_coefficients_q30",cfg[3] if cfg else "unconfirmed"])
                writer.writerow(["frame_sequence", frame.sequence])
                writer.writerow(["display_units", mode])
                writer.writerow(["thd_percent", "" if thd is None else thd])
                writer.writerow(["snr_db", "" if snr is None else snr])
                writer.writerow([])
                writer.writerow(["bin", "frequency_hz", "magnitude_mV_peak", f"display_{mode}"])
                for index, (frequency, magnitude, shown) in enumerate(
                    zip(frame.frequencies_hz, magnitudes, displayed)
                ):
                    writer.writerow([index, frequency, magnitude, shown])
                writer.writerow([])
                writer.writerow(["peak_rank", "frequency_hz", "amplitude_mV_peak", "fft_bin", "fractional_offset"])
                for rank, peak in enumerate(peaks, start=1):
                    writer.writerow([
                        rank,
                        peak["frequency_hz"],
                        peak["amplitude_mV_peak"],
                        peak["bin"],
                        peak["offset"],
                    ])
        except OSError as exc:
            QMessageBox.critical(self, "CSV export failed", str(exc))
            return

        self._set_status(f"Exported spectrum CSV to {filename}")

    # ------------------------------------------------------------------
    # General status and shutdown
    # ------------------------------------------------------------------

    def _set_status(self, message: str) -> None:
        self.status_label.setText(message)

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt override name
        self.render_timer.stop()
        self.config_timer.stop()
        if self.worker.isRunning():
            self.worker.stop_worker()
            self.worker.wait(2500)
        event.accept()
