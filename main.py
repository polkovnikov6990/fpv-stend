#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
FPV Стенд — Монитор телеметрии v3.0
Требования: pip install pyserial pyqtgraph PyQt6
"""

import serial
import serial.tools.list_ports
import socket
import json
import time
import threading
import sys
from datetime import datetime
from collections import deque
import queue

# ──────────────────────────────────────────────
#  БЭКЕНД (без изменений)
# ──────────────────────────────────────────────
class ArduinoMonitor:
    TEMP_SCALE  = 100.0
    ACCEL_SCALE = 256.0

    def __init__(self):
        self.serial_port   = None
        self.udp_socket    = None
        self.uart_connected  = False
        self.udp_listening   = False
        self.running         = False
        self.uart_queue = queue.Queue()
        self.udp_queue  = queue.Queue()
        self.max_points = 5000
        self.data_history = {
            'time':      deque(maxlen=self.max_points),
            'motors':    [deque(maxlen=self.max_points) for _ in range(4)],
            'rpms':      [deque(maxlen=self.max_points) for _ in range(4)],
            'loadCells': [deque(maxlen=self.max_points) for _ in range(2)],
            'accel':     [deque(maxlen=self.max_points) for _ in range(3)],
            'sound':     deque(maxlen=self.max_points),
        }
        self.last_data = {
            'time': 0, 'deviceId': 0,
            'motors': [None]*4, 'rpms': [0]*4,
            'loadCells': [0, 0], 'accel': [0, 0, 0], 'sound': 0,
        }
        self.stats = {
            'uart_packets': 0, 'udp_packets': 0, 'errors': 0,
            'last_uart_time': None, 'last_udp_time': None,
            'start_time': time.time(),
        }
        self.lock = threading.Lock()

    def find_arduino_port(self):
        for p in serial.tools.list_ports.comports():
            if 'Arduino' in p.description or 'USB Serial' in p.description:
                return p.device
            if p.vid in [0x2341, 0x2A03, 0x1A86]:
                return p.device
        return None

    def connect_uart(self, port=None, baudrate=115200):
        try:
            if port is None:
                port = self.find_arduino_port()
                if port is None:
                    return False
            self.serial_port = serial.Serial(
                port=port, baudrate=baudrate, timeout=1,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS,
            )
            time.sleep(2)
            self.serial_port.reset_input_buffer()
            self.uart_connected = True
            print(f"✅ UART: {port} @ {baudrate}")
            return True
        except Exception as e:
            print(f"❌ UART: {e}")
            return False

    def disconnect_uart(self):
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        self.uart_connected = False

    def read_uart_loop(self):
        while self.running and self.uart_connected:
            try:
                line = self.serial_port.readline()
                if not line:
                    continue
                text = line.decode('utf-8', errors='ignore').strip()
                if text.startswith('{'):
                    try:
                        data = json.loads(text)
                        self.uart_queue.put(data)
                        with self.lock:
                            self.stats['uart_packets'] += 1
                            self.stats['last_uart_time'] = time.time()
                    except json.JSONDecodeError:
                        pass
            except Exception:
                if self.running:
                    time.sleep(0.05)

    def start_udp_listener(self, port=8888):
        try:
            self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            self.udp_socket.bind(('', port))
            self.udp_socket.settimeout(1.0)
            self.udp_listening = True
            return True
        except Exception as e:
            print(f"❌ UDP: {e}")
            return False

    def stop_udp_listener(self):
        self.udp_listening = False
        if self.udp_socket:
            self.udp_socket.close()
            self.udp_socket = None

    def read_udp_loop(self):
        while self.running and self.udp_listening and self.udp_socket:
            try:
                data, addr = self.udp_socket.recvfrom(2048)
                jd = json.loads(data.decode('utf-8'))
                jd['_source_ip']   = addr[0]
                jd['_source_port'] = addr[1]
                self.udp_queue.put(jd)
                with self.lock:
                    self.stats['udp_packets'] += 1
                    self.stats['last_udp_time'] = time.time()
            except socket.timeout:
                continue
            except Exception:
                if self.running:
                    time.sleep(0.1)

    def parse_arduino_data(self, data):
        parsed = {
            'timestamp': data.get('t', 0),
            'device_id': data.get('d', 0),
            'source':    data.get('_source_ip', 'UART') if '_source_ip' in data else 'UART',
            'motors': [], 'rpms': data.get('r', [0]*4),
            'load_cells': [], 'accel': [],
            'sound': data.get('s', 0),
        }
        for i in range(4):
            m = data.get('m', [])
            v = m[i] if i < len(m) else None
            if v is None or (isinstance(v, int) and v < -9000):
                parsed['motors'].append(None)
            else:
                parsed['motors'].append(v / self.TEMP_SCALE if v else 0.0)
        for i in range(2):
            l = data.get('l', [0, 0])
            parsed['load_cells'].append(l[i] / 10.0 if i < len(l) else 0)
        for i in range(3):
            a = data.get('a', [0, 0, 0])
            parsed['accel'].append(a[i] / self.ACCEL_SCALE if i < len(a) else 0)
        return parsed

    def update_data_history(self, p):
        with self.lock:
            self.last_data.update({
                'time': p['timestamp'], 'deviceId': p['device_id'],
                'motors': p['motors'], 'rpms': p['rpms'],
                'loadCells': p['load_cells'], 'accel': p['accel'],
                'sound': p['sound'],
            })
            t = time.time() - self.stats['start_time']
            self.data_history['time'].append(t)
            for i in range(4):
                self.data_history['motors'][i].append(p['motors'][i] or 0)
                self.data_history['rpms'][i].append(p['rpms'][i] if i < len(p['rpms']) else 0)
            for i in range(2):
                self.data_history['loadCells'][i].append(p['load_cells'][i])
            for i in range(3):
                self.data_history['accel'][i].append(p['accel'][i])
            self.data_history['sound'].append(p['sound'])

    def get_statistics(self):
        with self.lock:
            up = time.time() - self.stats['start_time']
            return {
                'uptime':       up,
                'uart_packets': self.stats['uart_packets'],
                'udp_packets':  self.stats['udp_packets'],
                'uart_rate':    self.stats['uart_packets'] / up if up else 0,
                'udp_rate':     self.stats['udp_packets']  / up if up else 0,
                'last_uart':    self.stats['last_uart_time'],
                'last_udp':     self.stats['last_udp_time'],
            }

    def start(self):
        self.running = True
        if self.uart_connected:
            t = threading.Thread(target=self.read_uart_loop, daemon=True)
            t.start()
        if self.udp_listening:
            t = threading.Thread(target=self.read_udp_loop, daemon=True)
            t.start()

    def stop(self):
        self.running = False
        time.sleep(0.3)
        self.disconnect_uart()
        self.stop_udp_listener()


# ──────────────────────────────────────────────
#  GUI — PyQt6 + pyqtgraph
# ──────────────────────────────────────────────
from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QComboBox, QPushButton, QLineEdit,
    QTabWidget, QTextEdit, QFrame, QSizePolicy, QSpacerItem,
)
from PyQt6.QtCore  import Qt, QTimer, pyqtSignal, QObject
from PyQt6.QtGui   import QFont, QColor, QPalette
import pyqtgraph as pg
import numpy as np

# ── Палитра ──────────────────────────────────
BG       = "#F5F6FA"
CARD     = "#FFFFFF"
BORDER   = "#E2E5EF"
TEXT     = "#1A1D2E"
SUBTEXT  = "#6B7280"
ACCENT   = "#4F6EF7"
GREEN    = "#22C55E"
RED      = "#EF4444"
ORANGE   = "#F97316"
YELLOW   = "#EAB308"

MOTOR_COLORS = ["#EF4444", "#F97316", "#EAB308", "#22C55E"]
RPM_COLORS   = ["#4F6EF7", "#8B5CF6", "#EC4899", "#06B6D4"]
LOAD_COLORS  = ["#22C55E", "#06B6D4"]
ACCEL_COLORS = ["#EF4444", "#22C55E", "#4F6EF7"]
SOUND_COLOR  = "#8B5CF6"

STYLESHEET = f"""
QMainWindow, QWidget {{ background: {BG}; color: {TEXT}; font-family: 'Inter', 'SF Pro Display', 'Segoe UI', sans-serif; }}
QTabWidget::pane {{ border: 1px solid {BORDER}; border-radius: 8px; background: {CARD}; }}
QTabBar::tab {{ background: {BG}; color: {SUBTEXT}; padding: 8px 20px; border: none; font-size: 13px; font-weight: 500; }}
QTabBar::tab:selected {{ color: {ACCENT}; border-bottom: 2px solid {ACCENT}; background: {CARD}; }}
QPushButton {{ background: {ACCENT}; color: white; border: none; border-radius: 6px; padding: 7px 18px; font-size: 13px; font-weight: 600; }}
QPushButton:hover {{ background: #3B55D4; }}
QPushButton:disabled {{ background: {BORDER}; color: {SUBTEXT}; }}
QPushButton#danger {{ background: {RED}; }}
QPushButton#danger:hover {{ background: #C53030; }}
QComboBox, QLineEdit {{ background: {CARD}; border: 1px solid {BORDER}; border-radius: 6px; padding: 5px 10px; font-size: 13px; color: {TEXT}; }}
QComboBox::drop-down {{ border: none; }}
QLabel {{ color: {TEXT}; }}
QTextEdit {{ background: {CARD}; border: 1px solid {BORDER}; border-radius: 6px; font-family: 'JetBrains Mono', 'Menlo', monospace; font-size: 12px; color: {TEXT}; }}
QFrame#card {{ background: {CARD}; border: 1px solid {BORDER}; border-radius: 10px; }}
"""

def make_card(layout=None):
    f = QFrame()
    f.setObjectName("card")
    if layout:
        f.setLayout(layout)
    return f

def label(text, size=13, bold=False, color=TEXT):
    l = QLabel(text)
    w = "600" if bold else "400"
    l.setStyleSheet(f"font-size:{size}px; font-weight:{w}; color:{color};")
    return l

def make_plot(title, ylabel, colors, legend_labels):
    pg.setConfigOptions(antialias=True)
    plot = pg.PlotWidget()
    plot.setBackground(CARD)
    plot.showGrid(x=True, y=True, alpha=0.15)
    plot.setLabel('left',   ylabel,  color=SUBTEXT, size='11pt')
    plot.setLabel('bottom', 'время (с)', color=SUBTEXT, size='11pt')
    plot.setTitle(title, color=TEXT, size='12pt')
    plot.getAxis('left').setPen(pg.mkPen(BORDER))
    plot.getAxis('bottom').setPen(pg.mkPen(BORDER))
    plot.getAxis('left').setTextPen(pg.mkPen(SUBTEXT))
    plot.getAxis('bottom').setTextPen(pg.mkPen(SUBTEXT))
    curves = []
    for i, (c, lbl) in enumerate(zip(colors, legend_labels)):
        pen = pg.mkPen(color=c, width=2)
        curve = plot.plot([], [], pen=pen, name=lbl)
        curves.append(curve)
    plot.addLegend(offset=(10, 10), labelTextColor=TEXT, brush=pg.mkBrush(CARD))
    return plot, curves


class ValueCard(QFrame):
    """Карточка с большим числом — для ключевых метрик"""
    def __init__(self, title, unit, color=ACCENT):
        super().__init__()
        self.setObjectName("card")
        self.setMinimumWidth(130)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 12, 14, 12)
        lay.setSpacing(2)
        self._title = label(title, size=11, color=SUBTEXT)
        self._val   = label("—", size=26, bold=True, color=color)
        self._unit  = label(unit, size=11, color=SUBTEXT)
        lay.addWidget(self._title)
        lay.addWidget(self._val)
        lay.addWidget(self._unit)

    def set_value(self, v):
        self._val.setText(str(v))


class StatusDot(QLabel):
    def __init__(self):
        super().__init__("●")
        self.set_off()

    def set_on(self):
        self.setStyleSheet(f"color:{GREEN}; font-size:18px;")

    def set_off(self):
        self.setStyleSheet(f"color:{RED}; font-size:18px;")


class MonitorGUI(QMainWindow):
    def __init__(self, monitor: ArduinoMonitor):
        super().__init__()
        self.monitor = monitor
        self.setWindowTitle("FPV Стенд — Телеметрия v3.0")
        self.resize(1440, 860)
        self.setStyleSheet(STYLESHEET)

        self._build_ui()

        # Таймер данных — 100 мс
        self._data_timer = QTimer()
        self._data_timer.timeout.connect(self._process_data)
        self._data_timer.start(100)

        # Таймер графиков — 250 мс
        self._chart_timer = QTimer()
        self._chart_timer.timeout.connect(self._update_charts)
        self._chart_timer.start(250)

        # Таймер карточек — 150 мс
        self._card_timer = QTimer()
        self._card_timer.timeout.connect(self._update_cards)
        self._card_timer.start(150)

    # ── Построение UI ────────────────────────
    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        main = QVBoxLayout(root)
        main.setContentsMargins(16, 12, 16, 12)
        main.setSpacing(10)

        main.addWidget(self._build_toolbar())

        tabs = QTabWidget()
        tabs.addTab(self._build_dashboard(), "Дашборд")
        tabs.addTab(self._build_log_tab(),   "Лог")
        main.addWidget(tabs)

        main.addWidget(self._build_statusbar())

    def _build_toolbar(self):
        bar = QFrame()
        bar.setObjectName("card")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(14, 8, 14, 8)
        lay.setSpacing(16)

        # UART
        lay.addWidget(label("UART", bold=True))
        self._port_combo = QComboBox()
        self._port_combo.setMinimumWidth(200)
        self._refresh_ports()
        lay.addWidget(self._port_combo)

        self._baud_combo = QComboBox()
        for b in ["115200", "57600", "9600"]:
            self._baud_combo.addItem(b)
        lay.addWidget(self._baud_combo)

        refresh_btn = QPushButton("↻")
        refresh_btn.setFixedWidth(36)
        refresh_btn.clicked.connect(self._refresh_ports)
        lay.addWidget(refresh_btn)

        self._uart_dot = StatusDot()
        lay.addWidget(self._uart_dot)

        self._uart_btn = QPushButton("Подключить")
        self._uart_btn.clicked.connect(self._toggle_uart)
        lay.addWidget(self._uart_btn)

        lay.addWidget(_vline())

        # UDP
        lay.addWidget(label("UDP", bold=True))
        self._udp_port = QLineEdit("8888")
        self._udp_port.setFixedWidth(70)
        lay.addWidget(self._udp_port)

        self._udp_dot = StatusDot()
        lay.addWidget(self._udp_dot)

        self._udp_btn = QPushButton("Запустить")
        self._udp_btn.clicked.connect(self._toggle_udp)
        lay.addWidget(self._udp_btn)

        lay.addStretch()

        # ── Режим графиков ──
        self._live_mode = True
        self._window_sec = 30  # секунд в live-режиме

        self._mode_btn = QPushButton("⏱ Live  30с")
        self._mode_btn.setFixedWidth(120)
        self._mode_btn.clicked.connect(self._toggle_chart_mode)
        lay.addWidget(self._mode_btn)

        self._stat_label = label("", size=12, color=SUBTEXT)
        lay.addWidget(self._stat_label)

        return bar

    def _build_dashboard(self):
        from PyQt6.QtWidgets import QScrollArea
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)

        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 8, 0, 8)
        lay.setSpacing(10)

        # ── Строка карточек ──
        cards_row = QHBoxLayout()
        cards_row.setSpacing(8)

        self._total_load_card = ValueCard("Тяга суммарная", "кг", ACCENT)
        self._load_cards = [ValueCard("Тяга 1", "кг", GREEN), ValueCard("Тяга 2", "кг", GREEN)]
        self._rpm_cards  = [ValueCard(f"RPM {i+1}", "об/мин", RPM_COLORS[i]) for i in range(4)]
        self._temp_cards = [ValueCard(f"Мотор {i+1}", "°C", MOTOR_COLORS[i]) for i in range(4)]
        self._sound_card = ValueCard("Звук", "дБ (отн.)", SOUND_COLOR)

        for c in [self._total_load_card] + self._load_cards + self._rpm_cards + self._temp_cards + [self._sound_card]:
            cards_row.addWidget(c)
        lay.addLayout(cards_row)

        # ── Сетка графиков 3×2 + суммарная тяга на всю ширину ──
        grid = QGridLayout()
        grid.setSpacing(10)

        self._chart_load,  self._curve_load  = make_plot("Тяга (кг)",              "кг",  LOAD_COLORS,  ["Тяга 1", "Тяга 2"])
        self._chart_total, self._curve_total = make_plot("Суммарная тяга (кг)",    "кг",  [ACCENT],     ["Сумма"])
        self._chart_rpm,   self._curve_rpm   = make_plot("Обороты (RPM)",          "RPM", RPM_COLORS,   [f"М{i+1}" for i in range(4)])
        self._chart_temp,  self._curve_temp  = make_plot("Температуры (°C)",       "°C",  MOTOR_COLORS, [f"М{i+1}" for i in range(4)])
        self._chart_accel, self._curve_accel = make_plot("Вибрация (g)",           "g",   ACCEL_COLORS, ["X", "Y", "Z"])
        self._chart_sound, self._curve_sound = make_plot("Уровень звука (%)",      "%",   [SOUND_COLOR], ["Звук"])

        for p in [self._chart_load, self._chart_total, self._chart_rpm,
                  self._chart_temp, self._chart_accel, self._chart_sound]:
            p.setMinimumHeight(230)

        grid.addWidget(self._chart_load,  0, 0)
        grid.addWidget(self._chart_total, 0, 1)
        grid.addWidget(self._chart_rpm,   1, 0)
        grid.addWidget(self._chart_temp,  1, 1)
        grid.addWidget(self._chart_accel, 2, 0)
        grid.addWidget(self._chart_sound, 2, 1)

        lay.addLayout(grid)
        scroll.setWidget(w)
        return scroll

    def _build_log_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 8, 0, 0)
        lay.setSpacing(8)

        self._log = QTextEdit()
        self._log.setReadOnly(True)
        lay.addWidget(self._log)

        btn_row = QHBoxLayout()
        clear_btn = QPushButton("Очистить")
        clear_btn.clicked.connect(self._log.clear)
        btn_row.addWidget(clear_btn)
        btn_row.addStretch()
        lay.addLayout(btn_row)
        return w

    def _build_statusbar(self):
        bar = QFrame()
        bar.setObjectName("card")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(14, 6, 14, 6)
        self._status_label = label("Ожидание подключения...", size=12, color=SUBTEXT)
        lay.addWidget(self._status_label)
        lay.addStretch()
        self._time_label = label("", size=12, color=SUBTEXT)
        lay.addWidget(self._time_label)
        return bar

    # ── Порты ────────────────────────────────
    def _refresh_ports(self):
        self._port_combo.clear()
        for p in serial.tools.list_ports.comports():
            self._port_combo.addItem(f"{p.device}  {p.description}", p.device)

    def _get_port(self):
        return self._port_combo.currentData() or self._port_combo.currentText().split()[0]

    # ── Подключение ──────────────────────────
    def _toggle_uart(self):
        if not self.monitor.uart_connected:
            port  = self._get_port()
            baud  = int(self._baud_combo.currentText())
            if self.monitor.connect_uart(port, baud):
                self.monitor.start()
                self._uart_dot.set_on()
                self._uart_btn.setText("Отключить")
                self._uart_btn.setObjectName("danger")
                self._uart_btn.setStyleSheet(f"background:{RED}; color:white; border:none; border-radius:6px; padding:7px 18px; font-size:13px; font-weight:600;")
                self._log_msg(f"UART подключён: {port} @ {baud}")
        else:
            self.monitor.disconnect_uart()
            self._uart_dot.set_off()
            self._uart_btn.setText("Подключить")
            self._uart_btn.setStyleSheet("")
            self._log_msg("UART отключён")

    def _toggle_udp(self):
        if not self.monitor.udp_listening:
            try:
                port = int(self._udp_port.text())
                if self.monitor.start_udp_listener(port):
                    self.monitor.start()
                    self._udp_dot.set_on()
                    self._udp_btn.setText("Остановить")
                    self._log_msg(f"UDP слушатель: порт {port}")
            except ValueError:
                pass
        else:
            self.monitor.stop_udp_listener()
            self._udp_dot.set_off()
            self._udp_btn.setText("Запустить")
            self._log_msg("UDP остановлен")

    # ── Обработка данных ─────────────────────
    def _process_data(self):
        for q in [self.monitor.uart_queue, self.monitor.udp_queue]:
            try:
                while True:
                    raw = q.get_nowait()
                    parsed = self.monitor.parse_arduino_data(raw)
                    self.monitor.update_data_history(parsed)
                    src = raw.get('_source_ip', 'UART')
                    ts  = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                    self._log_msg(f"[{src}] d={parsed['device_id']} t={parsed['timestamp']}")
            except queue.Empty:
                pass

        # Статусбар
        st = self.monitor.get_statistics()
        self._stat_label.setText(
            f"UART {st['uart_packets']} пак  {st['uart_rate']:.1f}/с  |  "
            f"UDP {st['udp_packets']} пак  {st['udp_rate']:.1f}/с"
        )
        self._time_label.setText(datetime.now().strftime("%H:%M:%S"))

    def _update_cards(self):
        d = self.monitor.last_data
        total = sum(d['loadCells'])
        self._total_load_card.set_value(f"{total:.1f}")
        for i, c in enumerate(self._load_cards):
            c.set_value(f"{d['loadCells'][i]:.1f}")
        for i, c in enumerate(self._rpm_cards):
            c.set_value(str(int(d['rpms'][i])) if i < len(d['rpms']) else "—")
        for i, c in enumerate(self._temp_cards):
            v = d['motors'][i]
            c.set_value(f"{v:.1f}" if v is not None else "—")
        pct = int(d['sound'])  # уже 0-100 дБ (условных)
        self._sound_card.set_value(f"{pct}")

    def _toggle_chart_mode(self):
        if self._live_mode:
            self._live_mode = False
            self._mode_btn.setText("📈 История")
            self._mode_btn.setStyleSheet(
                f"background:{GREEN}; color:white; border:none; border-radius:6px;"
                f"padding:7px 18px; font-size:13px; font-weight:600;")
        else:
            self._live_mode = True
            self._mode_btn.setText("⏱ Live  30с")
            self._mode_btn.setStyleSheet("")

    def _update_charts(self):
        with self.monitor.lock:
            t      = np.array(self.monitor.data_history['time'])
            if len(t) == 0:
                return
            motors = [np.array(self.monitor.data_history['motors'][i])    for i in range(4)]
            rpms   = [np.array(self.monitor.data_history['rpms'][i])      for i in range(4)]
            loads  = [np.array(self.monitor.data_history['loadCells'][i]) for i in range(2)]
            accels = [np.array(self.monitor.data_history['accel'][i])     for i in range(3)]
            sound  = np.array(self.monitor.data_history['sound'])  # уже 0-100

        # Срез для live-режима
        if self._live_mode and len(t) > 1:
            cutoff = t[-1] - self._window_sec
            mask = t >= cutoff
            t      = t[mask]
            motors = [m[mask] for m in motors]
            rpms   = [r[mask] for r in rpms]
            loads  = [l[mask] for l in loads]
            accels = [a[mask] for a in accels]
            sound  = sound[mask]

        total_load = loads[0] + loads[1]

        for i, c in enumerate(self._curve_load):
            c.setData(t, loads[i])
        self._curve_total[0].setData(t, total_load)
        for i, c in enumerate(self._curve_rpm):
            c.setData(t, rpms[i])
        for i, c in enumerate(self._curve_temp):
            c.setData(t, motors[i])
        for i, c in enumerate(self._curve_accel):
            c.setData(t, accels[i])
        self._curve_sound[0].setData(t, sound)

    def _log_msg(self, msg):
        ts = datetime.now().strftime("%H:%M:%S")
        self._log.append(f"<span style='color:{SUBTEXT}'>[{ts}]</span> {msg}")
        sb = self._log.verticalScrollBar()
        sb.setValue(sb.maximum())

    def closeEvent(self, event):
        self.monitor.stop()
        event.accept()


def _vline():
    f = QFrame()
    f.setFrameShape(QFrame.Shape.VLine)
    f.setStyleSheet(f"color:{BORDER};")
    return f


# ──────────────────────────────────────────────
#  ТОЧКА ВХОДА
# ──────────────────────────────────────────────
def main():
    monitor = ArduinoMonitor()
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    win = MonitorGUI(monitor)
    win.show()
    sys.exit(app.exec())

if __name__ == "__main__":
    main()
