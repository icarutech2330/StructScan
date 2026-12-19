import sys
import os
import json
import math
import time
import uuid
import base64
from datetime import datetime

import numpy as np
import cv2
import serial
from PIL import Image
from gpiozero import DistanceSensor
from picamera2 import Picamera2
from openai import OpenAI

from PyQt6.QtWidgets import (
    QApplication, QWidget, QLabel, QVBoxLayout, QHBoxLayout,
    QStackedWidget, QPushButton, QButtonGroup, QFrame, QDialog,
    QScrollArea
)
from PyQt6.QtCore import QTimer, QThread, pyqtSignal, Qt
from PyQt6.QtGui  import QImage, QPixmap, QFont, QKeyEvent

try:
    from dotenv import load_dotenv
    load_dotenv()
except ImportError:
    pass


# ─── API KEY (temporary hardcoded fallback) ─────────────────────────
# ⚠ Compromised — revoke and replace with a fresh key.
# Env var OPENAI_API_KEY (if set) takes priority.
HARDCODED_API_KEY = ""  # Set OPENAI_API_KEY env var instead (do not hardcode keys)


# ─── Thermal frame layout ────────────────────────────────────────────
HEADER      = b'\x5a\x5a'
PIX_OFFSET  = 4
PIX_COUNT   = 768
TA_OFFSET   = PIX_OFFSET + PIX_COUNT * 2
FRAME_LEN   = 1544

GRID_SIZE   = (24, 32)
TEMP_MIN_C  = 15.0
TEMP_MAX_C  = 40.0

CAM_INTERVAL_MS    = 40
SENSOR_INTERVAL_MS = 100
CLOCK_INTERVAL_MS  = 1000
BLINK_INTERVAL_MS  = 500

CAMERA_IS_BGR = True

# ─── Distance gate: SCAN allowed only at 2.2–2.5 m ─────────────────
DIST_GOOD_MIN         = 220.0   # 2.2 m — minimum scan distance
DIST_GOOD_MAX         = 250.0   # 2.5 m — maximum scan distance
DIST_OUT_OF_RANGE_MIN = 295.0   # gpiozero max_distance=3.0 → 300 = no target
OPENAI_MODEL          = "gpt-4o-mini"

HISTORY_DIR = os.path.expanduser("~/structscan/history")

C_BG        = "#04070f"
C_BG_PANEL  = "#08101c"
C_BORDER    = "#163050"
C_TITLE     = "#00e5ff"
C_TEXT      = "#d0e8ff"
C_TEXT_DIM  = "#5070a0"
C_VALUE     = "#e8f6ff"
C_ACCENT_CY = "#00e5ff"
C_ACCENT_AM = "#ffb800"
C_ACCENT_RD = "#ff2b4d"
C_ACCENT_GR = "#00ff9d"

SEV_COLORS = {
    'NONE':     C_ACCENT_GR,
    'MINOR':    C_ACCENT_AM,
    'MODERATE': C_ACCENT_AM,
    'SEVERE':   C_ACCENT_RD,
    'INVALID':  C_TEXT_DIM,
    'ERROR':    C_ACCENT_RD,
}


STYLE = f"""
QWidget {{
    background-color: {C_BG};
    color: {C_TEXT};
    font-family: 'DejaVu Sans Mono', 'Consolas', monospace;
}}
QWidget#navbar {{
    background-color: #060c16;
    border-bottom: 1px solid {C_BORDER};
}}
QLabel {{ background: transparent; }}
QPushButton {{
    background-color: {C_BG_PANEL};
    color: {C_TEXT};
    border: 1px solid {C_BORDER};
    border-radius: 4px;
    padding: 6px 14px;
    font-weight: bold;
}}
QPushButton:hover {{ background-color: #0f1e34; }}
QPushButton#tab {{
    background: transparent;
    color: {C_TEXT_DIM};
    border: none;
    border-bottom: 2px solid transparent;
    padding: 6px 10px;
    font-size: 10px;
    font-weight: bold;
}}
QPushButton#tab:hover {{ color: #90b8e0; }}
QPushButton#tab:checked {{
    color: {C_TITLE};
    border-bottom: 2px solid {C_TITLE};
}}
QFrame#panel {{
    background-color: {C_BG_PANEL};
    border: 1px solid {C_BORDER};
    border-radius: 4px;
}}
QFrame#card {{
    background-color: {C_BG_PANEL};
    border: 1px solid {C_BORDER};
    border-radius: 4px;
}}
QLabel#feed {{
    background-color: #000000;
    border: 1px solid #0a1e34;
}}
QScrollArea {{ border: none; background: transparent; }}
QScrollArea > QWidget > QWidget {{ background: transparent; }}
QScrollBar:vertical {{ background: {C_BG}; width: 8px; margin: 0; }}
QScrollBar::handle:vertical {{
    background: {C_BORDER}; border-radius: 4px; min-height: 20px;
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
"""


def pil_to_pixmap(pil_img: Image.Image) -> QPixmap:
    if pil_img.mode != "RGB":
        pil_img = pil_img.convert("RGB")
    data = pil_img.tobytes("raw", "RGB")
    qimg = QImage(
        data, pil_img.width, pil_img.height, pil_img.width * 3,
        QImage.Format.Format_RGB888,
    ).copy()
    return QPixmap.fromImage(qimg)


def tech_font(size, bold=True, spacing=0):
    f = QFont("DejaVu Sans Mono", size)
    f.setBold(bold)
    if spacing:
        f.setLetterSpacing(QFont.SpacingType.AbsoluteSpacing, spacing)
    return f


def sev_color_and_label(ai: dict):
    sev   = str(ai.get('severity', '?')).upper()
    scene = str(ai.get('scene_check', 'WALL')).upper()
    if scene == 'NOT_WALL' or sev == 'INVALID':
        return C_ACCENT_RD, "NOT A WALL"
    return SEV_COLORS.get(sev, C_TEXT_DIM), sev


def format_distance(cm):
    """Render a distance in cm for display, masking gpiozero's 300 = out-of-range."""
    if cm is None:
        return "---"
    if isinstance(cm, float) and math.isnan(cm):
        return "---"
    if cm >= DIST_OUT_OF_RANGE_MIN:
        return "O/R"
    return f"{cm:.1f}"


# ─── Serial worker thread ────────────────────────────────────────────
class SerialWorker(QThread):
    frame_ready = pyqtSignal(object, float)
    error       = pyqtSignal(str)

    def __init__(self, port='/dev/serial0', baud=115200, parent=None):
        super().__init__(parent)
        self.port = port
        self.baud = baud
        self._running = True
        self.ser = None

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.5)
            self.ser.write(bytes([0xA5, 0x35, 0x02, 0xDC]))
            self.ser.reset_input_buffer()
        except Exception as e:
            self.error.emit(f"Serial open error: {e}")
            return

        buf = b''
        while self._running:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk
                if len(buf) > FRAME_LEN * 8:
                    buf = buf[-FRAME_LEN * 2:]

                while True:
                    idx = buf.find(HEADER)
                    if idx < 0:
                        buf = buf[-1:]
                        break
                    if len(buf) < idx + FRAME_LEN:
                        buf = buf[idx:]
                        break

                    frame = buf[idx:idx + FRAME_LEN]
                    buf   = buf[idx + FRAME_LEN:]

                    try:
                        temps = (np.frombuffer(
                                    frame[PIX_OFFSET:TA_OFFSET],
                                    dtype=np.int16,
                                 ).astype(np.float32) / 100.0
                                ).reshape(GRID_SIZE)
                        ta = (np.frombuffer(
                                  frame[TA_OFFSET:TA_OFFSET + 2],
                                  dtype=np.int16
                              )[0] / 100.0)
                        self.frame_ready.emit(temps, ta)
                    except Exception as e:
                        self.error.emit(f"Thermal parse error: {e}")

            except Exception as e:
                if self._running:
                    self.error.emit(f"Serial read error: {e}")
                    time.sleep(0.1)

    def stop(self):
        self._running = False
        self.wait(3000)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass


# ─── STRUCTSCAN analyze worker ───────────────────────────────────────
class AnalyzeWorker(QThread):
    result = pyqtSignal(dict)
    error  = pyqtSignal(str)

    def __init__(self, frame_bgr, stats, parent=None):
        super().__init__(parent)
        self.frame_bgr = frame_bgr
        self.stats     = stats

    def run(self):
        try:
            api_key = os.environ.get("OPENAI_API_KEY") or HARDCODED_API_KEY
            if not api_key:
                self.error.emit("No API key configured")
                return

            ok, buf = cv2.imencode(
                ".jpg", self.frame_bgr,
                [cv2.IMWRITE_JPEG_QUALITY, 88]
            )
            if not ok:
                self.error.emit("JPEG encode failed")
                return

            b64 = base64.b64encode(buf.tobytes()).decode("ascii")
            client = OpenAI(api_key=api_key)
            resp = client.chat.completions.create(
                model=OPENAI_MODEL,
                temperature=0.2,
                response_format={"type": "json_object"},
                messages=[{
                    "role": "user",
                    "content": [
                        {"type": "text", "text": self._prompt()},
                        {"type": "image_url", "image_url":
                            {"url": f"data:image/jpeg;base64,{b64}"}},
                    ],
                }],
            )
            data = json.loads(resp.choices[0].message.content)
            self.result.emit(data)
        except Exception as e:
            self.error.emit(str(e))

    def _prompt(self) -> str:
        s = self.stats
        return f"""You are STRUCTSCAN, a SCREENING assistant for building-surface
damage. You are NOT a substitute for a certified structural engineer or a
site inspection. Your output helps a human decide whether an in-person
inspection is warranted.

Inputs:
- Visible-light image captured at {s['distance_cm']:.1f} cm from the subject
- Thermal grid statistics (32x24 MLX90640):
    ambient = {s['ta']:.1f} °C
    min     = {s['tmin']:.1f} °C
    max     = {s['tmax']:.1f} °C

STEP 1 — SCENE CHECK (do this FIRST):
Look at the image. Is it a building WALL or surface (concrete, brick, plaster,
drywall, masonry, painted wall, ceiling, floor)? Answer "WALL", "NOT_WALL",
or "UNCLEAR".

Examples of NOT_WALL: a person, pet, food, phone screen, sky, outdoor scene,
furniture, interior of a room that is not focused on a wall, blurry/blank image.

STEP 2 — If NOT_WALL or UNCLEAR:
- Set scene_check accordingly.
- Set severity to "INVALID".
- Set confidence < 0.2.
- Write in summary a short factual description of what you actually see.
- Return empty arrays for all four list fields.

STEP 3 — Only if scene_check == "WALL":
Perform a careful damage assessment based on the visible image AND the thermal
statistics. Reference specific visual evidence you see.

Return ONLY a JSON object with this exact shape:
{{
  "scene_check": "WALL" | "NOT_WALL" | "UNCLEAR",
  "severity": "NONE" | "MINOR" | "MODERATE" | "SEVERE" | "INVALID",
  "summary": "one-sentence verdict",
  "visible_defects":     ["max 3 short items"],
  "thermal_anomalies":   ["max 3 short items"],
  "possible_causes":     ["max 3 short items"],
  "recommended_actions": ["max 3 short items"],
  "confidence": 0.0
}}

Damage guidelines:
- Cracks, spalling, exposed rebar, efflorescence, water stains, mold -> raise severity.
- Hot spots (tmax significantly above ta) -> possible air gaps, missing
  insulation, or overheating.
- Cold spots (tmin significantly below ta) -> possible moisture ingress or
  delamination.
- Be conservative. Never claim a structure is "safe".
"""


# ─── History card widget ─────────────────────────────────────────────
class HistoryCard(QFrame):
    clicked = pyqtSignal(str)

    def __init__(self, folder: str, record: dict, parent=None):
        super().__init__(parent)
        self.folder = folder
        self.setObjectName("historyCard")
        self.setFixedHeight(94)
        self.setCursor(Qt.CursorShape.PointingHandCursor)

        ai = record.get('ai', {})
        sev_color, sev_label = sev_color_and_label(ai)

        self.setStyleSheet(f"""
            QFrame#historyCard {{
                background-color: {C_BG_PANEL};
                border: 1px solid {C_BORDER};
                border-left: 3px solid {sev_color};
                border-radius: 4px;
            }}
            QFrame#historyCard:hover {{
                background-color: #0f1e34;
                border: 1px solid {C_TITLE};
                border-left: 3px solid {sev_color};
            }}
        """)

        h = QHBoxLayout(self)
        h.setContentsMargins(6, 6, 10, 6)
        h.setSpacing(10)

        cam_path = os.path.join(folder, "camera.jpg")
        if os.path.exists(cam_path):
            lbl = QLabel()
            lbl.setFixedSize(110, 82)
            pix = QPixmap(cam_path).scaled(
                lbl.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
            lbl.setPixmap(pix)
            lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lbl.setStyleSheet(f"background: #000; border: 1px solid {C_BORDER};")
            h.addWidget(lbl)

        thm_path = os.path.join(folder, "thermal.png")
        if os.path.exists(thm_path):
            lbl = QLabel()
            lbl.setFixedSize(100, 82)
            pix = QPixmap(thm_path).scaled(
                lbl.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.FastTransformation,
            )
            lbl.setPixmap(pix)
            lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lbl.setStyleSheet(f"background: #000; border: 1px solid {C_BORDER};")
            h.addWidget(lbl)

        v = QVBoxLayout()
        v.setSpacing(2)

        top = QHBoxLayout()
        top.setSpacing(6)

        ts = record.get('timestamp', '')[:19].replace('T', ' ')
        ts_lbl = QLabel(ts)
        ts_lbl.setFont(tech_font(9, spacing=1))
        ts_lbl.setStyleSheet(f"color: {C_TEXT_DIM};")
        top.addWidget(ts_lbl)
        top.addStretch()

        badge = QLabel(sev_label)
        badge.setFont(tech_font(9, bold=True, spacing=2))
        badge.setStyleSheet(
            f"color: {sev_color}; border: 1px solid {sev_color}; "
            f"border-radius: 3px; padding: 1px 6px;"
        )
        top.addWidget(badge)
        v.addLayout(top)

        summary = ai.get('summary', '') or ''
        if len(summary) > 95:
            summary = summary[:92] + "…"
        s_lbl = QLabel(summary)
        s_lbl.setFont(tech_font(9))
        s_lbl.setStyleSheet(f"color: {C_TEXT};")
        v.addWidget(s_lbl)

        stats = record.get('stats', {})
        dist_txt = format_distance(stats.get('distance_cm'))
        info = (
            f"📏 {dist_txt} cm   ·   "
            f"🌡️ {stats.get('ta', 0):.1f} °C   ·   "
            f"🔥 {stats.get('tmax', 0):.1f}   ·   "
            f"❄️ {stats.get('tmin', 0):.1f}"
        )
        i_lbl = QLabel(info)
        i_lbl.setFont(tech_font(9, spacing=1))
        i_lbl.setStyleSheet(f"color: {C_TEXT_DIM};")
        v.addWidget(i_lbl)

        v.addStretch()
        h.addLayout(v, 1)

        chev = QLabel("›")
        chev.setFont(tech_font(20, bold=True))
        chev.setStyleSheet(f"color: {C_TEXT_DIM};")
        h.addWidget(chev, 0, Qt.AlignmentFlag.AlignVCenter)

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.clicked.emit(self.folder)
        super().mousePressEvent(event)


# ─── Main dashboard ──────────────────────────────────────────────────
class SensorDashboard(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("STRUCTSCAN")
        self.setStyleSheet(STYLE)

        self._cam_error_logged = False
        self._blink_state      = True
        self._latest_temps     = None
        self._latest_ta        = 0.0
        self._current_cam_pixmap = None
        self._current_thm_pixmap = None

        self._last_frame_bgr   = None
        self._last_distance_cm = float('nan')
        self._analyzing        = False
        self._analyze_worker   = None
        self._pending_scan     = None
        self._history_count    = 0

        os.makedirs(HISTORY_DIR, exist_ok=True)

        if not (os.environ.get("OPENAI_API_KEY") or HARDCODED_API_KEY):
            print("WARNING: No API key configured — SCAN will fail.")

        # max_distance=3.0 m → gpiozero returns 300 cm when no echo
        try:
            self.ultrasonic = DistanceSensor(echo=24, trigger=23, max_distance=3)
        except Exception as e:
            print(f"Ultrasonic init error: {e}")
            self.ultrasonic = None

        self.worker = SerialWorker()
        self.worker.frame_ready.connect(self._on_thermal_frame)
        self.worker.error.connect(lambda m: print(m))
        self.worker.start()

        self.picam2 = Picamera2()
        cfg = self.picam2.create_preview_configuration(
            main={"size": (640, 480), "format": "RGB888"}
        )
        self.picam2.configure(cfg)
        self.picam2.start()
        try:
            self.picam2.set_controls({"AwbEnable": True, "AeEnable": True})
        except Exception as e:
            print(f"AWB/AE control error (non-fatal): {e}")
        time.sleep(1.2)

        self._build_ui()

        self.cam_timer = QTimer(self)
        self.cam_timer.timeout.connect(self.update_camera)
        self.cam_timer.start(CAM_INTERVAL_MS)

        self.sensor_timer = QTimer(self)
        self.sensor_timer.timeout.connect(self.update_sensors)
        self.sensor_timer.start(SENSOR_INTERVAL_MS)

        self.clock_timer = QTimer(self)
        self.clock_timer.timeout.connect(self._update_clock)
        self.clock_timer.start(CLOCK_INTERVAL_MS)

        self.blink_timer = QTimer(self)
        self.blink_timer.timeout.connect(self._blink_live)
        self.blink_timer.start(BLINK_INTERVAL_MS)

    # ──────────────────────────────────────────────────────────
    #  UI construction
    # ──────────────────────────────────────────────────────────
    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        root.addWidget(self._build_navbar())

        self.stack = QStackedWidget()
        self.stack.addWidget(self._build_dashboard_page())
        self.stack.addWidget(self._build_camera_page())
        self.stack.addWidget(self._build_thermal_page())
        self.stack.addWidget(self._build_history_page())
        root.addWidget(self.stack, 1)

        self._load_history()

    def _build_navbar(self):
        bar = QWidget()
        bar.setObjectName("navbar")
        bar.setFixedHeight(48)
        h = QHBoxLayout(bar)
        h.setContentsMargins(12, 0, 10, 0)
        h.setSpacing(6)

        title = QLabel("STRUCTSCAN")
        title.setFont(tech_font(12, bold=True, spacing=4))
        title.setStyleSheet(f"color: {C_TITLE};")
        h.addWidget(title)

        h.addSpacing(6)

        self.tab_group = QButtonGroup(self)
        self.tab_group.setExclusive(True)
        for i, name in enumerate(("HOME", "CAM", "THERM", "LOG")):
            btn = QPushButton(name)
            btn.setObjectName("tab")
            btn.setCheckable(True)
            btn.setFont(tech_font(10, bold=True, spacing=2))
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            if i == 0:
                btn.setChecked(True)
            self.tab_group.addButton(btn, i)
            h.addWidget(btn)
        self.tab_group.idClicked.connect(self._switch_tab)

        h.addStretch()

        self.live_dot = QLabel("● LIVE")
        self.live_dot.setFont(tech_font(10, bold=True, spacing=2))
        self.live_dot.setStyleSheet(f"color: {C_TITLE};")
        h.addWidget(self.live_dot)

        h.addSpacing(6)

        self.clock_label = QLabel("00:00:00")
        self.clock_label.setFont(tech_font(13, bold=True, spacing=2))
        self.clock_label.setStyleSheet(f"color: {C_TITLE};")
        h.addWidget(self.clock_label)

        # ─── EXIT button ────────────────────────────────────
        h.addSpacing(8)

        self.exit_btn = QPushButton("EXIT")
        self.exit_btn.setFont(tech_font(10, bold=True, spacing=2))
        self.exit_btn.setFixedHeight(30)
        self.exit_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.exit_btn.clicked.connect(self._on_exit_clicked)
        self.exit_btn.setStyleSheet(f"""
            QPushButton {{
                background-color: transparent;
                color: {C_ACCENT_RD};
                border: 1px solid {C_ACCENT_RD};
                border-radius: 4px;
                padding: 4px 10px;
                font-weight: bold;
            }}
            QPushButton:hover {{
                background-color: #2a0a14;
                color: #ff5c78;
            }}
        """)
        h.addWidget(self.exit_btn)

        return bar

    def _on_exit_clicked(self):
        dlg = QDialog(self)
        dlg.setWindowTitle("EXIT STRUCTSCAN")
        dlg.setStyleSheet(STYLE)
        dlg.setFixedSize(360, 160)

        v = QVBoxLayout(dlg)
        v.setContentsMargins(20, 20, 20, 20)
        v.setSpacing(14)

        lbl = QLabel("Exit STRUCTSCAN?")
        lbl.setFont(tech_font(14, bold=True, spacing=2))
        lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        lbl.setStyleSheet(f"color: {C_TEXT};")
        v.addWidget(lbl)

        hint = QLabel("All scans are saved to history.")
        hint.setFont(tech_font(9))
        hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        hint.setStyleSheet(f"color: {C_TEXT_DIM};")
        v.addWidget(hint)

        row = QHBoxLayout()
        row.setSpacing(10)

        cancel = QPushButton("CANCEL")
        cancel.setFont(tech_font(11, bold=True, spacing=2))
        cancel.setFixedHeight(42)
        cancel.clicked.connect(dlg.reject)
        row.addWidget(cancel)

        ok = QPushButton("EXIT")
        ok.setFont(tech_font(11, bold=True, spacing=2))
        ok.setFixedHeight(42)
        ok.setStyleSheet(f"""
            QPushButton {{
                background: transparent;
                color: {C_ACCENT_RD};
                border: 1px solid {C_ACCENT_RD};
                border-radius: 4px;
                font-weight: bold;
            }}
            QPushButton:hover {{ background-color: #2a0a14; }}
        """)
        ok.clicked.connect(dlg.accept)
        row.addWidget(ok)

        v.addLayout(row)

        if dlg.exec() == QDialog.DialogCode.Accepted:
            self.close()

    def _build_dashboard_page(self):
        page = QWidget()
        v = QVBoxLayout(page)
        v.setContentsMargins(6, 6, 6, 6)
        v.setSpacing(6)

        feeds = QHBoxLayout()
        feeds.setSpacing(6)
        feeds.addStretch()

        cam_panel, self.cam_label = self._make_feed_panel(
            "CAMERA // RGB LIVE", 372, 236)
        thm_panel, self.thermal_label = self._make_feed_panel(
            "THERMAL // 32×24", 372, 236)
        feeds.addWidget(cam_panel)
        feeds.addWidget(thm_panel)
        feeds.addStretch()
        v.addLayout(feeds)

        cards = QHBoxLayout()
        cards.setSpacing(6)
        self.dash_dist = self._make_card("DISTANCE", "cm", C_ACCENT_CY, 188, 72)
        self.dash_amb  = self._make_card("AMBIENT",  "°C", C_ACCENT_AM, 188, 72)
        self.dash_max  = self._make_card("MAX TEMP", "°C", C_ACCENT_RD, 188, 72)
        self.dash_min  = self._make_card("MIN TEMP", "°C", C_ACCENT_GR, 188, 72)
        for d in (self.dash_dist, self.dash_amb, self.dash_max, self.dash_min):
            cards.addWidget(d['frame'])
        v.addLayout(cards)

        gate_row = QHBoxLayout()
        gate_row.setSpacing(8)

        self.gate_dot = QLabel("●")
        self.gate_dot.setFont(tech_font(16, bold=True))
        gate_row.addWidget(self.gate_dot)

        self.gate_text = QLabel("CHECKING DISTANCE...")
        self.gate_text.setFont(tech_font(10, bold=True, spacing=2))
        gate_row.addWidget(self.gate_text)

        gate_row.addStretch()

        self.scan_btn = QPushButton("▶  SCAN")
        self.scan_btn.setFont(tech_font(12, bold=True, spacing=3))
        self.scan_btn.setFixedHeight(40)
        self.scan_btn.setMinimumWidth(200)
        self.scan_btn.setEnabled(False)
        self.scan_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.scan_btn.clicked.connect(self._on_scan_clicked)
        self.scan_btn.setStyleSheet(f"""
            QPushButton {{
                background-color: {C_BG_PANEL};
                color: {C_TEXT_DIM};
                border: 1px solid {C_BORDER};
                border-radius: 4px;
                padding: 6px 16px;
                font-weight: bold;
            }}
            QPushButton:enabled {{
                color: {C_ACCENT_GR};
                border: 1px solid {C_ACCENT_GR};
            }}
            QPushButton:enabled:hover {{ background-color: #0a2018; }}
        """)
        gate_row.addWidget(self.scan_btn)

        v.addLayout(gate_row)
        return page

    def _build_camera_page(self):
        page, self.cam_full_label, sv = self._build_detail_page(
            "CAMERA // RGB LIVE", 466, 350)
        self.cam_dist_full = self._add_side_stat(sv, "DISTANCE", "cm", C_ACCENT_CY)
        self.cam_amb_full  = self._add_side_stat(sv, "AMBIENT",  "°C", C_ACCENT_AM)
        self.cam_max_full  = self._add_side_stat(sv, "HOTTEST",  "°C", C_ACCENT_RD)
        sv.addStretch()
        return page

    def _build_thermal_page(self):
        page, self.thermal_full_label, sv = self._build_detail_page(
            "THERMAL // 32×24", 466, 350)
        self.thm_amb_full = self._add_side_stat(sv, "AMBIENT",  "°C", C_ACCENT_AM)
        self.thm_max_full = self._add_side_stat(sv, "HOTTEST",  "°C", C_ACCENT_RD)
        self.thm_min_full = self._add_side_stat(sv, "COLDEST",  "°C", C_ACCENT_GR)
        sv.addStretch()
        return page

    def _build_history_page(self):
        page = QWidget()
        v = QVBoxLayout(page)
        v.setContentsMargins(6, 6, 6, 6)
        v.setSpacing(4)

        header = QHBoxLayout()
        header.setSpacing(8)

        title = QLabel("SCAN HISTORY")
        title.setFont(tech_font(12, bold=True, spacing=3))
        title.setStyleSheet(
            f"color: {C_TITLE}; border-left: 3px solid {C_TITLE}; padding-left: 8px;")
        header.addWidget(title)

        header.addStretch()

        self.history_count_label = QLabel("0 SCANS")
        self.history_count_label.setFont(tech_font(10, bold=True, spacing=2))
        self.history_count_label.setStyleSheet(f"color: {C_TEXT_DIM};")
        header.addWidget(self.history_count_label)

        v.addLayout(header)

        self.history_scroll = QScrollArea()
        self.history_scroll.setWidgetResizable(True)
        self.history_scroll.setHorizontalScrollBarPolicy(
            Qt.ScrollBarPolicy.ScrollBarAlwaysOff)

        container = QWidget()
        self.history_layout = QVBoxLayout(container)
        self.history_layout.setContentsMargins(0, 4, 4, 4)
        self.history_layout.setSpacing(6)

        self.history_empty = QLabel(
            "No scans yet.\n\nPress  ▶ SCAN  on the dashboard to classify a wall."
        )
        self.history_empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.history_empty.setFont(tech_font(10))
        self.history_empty.setStyleSheet(f"color: {C_TEXT_DIM}; padding: 40px;")
        self.history_empty.setWordWrap(True)
        self.history_layout.addWidget(self.history_empty)
        self.history_layout.addStretch()

        self.history_scroll.setWidget(container)
        v.addWidget(self.history_scroll, 1)
        return page

    def _make_feed_panel(self, title_text, img_w, img_h):
        panel = QFrame()
        panel.setObjectName("panel")
        panel.setFixedSize(img_w + 8, img_h + 30)

        v = QVBoxLayout(panel)
        v.setContentsMargins(4, 4, 4, 4)
        v.setSpacing(2)

        title = QLabel(title_text)
        title.setFont(tech_font(10, bold=True, spacing=3))
        title.setFixedHeight(20)
        title.setStyleSheet(f"""
            color: {C_TITLE};
            border-left: 3px solid {C_TITLE};
            padding-left: 8px;
        """)
        v.addWidget(title)

        img = QLabel()
        img.setObjectName("feed")
        img.setFixedSize(img_w, img_h)
        img.setAlignment(Qt.AlignmentFlag.AlignCenter)
        v.addWidget(img)

        return panel, img

    def _make_card(self, label, unit, accent, w, h):
        frame = QFrame()
        frame.setObjectName("card")
        frame.setFixedSize(w, h)
        frame.setStyleSheet(f"""
            QFrame#card {{
                background-color: {C_BG_PANEL};
                border: 1px solid {C_BORDER};
                border-left: 3px solid {accent};
                border-radius: 4px;
            }}
        """)
        v = QVBoxLayout(frame)
        v.setContentsMargins(12, 6, 12, 6)
        v.setSpacing(2)

        lbl = QLabel(label)
        lbl.setFont(tech_font(9, bold=True, spacing=2))
        lbl.setStyleSheet(f"color: {C_TEXT_DIM};")
        v.addWidget(lbl)
        v.addStretch()

        row = QHBoxLayout()
        row.setSpacing(5)
        val = QLabel("---")
        val.setFont(tech_font(20, bold=True))
        val.setStyleSheet(f"color: {C_VALUE};")
        row.addWidget(val)
        u = QLabel(unit)
        u.setFont(tech_font(11, bold=True))
        u.setStyleSheet(f"color: {accent};")
        row.addWidget(u, 0, Qt.AlignmentFlag.AlignBottom)
        row.addStretch()
        v.addLayout(row)

        return {'frame': frame, 'value': val}

    def _build_detail_page(self, title, img_w, img_h):
        page = QWidget()
        h = QHBoxLayout(page)
        h.setContentsMargins(6, 6, 6, 6)
        h.setSpacing(6)

        feed_panel, feed_img = self._make_feed_panel(title, img_w, img_h)
        h.addWidget(feed_panel)

        side = QFrame()
        side.setObjectName("panel")
        side.setFixedSize(295, img_h + 30)
        sv = QVBoxLayout(side)
        sv.setContentsMargins(8, 8, 8, 8)
        sv.setSpacing(6)
        h.addWidget(side)

        return page, feed_img, sv

    def _add_side_stat(self, layout, label, unit, accent):
        frame = QFrame()
        frame.setObjectName("card")
        frame.setFixedHeight(104)
        frame.setStyleSheet(f"""
            QFrame#card {{
                background-color: {C_BG_PANEL};
                border: 1px solid {C_BORDER};
                border-left: 3px solid {accent};
                border-radius: 4px;
            }}
        """)
        v = QVBoxLayout(frame)
        v.setContentsMargins(12, 8, 12, 8)
        v.setSpacing(2)

        lbl = QLabel(label)
        lbl.setFont(tech_font(9, bold=True, spacing=2))
        lbl.setStyleSheet(f"color: {C_TEXT_DIM};")
        v.addWidget(lbl)
        v.addStretch()

        row = QHBoxLayout()
        row.setSpacing(6)
        val = QLabel("---")
        val.setFont(tech_font(24, bold=True))
        val.setStyleSheet(f"color: {C_VALUE};")
        row.addWidget(val)
        u = QLabel(unit)
        u.setFont(tech_font(11, bold=True))
        u.setStyleSheet(f"color: {accent};")
        row.addWidget(u, 0, Qt.AlignmentFlag.AlignBottom)
        row.addStretch()
        v.addLayout(row)

        layout.addWidget(frame)
        return val

    def _switch_tab(self, index):
        self.stack.setCurrentIndex(index)
        if index == 1 and self._current_cam_pixmap:
            self._apply_pixmap(self.cam_full_label,
                               self._current_cam_pixmap, smooth=True)
        elif index == 2 and self._current_thm_pixmap:
            self._apply_pixmap(self.thermal_full_label,
                               self._current_thm_pixmap, smooth=False)

    def _load_history(self):
        if not os.path.isdir(HISTORY_DIR):
            return
        try:
            folders = sorted(
                [f for f in os.listdir(HISTORY_DIR)
                 if os.path.isdir(os.path.join(HISTORY_DIR, f))],
                reverse=True
            )
        except Exception as e:
            print(f"History list error: {e}")
            return

        for name in folders:
            folder = os.path.join(HISTORY_DIR, name)
            json_path = os.path.join(folder, "data.json")
            if not os.path.exists(json_path):
                continue
            try:
                with open(json_path) as f:
                    record = json.load(f)
                self._add_history_card(folder, record)
            except Exception as e:
                print(f"History load error {folder}: {e}")

    def _add_history_card(self, folder: str, record: dict):
        card = HistoryCard(folder, record)
        card.clicked.connect(self._show_history_detail)
        self.history_layout.insertWidget(0, card)
        self._history_count += 1
        self.history_empty.setVisible(False)
        n = self._history_count
        self.history_count_label.setText(f"{n} SCAN{'S' if n != 1 else ''}")

    def _show_history_detail(self, folder: str):
        json_path = os.path.join(folder, "data.json")
        try:
            with open(json_path) as f:
                record = json.load(f)
        except Exception as e:
            print(f"Cannot load history record: {e}")
            return

        ai    = record.get('ai', {})
        stats = record.get('stats', {})

        dlg = QDialog(self)
        dlg.setWindowTitle("STRUCTSCAN — SCAN DETAIL")
        dlg.setStyleSheet(STYLE)
        dlg.setFixedSize(780, 460)

        v = QVBoxLayout(dlg)
        v.setContentsMargins(12, 10, 12, 10)
        v.setSpacing(6)

        sev_color, sev_label = sev_color_and_label(ai)
        scene = str(ai.get('scene_check', 'WALL')).upper()
        if scene == 'NOT_WALL' or sev_label == "NOT A WALL":
            banner_text = "⚠   NOT A WALL — SCAN REJECTED"
        else:
            banner_text = f"SEVERITY · {sev_label}"

        banner = QLabel(banner_text)
        banner.setFont(tech_font(18, bold=True, spacing=3))
        banner.setStyleSheet(
            f"color: {sev_color}; border: 1px solid {sev_color}; "
            f"border-radius: 4px; padding: 8px;"
        )
        banner.setAlignment(Qt.AlignmentFlag.AlignCenter)
        banner.setFixedHeight(48)
        v.addWidget(banner)

        row = QHBoxLayout()
        row.setSpacing(8)

        cam_path = os.path.join(folder, "camera.jpg")
        if os.path.exists(cam_path):
            lbl = QLabel()
            lbl.setFixedSize(240, 180)
            pix = QPixmap(cam_path).scaled(
                lbl.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
            lbl.setPixmap(pix)
            lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lbl.setStyleSheet(f"background: #000; border: 1px solid {C_BORDER};")
            row.addWidget(lbl)

        thm_path = os.path.join(folder, "thermal.png")
        if os.path.exists(thm_path):
            lbl = QLabel()
            lbl.setFixedSize(240, 180)
            pix = QPixmap(thm_path).scaled(
                lbl.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.FastTransformation,
            )
            lbl.setPixmap(pix)
            lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lbl.setStyleSheet(f"background: #000; border: 1px solid {C_BORDER};")
            row.addWidget(lbl)

        sv = QVBoxLayout()
        sv.setSpacing(3)

        def stat_row(label, value, unit, color):
            h = QHBoxLayout()
            h.setSpacing(4)
            l = QLabel(label)
            l.setFont(tech_font(9, bold=True, spacing=1))
            l.setStyleSheet(f"color: {C_TEXT_DIM};")
            l.setFixedWidth(82)
            h.addWidget(l)
            val = QLabel(f"{value}")
            val.setFont(tech_font(14, bold=True))
            val.setStyleSheet(f"color: {C_VALUE};")
            h.addWidget(val)
            u = QLabel(unit)
            u.setFont(tech_font(9, bold=True))
            u.setStyleSheet(f"color: {color};")
            h.addWidget(u, 0, Qt.AlignmentFlag.AlignBottom)
            h.addStretch()
            sv.addLayout(h)

        ts_str = record.get('timestamp', '')[:19].replace('T', ' ')
        ts_h = QLabel(ts_str)
        ts_h.setFont(tech_font(10, bold=True, spacing=1))
        ts_h.setStyleSheet(f"color: {C_TITLE};")
        sv.addWidget(ts_h)
        sv.addSpacing(4)

        stat_row("DISTANCE", format_distance(stats.get('distance_cm')),
                 "cm", C_ACCENT_CY)
        stat_row("AMBIENT",  f"{stats.get('ta', 0):.1f}",
                 "°C", C_ACCENT_AM)
        stat_row("HOTTEST",  f"{stats.get('tmax', 0):.1f}",
                 "°C", C_ACCENT_RD)
        stat_row("COLDEST",  f"{stats.get('tmin', 0):.1f}",
                 "°C", C_ACCENT_GR)
        sv.addStretch()

        row.addLayout(sv, 1)
        v.addLayout(row)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setStyleSheet(f"""
            QScrollArea {{
                border: 1px solid {C_BORDER};
                background: {C_BG_PANEL};
                border-radius: 4px;
            }}
            QScrollBar:vertical {{ background: {C_BG}; width: 8px; }}
            QScrollBar::handle:vertical {{
                background: {C_BORDER}; border-radius: 4px; min-height: 20px;
            }}
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
                height: 0;
            }}
        """)

        inner = QWidget()
        iv = QVBoxLayout(inner)
        iv.setContentsMargins(10, 8, 10, 8)
        iv.setSpacing(3)

        summary = ai.get('summary', '')
        if summary:
            s = QLabel(summary)
            s.setWordWrap(True)
            s.setFont(tech_font(10))
            s.setStyleSheet(f"color: {C_TEXT};")
            iv.addWidget(s)

        for label, key in (
            ("VISIBLE DEFECTS",     'visible_defects'),
            ("THERMAL ANOMALIES",   'thermal_anomalies'),
            ("POSSIBLE CAUSES",     'possible_causes'),
            ("RECOMMENDED ACTIONS", 'recommended_actions'),
        ):
            items = ai.get(key, []) or []
            if not items:
                continue
            h_lbl = QLabel(label)
            h_lbl.setFont(tech_font(10, bold=True, spacing=2))
            h_lbl.setStyleSheet(f"color: {C_TITLE}; padding-top: 4px;")
            iv.addWidget(h_lbl)
            for item in items:
                b = QLabel(f"•  {item}")
                b.setWordWrap(True)
                b.setFont(tech_font(10))
                b.setStyleSheet(f"color: {C_TEXT}; padding-left: 8px;")
                iv.addWidget(b)

        iv.addStretch()
        scroll.setWidget(inner)
        v.addWidget(scroll, 1)

        conf = float(ai.get('confidence', 0.0))
        cf = QLabel(
            f"CONFIDENCE · {conf:.0%}   |   "
            f"SCREENING ONLY — NOT A CERTIFIED INSPECTION"
        )
        cf.setFont(tech_font(9, bold=True, spacing=1))
        cf.setStyleSheet(f"color: {C_TEXT_DIM};")
        cf.setAlignment(Qt.AlignmentFlag.AlignCenter)
        v.addWidget(cf)

        close_btn = QPushButton("CLOSE")
        close_btn.setFont(tech_font(11, bold=True, spacing=2))
        close_btn.setFixedHeight(34)
        close_btn.clicked.connect(dlg.accept)
        v.addWidget(close_btn)

        dlg.exec()

    def _update_clock(self):
        self.clock_label.setText(datetime.now().strftime("%H:%M:%S"))

    def _blink_live(self):
        self._blink_state = not self._blink_state
        color = C_TITLE if self._blink_state else "#0a3a4a"
        self.live_dot.setStyleSheet(f"color: {color};")

    def _on_thermal_frame(self, temps, ta):
        self._latest_temps = temps
        self._latest_ta    = ta

    @staticmethod
    def _apply_pixmap(label, pixmap, smooth=True):
        mode = (Qt.TransformationMode.SmoothTransformation if smooth
                else Qt.TransformationMode.FastTransformation)
        label.setPixmap(pixmap.scaled(
            label.size(),
            Qt.AspectRatioMode.KeepAspectRatio,
            mode,
        ))

    def update_camera(self):
        try:
            frame = self.picam2.capture_array("main")
            if frame.ndim == 3 and frame.shape[2] == 4:
                frame = frame[:, :, :3]

            if CAMERA_IS_BGR:
                self._last_frame_bgr = frame.copy()
                display = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            else:
                self._last_frame_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                display = frame

            pil = Image.fromarray(display)
            pil.thumbnail((780, 520))
            pixmap = pil_to_pixmap(pil)
            self._current_cam_pixmap = pixmap

            current = self.stack.currentIndex()
            if current == 0:
                self._apply_pixmap(self.cam_label, pixmap, smooth=True)
            elif current == 1:
                self._apply_pixmap(self.cam_full_label, pixmap, smooth=True)

            self._cam_error_logged = False
        except Exception as e:
            if not self._cam_error_logged:
                print(f"Camera error: {e}")
                self._cam_error_logged = True

    def update_sensors(self):
        # ── Raw distance reading ────────────────────────────
        distance_cm = float('nan')
        if self.ultrasonic is not None:
            try:
                distance_cm = self.ultrasonic.distance * 100.0
            except Exception:
                pass

        # ── Interpret & gate ────────────────────────────────
        # gpiozero returns max_distance (300 cm) when no echo is received.
        # That's NOT a real distance — mask it.
        if math.isnan(distance_cm):
            dist_str   = "---"
            gate_color = C_TEXT_DIM
            gate_str   = "NO ECHO — CHECK SENSOR"
            allowed    = False
        elif distance_cm >= DIST_OUT_OF_RANGE_MIN:
            dist_str   = "O/R"
            gate_color = C_TEXT_DIM
            gate_str   = "NO OBSTACLE · OUT OF RANGE (>3 m)"
            allowed    = False
        elif DIST_GOOD_MIN <= distance_cm <= DIST_GOOD_MAX:
            dist_str   = f"{distance_cm:.1f}"
            gate_color = C_ACCENT_GR
            gate_str   = f"WALL LOCK · {distance_cm:.0f} cm · READY"
            allowed    = True
        elif 10 <= distance_cm < DIST_GOOD_MIN:
            dist_str   = f"{distance_cm:.1f}"
            gate_color = C_ACCENT_AM
            gate_str   = f"TOO CLOSE · {distance_cm:.0f} cm"
            allowed    = False
        elif DIST_GOOD_MAX < distance_cm < DIST_OUT_OF_RANGE_MIN:
            dist_str   = f"{distance_cm:.1f}"
            gate_color = C_ACCENT_AM
            gate_str   = f"TOO FAR · {distance_cm:.0f} cm"
            allowed    = False
        else:
            # < 10 cm — below sensor's reliable range
            dist_str   = f"{distance_cm:.1f}"
            gate_color = C_ACCENT_RD
            gate_str   = f"OUT OF RANGE · {distance_cm:.0f} cm"
            allowed    = False

        self._last_distance_cm = distance_cm

        # ── Thermal snapshot for heatmap ────────────────────
        temps = self._latest_temps
        ta    = self._latest_ta

        t_max = t_min = float('nan')
        if temps is not None:
            t_max = float(temps.max())
            t_min = float(temps.min())

            clipped = np.clip(temps, TEMP_MIN_C, TEMP_MAX_C)
            normalized = ((clipped - TEMP_MIN_C) /
                          (TEMP_MAX_C - TEMP_MIN_C) * 255).astype('uint8')
            heatmap = cv2.applyColorMap(normalized, cv2.COLORMAP_INFERNO)
            heatmap = cv2.resize(heatmap, (500, 375),
                                 interpolation=cv2.INTER_NEAREST)
            rgb = cv2.cvtColor(heatmap, cv2.COLOR_BGR2RGB)
            pixmap = pil_to_pixmap(Image.fromarray(rgb))
            self._current_thm_pixmap = pixmap

            current = self.stack.currentIndex()
            if current == 0:
                self._apply_pixmap(self.thermal_label, pixmap, smooth=False)
            elif current == 2:
                self._apply_pixmap(self.thermal_full_label, pixmap,
                                   smooth=False)

        def fmt(v):
            return "---" if (v is None or
                             (isinstance(v, float) and math.isnan(v))) \
                   else f"{v:.1f}"

        # ── Update stat displays ────────────────────────────
        self.dash_dist['value'].setText(dist_str)
        self.dash_amb['value'].setText(fmt(ta))
        self.dash_max['value'].setText(fmt(t_max))
        self.dash_min['value'].setText(fmt(t_min))

        self.cam_dist_full.setText(dist_str)
        self.cam_amb_full.setText(fmt(ta))
        self.cam_max_full.setText(fmt(t_max))

        self.thm_amb_full.setText(fmt(ta))
        self.thm_max_full.setText(fmt(t_max))
        self.thm_min_full.setText(fmt(t_min))

        # ── Gate indicator + scan availability ──────────────
        self.gate_dot.setStyleSheet(f"color: {gate_color};")
        self.gate_text.setText(gate_str)
        self.gate_text.setStyleSheet(f"color: {gate_color};")
        self.scan_btn.setEnabled(
            allowed and not self._analyzing and
            self._last_frame_bgr is not None
        )

    def _on_scan_clicked(self):
        if self._analyzing:
            return
        if self._last_frame_bgr is None or self._latest_temps is None:
            return

        self._analyzing = True
        self.scan_btn.setText("⏳ SCANNING…")
        self.scan_btn.setEnabled(False)

        ts      = datetime.now()
        ts_str  = ts.strftime("%Y%m%d_%H%M%S")
        uid     = uuid.uuid4().hex[:8]
        folder  = os.path.join(HISTORY_DIR, f"{ts_str}_{uid}")

        try:
            os.makedirs(folder, exist_ok=True)
        except Exception as e:
            print(f"Cannot create folder: {e}")
            self._reset_scan_btn()
            return

        cam_path = os.path.join(folder, "camera.jpg")
        try:
            cv2.imwrite(cam_path, self._last_frame_bgr)
        except Exception as e:
            print(f"Save camera error: {e}")

        temps = self._latest_temps.copy()
        ta    = float(self._latest_ta)
        t_min = float(temps.min())
        t_max = float(temps.max())

        clipped    = np.clip(temps, TEMP_MIN_C, TEMP_MAX_C)
        normalized = ((clipped - TEMP_MIN_C) /
                      (TEMP_MAX_C - TEMP_MIN_C) * 255).astype('uint8')
        heatmap    = cv2.applyColorMap(normalized, cv2.COLORMAP_INFERNO)
        heatmap    = cv2.resize(heatmap, (320, 240),
                                interpolation=cv2.INTER_NEAREST)
        thm_path = os.path.join(folder, "thermal.png")
        try:
            cv2.imwrite(thm_path, heatmap)
        except Exception as e:
            print(f"Save thermal error: {e}")

        stats = {
            'distance_cm': float(self._last_distance_cm),
            'ta': ta,
            'tmin': t_min,
            'tmax': t_max,
        }

        self._pending_scan = {
            'folder':    folder,
            'timestamp': ts.isoformat(),
            'cam_path':  cam_path,
            'thm_path':  thm_path,
            'stats':     stats,
        }

        self._analyze_worker = AnalyzeWorker(self._last_frame_bgr, stats)
        self._analyze_worker.result.connect(self._on_scan_result)
        self._analyze_worker.error.connect(self._on_scan_error)
        self._analyze_worker.start()

    def _reset_scan_btn(self):
        self._analyzing = False
        self.scan_btn.setText("▶  SCAN")

    def _on_scan_result(self, data):
        self._reset_scan_btn()
        if not self._pending_scan:
            return

        info = self._pending_scan
        record = {
            'timestamp': info['timestamp'],
            'stats':     info['stats'],
            'ai':        data,
        }
        try:
            with open(os.path.join(info['folder'], "data.json"), "w") as f:
                json.dump(record, f, indent=2)
        except Exception as e:
            print(f"Save JSON error: {e}")

        self._add_history_card(info['folder'], record)
        self._show_history_detail(info['folder'])
        self._pending_scan = None

    def _on_scan_error(self, msg):
        self._reset_scan_btn()
        print(f"Scan error: {msg}")

        if self._pending_scan:
            info = self._pending_scan
            record = {
                'timestamp': info['timestamp'],
                'stats':     info['stats'],
                'ai': {
                    'scene_check': 'UNCLEAR',
                    'severity':    'ERROR',
                    'summary':     f"AI call failed: {msg[:160]}",
                    'visible_defects':    [],
                    'thermal_anomalies':  [],
                    'possible_causes':    [],
                    'recommended_actions':[
                        "Retry the scan",
                        "Check internet connection and API key",
                    ],
                    'confidence': 0.0,
                },
            }
            try:
                with open(os.path.join(info['folder'], "data.json"), "w") as f:
                    json.dump(record, f, indent=2)
                self._add_history_card(info['folder'], record)
            except Exception as e:
                print(f"Save error record failed: {e}")

            self._pending_scan = None

        self.gate_text.setText(f"AI ERROR · {msg[:50]}")
        self.gate_text.setStyleSheet(f"color: {C_ACCENT_RD};")

    def keyPressEvent(self, event: QKeyEvent):
        if event.key() == Qt.Key.Key_Escape:
            self.close()
        else:
            super().keyPressEvent(event)

    def closeEvent(self, event):
        self.cam_timer.stop()
        self.sensor_timer.stop()
        self.clock_timer.stop()
        self.blink_timer.stop()
        try:
            self.picam2.stop()
        except Exception:
            pass
        try:
            self.worker.stop()
        except Exception:
            pass
        if self._analyze_worker and self._analyze_worker.isRunning():
            self._analyze_worker.quit()
            self._analyze_worker.wait(3000)
        event.accept()


def main():
    app = QApplication(sys.argv)
    w = SensorDashboard()
    w.showFullScreen()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()