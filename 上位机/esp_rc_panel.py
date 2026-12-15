#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
遥控器控制面板（极简上位机）
============================

把 `python_tools/串口遥控器控制.py` 的所有命令做成按钮，支持 **USB 数据线**
和 **蓝牙 BLE** 两种链路；右侧按遥控器 170×320 的小屏推算显示当前画面。

界面就三块：左边 TFT 推算画面，右边按钮区，底部设备日志。

命令按钮：
  - 调试模式：进入 / 退出（命令默认保持调试模式，黄灯常亮）
  - 页面跳转：HOME、NRF、设置、2.4G、蓝牙、WIFI、校准、蜂鸣器、开机音乐、
    关于、模块、模块详情、SD、姿态、USB、蓝牙方式、扫描列表、上位机、MQTT、电源
  - 参数设置：PARAM_IDS 里所有参数 + 数值
  - 按键：8 个十字键
  - 摇杆：左右 X/Y + 时长
  - 顶部按键 / 拨杆 / 旋钮（AUX）
  - 查询、重启/回 HOME、RAW 原始帧

TFT 画面是**推算**的：根据当前跳转到的页面、按下的按键、摇杆/旋钮/拨杆值
画出对应页面的大致样子，不是真机截图（真机截屏要 9 秒，蓝牙也不支持）。

运行：
    .venv\\Scripts\\python.exe 上位机\\esp_rc_panel.py
依赖：PyQt5、pyserial、bleak。
"""

from __future__ import annotations

import importlib.util
import sys
import threading
import time
from pathlib import Path

from PyQt5.QtCore import QObject, QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen
from PyQt5.QtWidgets import (QApplication, QCheckBox, QComboBox, QGridLayout,
                             QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                             QMainWindow, QMessageBox, QPlainTextEdit,
                             QPushButton, QScrollArea, QSpinBox, QVBoxLayout,
                             QWidget)

# ---------------------------------------------------------------- 载入命令工具
TOOL_PATH = Path(__file__).resolve().parent.parent / "python_tools" / "串口遥控器控制.py"
_spec = importlib.util.spec_from_file_location("rc_cli", str(TOOL_PATH))
rc = importlib.util.module_from_spec(_spec)
sys.modules["rc_cli"] = rc
_spec.loader.exec_module(rc)

# ---------------------------------------------------------------- 配色
BG = "#1e1e2e"
CARD = "#313244"
HOVER = "#45475a"
FG = "#cdd6f4"
DIM = "#a6adc8"
BLUE = "#89b4fa"
MAUVE = "#cba6f7"
GREEN = "#a6e3a1"
YELLOW = "#f9e2af"
RED = "#f38ba8"
CYAN = "#94e2d5"
PINK = "#f5c2e7"

STYLE = """
QWidget { background: %(bg)s; color: %(fg)s;
          font-family: "Microsoft YaHei UI", "Segoe UI"; font-size: 17px; }
QGroupBox { background: %(card)s; border: 1px solid %(hover)s;
            border-radius: 10px; margin-top: 16px; padding: 8px; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px;
                   color: %(yellow)s; font-weight: bold; font-size: 17px; background: %(card)s; }
QPushButton { background: %(hover)s; border: none; border-radius: 8px;
              padding: 9px 16px; color: %(fg)s; font-size: 17px; }
QPushButton:hover { background: #585b70; }
QPushButton:pressed { background: %(blue)s; color: #11111b; }
QPushButton:checked { background: %(mauve)s; color: #11111b; }
QPushButton:disabled { background: %(card)s; color: #6c7086; }
QComboBox, QLineEdit, QSpinBox { background: #181825; color: %(fg)s;
    border: 1px solid %(hover)s; border-radius: 7px; padding: 5px 8px;
    font-size: 17px; min-height: 28px; }
QComboBox QAbstractItemView { background: #181825; color: %(fg)s;
    selection-background-color: %(hover)s; }
QPlainTextEdit { background: #181825; color: %(fg)s; border-radius: 7px;
    border: 1px solid %(hover)s; font-family: Consolas; font-size: 12px; }
QLabel { background: transparent; }
QScrollArea { border: none; background: transparent; }
QCheckBox { color: %(fg)s; }
""" % dict(bg=BG, card=CARD, hover=HOVER, fg=FG, yellow=YELLOW, blue=BLUE,
           mauve=MAUVE)

PAGE_LABELS = [
    ("HOME", 0), ("NRF", 1), ("设置", 2), ("2.4G", 3), ("蓝牙设置", 4),
    ("WIFI", 5), ("校准", 6), ("蜂鸣器", 7), ("开机音乐", 8), ("关于", 9),
    ("模块", 10), ("模块详情", 11), ("SD卡", 12), ("姿态", 13), ("USB", 14),
    ("蓝牙方式", 15), ("扫描列表", 17), ("上位机", 19), ("MQTT", 20),
    ("电源", 21),
]

PARAM_LABELS = {
    "buzzer": "蜂鸣器", "tone": "音调", "backlight": "背光",
    "boot_music": "开机音乐", "rf24_ch": "2.4G 通道", "rf24_pa": "2.4G 功率",
    "rf24_retry": "2.4G 重传", "rf24_delay": "2.4G 间隔",
    "rf24_pipe": "2.4G 管道", "bt_tx": "蓝牙功率",
    "bt_interval": "蓝牙间隔", "bt_auto": "蓝牙自动连接",
    "bt_on": "蓝牙开关", "power_full": "电压上限", "power_empty": "电压下限",
    "power_low": "低压报警", "power_low_mv": "报警阈值",
    "sleep": "休眠", "brightness": "亮度",
}

QUERY_LABELS = {
    "boot_count": "开机次数", "uptime_s": "运行时长", "reset_reason": "重启原因",
    "free_heap": "空闲堆", "min_free_heap": "最小空闲堆", "rtc_time": "RTC 时间",
    "control_active": "控制模式", "sd_mounted": "SD 挂载",
}

KEY_BUTTONS = [("L上", "l_up"), ("L下", "l_down"), ("L左", "l_left"),
               ("L右", "l_right"), ("R上", "r_up"), ("R下", "r_down"),
               ("R左", "r_left"), ("R右", "r_right")]


# =========================================================================
# 链路
# =========================================================================
class Link(QObject):
    ready = pyqtSignal(bool, str)     # 连接结果（跨线程安全）

    def __init__(self):
        super().__init__()
        self.transport = None
        self.kind = ""
        self.ser = None
        self._buf = b""
        self.control = False

    # ---- 连接 ----
    def connect_async(self, kind, target, name):
        threading.Thread(target=self._do_connect,
                         args=(kind, target, name), daemon=True).start()

    def _do_connect(self, kind, target, name):
        try:
            self.close()
            if kind == "serial":
                ser = rc.make_serial(target, 115200)
                self.ser = ser
                self.transport = rc.SerialTransport(ser, target)
                self.kind = "serial"
                self.ready.emit(True, f"串口 {target} @115200")
            else:
                t = rc.BleTransport(name_filter=name or "ESP_", timeout=10)
                t.connect()
                self.transport = t
                self.kind = "ble"
                self.ready.emit(True, f"蓝牙 {name or 'ESP_'}")
        except Exception as e:
            self.close()
            self.ready.emit(False, f"连接失败：{e}")

    @property
    def connected(self):
        return self.transport is not None

    def send_frame(self, data: bytes) -> bool:
        if self.transport is None:
            return False
        try:
            self.transport.send(bytes(data))
            return True
        except Exception as e:
            print(f"[发送失败] {e}", file=sys.stderr)
            return False

    def send_cmd(self, mode, arg=0, value=0) -> bool:
        if self.transport is None:
            return False
        try:
            rc.send_cmd(self.transport, mode, arg, value)
            return True
        except Exception as e:
            print(f"[发送失败] {e}", file=sys.stderr)
            return False

    def poll_logs(self) -> str:
        if self.transport is None:
            return ""
        if self.kind == "serial":
            try:
                n = self.ser.in_waiting
                if not n:
                    return ""
                data = self.ser.read(n)
            except Exception:
                return ""
            self._buf += data
            out = []
            while b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                text = line.decode("utf-8", "replace").rstrip("\r")
                if text:
                    out.append(text)
            return "\n".join(out)
        try:
            return self.transport.read_logs(0)
        except Exception:
            return ""

    def close(self):
        try:
            if self.transport is not None:
                self.transport.close()
        except Exception:
            pass
        self.transport = None
        self.ser = None
        self._buf = b""
        self.control = False
        self.kind = ""


# =========================================================================
# TFT 推算画面（按 firmware/hardware/ui/ui.c 的坐标和配色 1:1 复刻）
# =========================================================================
ROOT = Path(__file__).resolve().parent.parent
ICON_DIR = ROOT / "will_SD" / "assets" / "icons"
HOME_FILES = ["rf24", "bt", "mqtt", "sd", "att", "set"]
HOME_NAMES = ["NRF", "蓝牙遥控", "MQTT", "SD卡", "姿态", "设置"]

# ui_theme.h 原色
C_BG = "#080A18"
C_PANEL = "#161A30"
C_FRAME = "#465A7D"
C_IDLE = "#5F7396"
C_TEXT = "#829BBE"
C_VALUE = "#FFFFFF"
C_PRESS = "#00DC78"
C_LEVER_UP = "#50C8FF"
C_LEVER_DOWN = "#FF9628"
C_KNOB = "#78EBFF"
C_KEY_PRESS = "#FF5A46"
C_BAR0 = "#28E63C"
C_WIFI = "#7A7AF0"


def _font(px, bold=False, mono=False):
    f = QFont("Consolas" if mono else "Microsoft YaHei UI")
    f.setPixelSize(px)          # 像素字号：和固件 24/16/12 号一一对应
    f.setBold(bold)
    return f


def _read_fw_version():
    try:
        txt = (ROOT / "hardware" / "ui" / "firmware_version.h").read_text(
            encoding="utf-8", errors="ignore")
        import re
        m = re.search(r'FW_VERSION\s+"([^"]+)"', txt)
        return m.group(1) if m else "?"
    except Exception:
        return "?"


def _load_img1(name):
    """读 /will_SD/assets/icons/<name>.img（IMG1 + RGB565 BE），转 QImage。"""
    path = ICON_DIR / (name + ".img")
    if not path.exists():
        for f in ICON_DIR.glob("*.img"):
            if f.stem.lower() == name.lower():
                path = f
                break
    try:
        data = path.read_bytes()
    except Exception:
        return None
    if len(data) < 12 or data[:4] != b"IMG1":
        return None
    import struct
    w, h = struct.unpack_from("<HH", data, 4)
    if w <= 0 or h <= 0 or len(data) < 12 + w * h * 2:
        return None
    buf = bytearray(w * h * 3)
    px = data[12:]
    for i in range(w * h):
        c = (px[i * 2] << 8) | px[i * 2 + 1]
        o = i * 3
        if c == 0xF81F:                 # 透明键 = 背景色
            buf[o], buf[o + 1], buf[o + 2] = 0x08, 0x0A, 0x18
        else:
            buf[o] = ((c >> 11) & 0x1F) * 255 // 31
            buf[o + 1] = ((c >> 5) & 0x3F) * 255 // 63
            buf[o + 2] = (c & 0x1F) * 255 // 31
    img = QImage(bytes(buf), w, h, w * 3, QImage.Format_RGB888)
    return img.copy()


class TftView(QWidget):
    SCALE = 3                       # 170×320 → 510×960

    # ui.c 里的布局常量
    TOP_X = (22, 63, 104, 145)
    TOP_Y, TOP_R = 41, 10
    SL_X = (10, 88)
    SL_Y1, SL_Y2, SL_W = 57, 71, 72
    LV_X = (12, 51, 90, 129)
    LV_Y1, LV_Y2, LV_W = 89, 141, 28
    JS_X = (12, 96)
    JS_Y1, JS_SIZE, JS_MARGIN, JS_KNOB_R = 159, 60, 9, 6
    KEY_CX = (46, 124)
    KEY_CY, KEY_R, KEY_GAP = 252, 8, 22
    BAR = (12, 296, 146, 7)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.page = 0
        self.home_sel = 0
        self.set_sel = 0
        self.keys = 0
        self.joy = [50, 50, 50, 50]
        self.knob = [50, 50]
        self.lever = [False] * 4
        self.top = [False] * 4
        self.backlight = 80
        self.clock = ""              # 没有 RTC 时间就不画
        self.temp = "23.1C"
        self.boot_count = 0
        self.fw_version = _read_fw_version()
        self._icons = {}
        self.setFixedSize(170 * self.SCALE + 4, 320 * self.SCALE + 4)

    # ---------- 基础 ----------
    def _icon(self, i):
        if i not in self._icons:
            self._icons[i] = _load_img1(HOME_FILES[i])
        return self._icons[i]

    def _battery(self, p):
        x, y, w, h = 126, 3, 40, 24
        p.setPen(QPen(QColor(C_PRESS), 2))
        p.setBrush(QColor(C_BG))
        p.drawRoundedRect(QRectF(x, y, w, h), 4, 4)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(C_PRESS))
        p.drawRoundedRect(QRectF(x + 3, y + 3, w - 6, h - 6), 2, 2)
        p.setPen(QPen(QColor(C_VALUE)))
        p.setFont(_font(11, True, mono=True))
        p.drawText(QRectF(x, y, w, h), Qt.AlignCenter, "100%")

    def _badges(self, p):
        # WiFi 三弧 + 点（ui.c 手绘圆弧）
        cx, cy = 10, 21
        p.setPen(QPen(QColor(C_WIFI), 2))
        p.setBrush(Qt.NoBrush)
        for r in (3, 6, 9):
            p.drawArc(QRectF(cx - r, cy - r, r * 2, r * 2), 35 * 16, 110 * 16)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(C_WIFI))
        p.drawEllipse(QRectF(cx - 1.5, cy - 1.5, 3, 3))
        # 蓝牙小图标：竖线 + 两个三角 + 未连接斜杠
        bx, cy = 31, 17
        p.setPen(QPen(QColor("#50C8FF"), 1.4))
        p.drawLine(QPointF(bx, cy - 5), QPointF(bx, cy + 5))
        p.drawLine(QPointF(bx, cy - 5), QPointF(bx + 4, cy - 2))
        p.drawLine(QPointF(bx + 4, cy - 2), QPointF(bx - 4, cy + 3))
        p.drawLine(QPointF(bx - 4, cy + 3), QPointF(bx, cy + 5))
        p.drawLine(QPointF(bx, cy + 5), QPointF(bx + 4, cy + 2))
        p.drawLine(QPointF(bx + 4, cy + 2), QPointF(bx - 4, cy - 3))
        p.drawLine(QPointF(bx - 4, cy - 3), QPointF(bx, cy - 5))
        p.setPen(QPen(QColor("#FF5A46"), 1.4))
        p.drawLine(QPointF(bx - 5, cy + 5), QPointF(bx + 5, cy - 5))

    def _header(self, p, title):
        p.fillRect(QRectF(0, 0, 170, 32), QColor(C_PANEL))
        p.setPen(QPen(QColor(C_FRAME)))
        p.drawLine(QRectF(0, 32, 170, 0).topLeft(),
                   QRectF(170, 32, 0, 0).topLeft())
        p.setPen(QPen(QColor(C_VALUE)))
        p.setFont(_font(24, True))
        p.drawText(QRectF(6, 2, 160, 28), Qt.AlignVCenter | Qt.AlignLeft, title)

    def _menu_row(self, p, y, name, sel, height=24, font_px=24):
        x, w = 8, 154
        if sel:
            p.fillRect(QRectF(x, y, w, height), QColor(C_PANEL))
            p.setPen(QPen(QColor(C_FRAME)))
            p.drawLine(QRectF(x, y + 4, 0, 0).topLeft(),
                       QRectF(x, y + height - 5, 0, 0).topLeft())
            p.drawLine(QRectF(x + w - 1, y + 4, 0, 0).topLeft(),
                       QRectF(x + w - 1, y + height - 5, 0, 0).topLeft())
        p.setPen(QPen(QColor(C_VALUE if sel else C_TEXT)))
        p.setFont(_font(font_px))
        p.drawText(QRectF(x + 4, y, w - 4, height),
                   Qt.AlignVCenter | Qt.AlignLeft, name)

    def _value_row(self, p, y, name, value, sel):
        x, w, h = 8, 154, 40
        if sel:
            p.fillRect(QRectF(x, y, w, h), QColor(C_PANEL))
        p.setPen(QPen(QColor(C_TEXT)))
        p.setFont(_font(16))
        p.drawText(QRectF(x + 4, y, 72, h),
                   Qt.AlignVCenter | Qt.AlignLeft, name)
        p.setPen(QPen(QColor(C_VALUE if sel else C_LEVER_UP)))
        p.setFont(_font(24))
        p.drawText(QRectF(x + 70, y, w - 74, h),
                   Qt.AlignVCenter | Qt.AlignRight, str(value))

    def _hint(self, p, y, text):
        p.setPen(QPen(QColor(C_TEXT)))
        p.setFont(_font(16))
        p.drawText(QRectF(6, y, 158, 18), Qt.AlignVCenter | Qt.AlignLeft, text)

    # ---------- 各页面 ----------
    def _paint_home(self, p):
        img = self._icon(self.home_sel)
        if img is not None:
            p.drawImage(QRectF(0, 0, 170, 320), img)
        self._battery(p)
        self._badges(p)
        if self.clock:
            p.setPen(QPen(QColor(C_VALUE)))
            p.setFont(_font(16))
            p.drawText(QRectF(0, 30, 170, 18), Qt.AlignCenter, self.clock)
        p.setPen(QPen(QColor(C_IDLE)))
        p.setFont(_font(16))
        p.drawText(QRectF(90, 50, 76, 18), Qt.AlignRight | Qt.AlignVCenter,
                   self.temp)
        p.setPen(QPen(QColor(C_TEXT)))
        p.setFont(_font(24))
        name = HOME_NAMES[self.home_sel]
        w = p.fontMetrics().width(name)
        p.drawText(QRectF((170 - w) / 2, 232, w, 28),
                   Qt.AlignVCenter | Qt.AlignLeft, name)
        span = 5 * 16
        x0 = (170 - span) // 2
        for i in range(6):
            x = x0 + i * 16
            if i == self.home_sel:
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(C_PRESS))
                p.drawEllipse(QRectF(x - 3, 274 - 3, 6, 6))
            else:
                p.setPen(QPen(QColor(C_IDLE)))
                p.setBrush(Qt.NoBrush)
                p.drawEllipse(QRectF(x - 3, 274 - 3, 6, 6))
        self._bar(p)
        p.setPen(QPen(QColor(C_TEXT)))
        p.setFont(_font(12, mono=True))
        p.drawText(QRectF(2, 307, 40, 12), Qt.AlignLeft | Qt.AlignVCenter,
                   "V" + self.fw_version)
        p.drawText(QRectF(120, 307, 48, 12), Qt.AlignRight | Qt.AlignVCenter,
                   f"B:{self.boot_count}")

    def _bar(self, p):
        x, y, w, h = self.BAR
        p.setPen(QPen(QColor(C_FRAME)))
        p.setBrush(Qt.NoBrush)
        p.drawRect(QRectF(x, y, w, h))

    def _paint_remote(self, p):
        self._battery(p)
        self._badges(p)
        for i in range(4):
            cx = self.TOP_X[i]
            on = self.top[i]
            p.setPen(QPen(QColor(C_PRESS if on else C_IDLE), 2))
            p.setBrush(QColor(C_PRESS) if on else Qt.NoBrush)
            p.drawEllipse(QRectF(cx - self.TOP_R, self.TOP_Y - self.TOP_R,
                                 self.TOP_R * 2, self.TOP_R * 2))
        for i in range(2):
            x = self.SL_X[i]
            p.setPen(QPen(QColor(C_FRAME)))
            p.setBrush(Qt.NoBrush)
            p.drawRect(QRectF(x, self.SL_Y1, self.SL_W, self.SL_Y2 - self.SL_Y1))
            fill = int((self.SL_W - 4) * self.knob[i] / 100.0)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(C_PRESS))
            p.drawRect(QRectF(x + 2, self.SL_Y1 + 2, fill,
                              self.SL_Y2 - self.SL_Y1 - 4))
            p.setPen(QPen(QColor(C_VALUE)))
            p.setFont(_font(16))
            p.drawText(QRectF(x, 72, self.SL_W, 18), Qt.AlignCenter,
                       str(self.knob[i]))
        for i in range(4):
            x = self.LV_X[i]
            p.setPen(QPen(QColor(C_FRAME)))
            p.setBrush(Qt.NoBrush)
            p.drawRect(QRectF(x, self.LV_Y1, self.LV_W,
                              self.LV_Y2 - self.LV_Y1))
            half = (self.LV_Y2 - self.LV_Y1) // 2
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(C_LEVER_UP if self.lever[i] else C_LEVER_DOWN))
            if self.lever[i]:
                p.drawRect(QRectF(x + 2, self.LV_Y1 + 2, self.LV_W - 4,
                                  half - 2))
            else:
                p.drawRect(QRectF(x + 2, self.LV_Y1 + half, self.LV_W - 4,
                                  half - 2))
        for i in range(2):
            bx = self.JS_X[i]
            p.setPen(QPen(QColor(C_FRAME)))
            p.setBrush(Qt.NoBrush)
            p.drawRect(QRectF(bx, self.JS_Y1, self.JS_SIZE, self.JS_SIZE))
            p.drawLine(QRectF(bx, self.JS_Y1 + 30, 0, 0).topLeft(),
                       QRectF(bx + self.JS_SIZE, self.JS_Y1 + 30, 0, 0).topLeft())
            p.drawLine(QRectF(bx + 30, self.JS_Y1, 0, 0).topLeft(),
                       QRectF(bx + 30, self.JS_Y1 + self.JS_SIZE, 0, 0).topLeft())
            jx, jy = self.joy[i * 2], self.joy[i * 2 + 1]
            px = bx + 30 + (jx - 50) / 50.0 * (30 - self.JS_MARGIN)
            py = self.JS_Y1 + 30 - (jy - 50) / 50.0 * (30 - self.JS_MARGIN)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(C_KNOB))
            p.drawEllipse(QRectF(px - self.JS_KNOB_R, py - self.JS_KNOB_R,
                                 self.JS_KNOB_R * 2, self.JS_KNOB_R * 2))
            p.setPen(QPen(QColor(C_VALUE)))
            p.setFont(_font(16))
            p.drawText(QRectF(bx, 141, self.JS_SIZE, 18), Qt.AlignCenter,
                       str(jx))
            p.save()
            tx = bx - 5 if i == 0 else bx + self.JS_SIZE + 5
            p.translate(tx, self.JS_Y1 + self.JS_SIZE / 2)
            p.rotate(-90)
            p.drawText(QRectF(-30, -8, 60, 16), Qt.AlignCenter, str(jy))
            p.restore()
        for side in range(2):
            cx = self.KEY_CX[side]
            for idx, (dx, dy) in enumerate(((0, -1), (0, 1), (-1, 0), (1, 0))):
                k = side * 4 + idx
                kx, ky = cx + dx * self.KEY_GAP, self.KEY_CY + dy * self.KEY_GAP
                on = bool(self.keys & (1 << k))
                p.setPen(QPen(QColor(C_KEY_PRESS if on else C_IDLE), 2))
                p.setBrush(QColor(C_KEY_PRESS) if on else Qt.NoBrush)
                p.drawEllipse(QRectF(kx - self.KEY_R, ky - self.KEY_R,
                                     self.KEY_R * 2, self.KEY_R * 2))
        self._bar(p)

    def _paint_list(self, p, title, items, sel, row_h=24, y0=42, font_px=24,
                    hint=None):
        self._header(p, title)
        rows = max(1, (290 - y0) // row_h)
        top = max(0, min(sel - rows + 1, max(0, len(items) - rows)))
        for slot in range(min(rows, len(items))):
            i = top + slot
            self._menu_row(p, y0 + slot * row_h, items[i], i == sel,
                           row_h, font_px)
        if hint:
            self._hint(p, 292, hint)

    def _paint_values(self, p, title, rows, sel_value=None):
        self._header(p, title)
        for i, (name, val) in enumerate(rows):
            self._value_row(p, 42 + i * 40, name, val,
                            i == (sel_value if sel_value is not None else -1))

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#0c0e16"))
        p.translate(2, 2)
        p.scale(self.SCALE, self.SCALE)
        p.fillRect(QRectF(0, 0, 170, 320), QColor(C_BG))

        page = self.page
        if page == 0:
            self._paint_home(p)
        elif page == 1:
            self._paint_remote(p)
        elif page == 2:
            self._paint_list(p, "设置", [
                "U盘连接", "2.4G设置", "蓝牙设置", "WIFI设置", "摇杆旋钮校准",
                "蜂鸣器", "开机音乐", "清除开机次数", "关于", "模块信息",
                "电源管理"], self.set_sel)
        elif page == 15:
            self._paint_list(p, "蓝牙遥控",
                             ["自主选择连接", "蓝牙鼠标"], self.set_sel,
                             row_h=44, y0=52, font_px=16)
            self._hint(p, 236, "R上/下选择")
            self._hint(p, 254, "L上进入")
            self._hint(p, 272, "L下返回")
        elif page == 13:
            self._header(p, "姿态")
            for i, name in enumerate(("俯仰", "横滚", "偏航", "温度")):
                self._value_row(p, 150 + i * 26, name, "--", -1)
            self._hint(p, 256, "L上归零 L下返回")
        elif page == 12:
            self._paint_list(p, "SD卡",
                             ["assets/", "config/", "firmware/", "logs/",
                              "screenshots/"], self.set_sel, row_h=26,
                             font_px=16)
        elif page == 3:
            self._paint_values(p, "2.4G设置", [
                ("射频通道", "77"), ("发射功率", "0dBm"), ("重传次数", "10"),
                ("重传间隔", "1000us"), ("接收管道", "0x01"),
                ("一键重置", ">")], self.set_sel)
        elif page == 4:
            self._paint_values(p, "蓝牙遥控设置", [
                ("蓝牙开关", "开"), ("名称", "ESP_0xFF"),
                ("发射功率", "0dBm"), ("连接间隔", "30ms"),
                ("自动连接", "关"), ("清除配对", ">")], self.set_sel)
        elif page == 21:
            self._paint_values(p, "电源管理", [
                ("电压上限", "4.10V"), ("电压下限", "3.50V"),
                ("低压报警", "开"), ("报警阈值", "3.40V"),
                ("屏幕亮度", f"{self.backlight}%"), ("休眠时间", "10分")],
                self.set_sel)
        elif page == 7:
            self._paint_values(p, "蜂鸣器设置",
                               [("开关", "开"), ("音调", "中高")], self.set_sel)
            self._hint(p, 226, "R上/下选 L左/右调")
            self._hint(p, 254, "L上试响 L下退出")
        elif page == 6:
            self._paint_list(p, "摇杆旋钮校准",
                             ["左摇杆", "右摇杆", "左旋钮", "右旋钮",
                              "全部恢复默认"], self.set_sel)
            self._hint(p, 236, "R上下 选择  L上 进入")
            self._hint(p, 254, "L下 返回设置")
        elif page == 8:
            self._paint_list(p, "开机音乐",
                             ["开机播放", "Windows开机", "超级马里奥",
                              "塞尔达传说", "塞尔达摇篮曲"], self.set_sel,
                             row_h=26, font_px=16)
            self._hint(p, 246, "R上下 翻曲目")
            self._hint(p, 268, "L上 选定  L下 退出")
        elif page == 5:
            self._paint_list(p, "WIFI", ["WiFi 开关", "热点列表…"],
                             self.set_sel, font_px=20)
        elif page == 20:
            self._paint_list(p, "MQTT", ["broker 1", "broker 2"], self.set_sel,
                             row_h=26, font_px=16)
        elif page == 9:
            self._header(p, "关于")
        elif page == 11:
            self._header(p, "模块详情")
            self._value_row(p, 44, "模块参数", "--", -1)
        elif page == 14:
            self._header(p, "U盘连接")
            self._hint(p, 60, "按L上进入U盘模式")
        else:
            self._header(p, f"页面 {page}")
            p.setPen(QPen(QColor(C_TEXT)))
            p.setFont(_font(16))
            p.drawText(QRectF(0, 120, 170, 20), Qt.AlignCenter, "推算画面")


# =========================================================================
# 主窗口
# =========================================================================
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("遥控器控制面板")
        self.setStyleSheet(STYLE)
        self.resize(1280, 900)
        self.link = Link()
        self.link.ready.connect(self._on_link_ready)
        self._connecting = False
        self._pressed_key = None
        self._run_timer = QTimer(self)
        self._run_timer.setInterval(50)
        self._run_timer.timeout.connect(self._run_tick)
        self._run_end = 0
        self._log_timer = QTimer(self)
        self._log_timer.setInterval(150)
        self._log_timer.timeout.connect(self._poll_logs)
        self._log_timer.start()

        root = QWidget()
        lay = QHBoxLayout(root)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(10)
        lay.addWidget(self._build_tft_panel(), 0)
        lay.addWidget(self._build_right(), 1)
        self.setCentralWidget(root)
        self._refresh_ports()
        self._set_conn_state(False, "未连接")

    # ---------------- 左侧 TFT ----------------
    def _build_tft_panel(self):
        box = QGroupBox("TFT 推算画面（170×320）")
        v = QVBoxLayout(box)
        self.tft = TftView()
        v.addWidget(self.tft, 0, Qt.AlignTop | Qt.AlignHCenter)
        tip = QLabel("根据页面/按键/摇杆值推算，不是真机截图")
        tip.setStyleSheet(f"color:{DIM}; font-size:12px;")
        v.addWidget(tip)
        v.addStretch(1)
        return box

    # ---------------- 右侧按钮区 ----------------
    def _build_right(self):
        wrap = QWidget()
        v = QVBoxLayout(wrap)
        v.setContentsMargins(0, 0, 0, 0)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        body = QWidget()
        hb = QHBoxLayout(body)
        hb.setSpacing(12)
        col1 = QVBoxLayout()
        col2 = QVBoxLayout()
        for c in (col1, col2):
            c.setSpacing(10)
        hb.addLayout(col1, 3)
        hb.addLayout(col2, 2)

        def btn(text, w=150, h=42):
            b = QPushButton(text)
            b.setFixedSize(w, h)
            return b

        def grid_group(title):
            """标题 + 左上角紧凑网格 + 右侧留白，按钮不会被拉成长条。"""
            g = QGroupBox(title)
            h = QHBoxLayout(g)
            h.setContentsMargins(10, 6, 10, 10)
            inner = QWidget()
            grid = QGridLayout(inner)
            grid.setSpacing(8)
            h.addWidget(inner)
            h.addStretch(1)
            return g, grid

        # 连接
        g = QGroupBox("连接")
        h = QHBoxLayout(g)
        inner = QWidget()
        f = QGridLayout(inner)
        f.setHorizontalSpacing(10)
        f.setVerticalSpacing(8)
        self.cmb_kind = QComboBox()
        self.cmb_kind.addItem("USB 数据线（串口）", "serial")
        self.cmb_kind.addItem("蓝牙 BLE", "ble")
        self.cmb_kind.currentIndexChanged.connect(self._refresh_ports)
        self.cmb_kind.setFixedWidth(280)
        self.cmb_target = QComboBox()
        self.cmb_target.setEditable(True)
        self.cmb_target.setFixedWidth(360)
        self.edit_ble = QLineEdit("ESP_")
        self.edit_ble.setPlaceholderText("蓝牙名字过滤")
        self.edit_ble.setFixedWidth(360)
        self.btn_refresh = QPushButton("刷新")
        self.btn_refresh.setFixedSize(90, 38)
        self.btn_refresh.clicked.connect(self._refresh_ports)
        self.btn_connect = QPushButton("连接")
        self.btn_connect.setFixedSize(140, 42)
        self.btn_connect.clicked.connect(self._toggle_connect)
        self.lbl_conn = QLabel("未连接")
        f.addWidget(QLabel("方式"), 0, 0)
        f.addWidget(self.cmb_kind, 0, 1)
        f.addWidget(QLabel("端口/设备"), 1, 0)
        f.addWidget(self.cmb_target, 1, 1)
        f.addWidget(self.btn_refresh, 1, 2)
        f.addWidget(QLabel("蓝牙名"), 2, 0)
        f.addWidget(self.edit_ble, 2, 1)
        f.addWidget(self.btn_connect, 3, 1)
        f.addWidget(self.lbl_conn, 3, 2)
        h.addWidget(inner)
        h.addStretch(1)
        col1.addWidget(g)

        # 调试模式
        g = QGroupBox("调试模式")
        h = QHBoxLayout(g)
        b = btn("进入调试", 140)
        b.clicked.connect(self._cmd_enter)
        h.addWidget(b)
        b = btn("退出调试", 140)
        b.clicked.connect(self._cmd_exit)
        h.addWidget(b)
        h.addWidget(QLabel("命令默认保持调试模式"))
        h.addStretch(1)
        col1.addWidget(g)

        # 页面跳转
        g, grid = grid_group("页面跳转（自动先进入调试）")
        for i, (name, pid) in enumerate(PAGE_LABELS):
            b = btn(name, 122, 40)
            b.clicked.connect(lambda _=False, p=pid: self._cmd_goto(p))
            grid.addWidget(b, i // 5, i % 5)
        col1.addWidget(g)

        # 参数设置
        g = QGroupBox("参数设置")
        h = QHBoxLayout(g)
        self.cmb_param = QComboBox()
        for name, pid in rc.PARAM_IDS.items():
            self.cmb_param.addItem(f"{PARAM_LABELS.get(name, name)} ({pid})", pid)
        self.cmb_param.setFixedWidth(360)
        self.spin_value = QSpinBox()
        self.spin_value.setRange(0, 65535)
        self.spin_value.setValue(80)
        self.spin_value.setFixedWidth(110)
        b = btn("发送 SET", 130)
        b.clicked.connect(self._cmd_set)
        h.addWidget(self.cmb_param)
        h.addWidget(self.spin_value)
        h.addWidget(b)
        h.addStretch(1)
        col1.addWidget(g)

        # 按键
        g, grid = grid_group("按键（单击 = 按住 0.15 秒）")
        for i, (label, key) in enumerate(KEY_BUTTONS):
            bb = btn(label, 122, 44)
            bb.clicked.connect(lambda _=False, k=key: self._press_key(k))
            grid.addWidget(bb, i // 4, i % 4)
        col1.addWidget(g)

        # 摇杆
        g, grid = grid_group("摇杆 RUN")
        self.spin_joy = []
        for i, name in enumerate(("左X", "左Y", "右X", "右Y")):
            sp = QSpinBox()
            sp.setRange(0, 100)
            sp.setValue(50)
            sp.setFixedWidth(80)
            sp.valueChanged.connect(self._sync_tft)
            self.spin_joy.append(sp)
            grid.addWidget(QLabel(name), 0, i)
            grid.addWidget(sp, 1, i)
        self.spin_dur = QSpinBox()
        self.spin_dur.setRange(1, 20)
        self.spin_dur.setValue(1)
        self.spin_dur.setSuffix(" 秒")
        self.spin_dur.setFixedWidth(100)
        b = btn("发送 RUN", 130)
        b.clicked.connect(self._cmd_run)
        self.btn_run_stop = btn("停止", 80)
        self.btn_run_stop.clicked.connect(self._run_stop)
        grid.addWidget(self.spin_dur, 0, 4)
        grid.addWidget(b, 1, 4)
        grid.addWidget(self.btn_run_stop, 1, 5)
        col2.addWidget(g)

        # AUX
        g, grid = grid_group("顶部按键 / 拨杆 / 旋钮（AUX）")
        self.chk_top = []
        self.chk_lever = []
        for i in range(4):
            cb = QCheckBox(f"T{i + 1}")
            cb.setFixedWidth(50)
            cb.toggled.connect(self._sync_tft)
            self.chk_top.append(cb)
            grid.addWidget(cb, 0, i)
            cb2 = QCheckBox(f"拨{i + 1}")
            cb2.setFixedWidth(62)
            cb2.toggled.connect(self._sync_tft)
            self.chk_lever.append(cb2)
            grid.addWidget(cb2, 1, i)
        self.spin_knob = []
        for i in range(2):
            sp = QSpinBox()
            sp.setRange(0, 100)
            sp.setValue(50)
            sp.setFixedWidth(90)
            sp.valueChanged.connect(self._sync_tft)
            self.spin_knob.append(sp)
            grid.addWidget(QLabel("左旋钮" if i == 0 else "右旋钮"), 2, i * 2 + (0 if i == 0 else 1))
            grid.addWidget(sp, 2, i * 2 + (1 if i == 0 else 2))
        b = btn("发送 AUX", 130)
        b.clicked.connect(self._cmd_aux)
        grid.addWidget(b, 3, 0, 1, 2)
        col2.addWidget(g)

        # 查询 / 其他
        g, grid = grid_group("查询 / 其他")
        self.cmb_query = QComboBox()
        for name, qid in rc.QUERY_IDS.items():
            self.cmb_query.addItem(f"{QUERY_LABELS.get(name, name)} ({qid})", qid)
        self.cmb_query.setFixedWidth(200)
        b = btn("查询", 90)
        b.clicked.connect(self._cmd_query)
        self.lbl_query = QLabel("-")
        self.lbl_query.setStyleSheet(f"color:{CYAN};")
        b1 = btn("重启 ESP", 110)
        b1.clicked.connect(lambda: self._cmd_reset(False))
        b2 = btn("回 HOME", 110)
        b2.clicked.connect(lambda: self._cmd_reset(True))
        self.edit_raw = QLineEdit()
        self.edit_raw.setPlaceholderText("原始帧，如 55 aa 07 06 ...")
        self.edit_raw.setFixedWidth(220)
        b3 = btn("发送 RAW", 100)
        b3.clicked.connect(self._cmd_raw)
        grid.addWidget(self.cmb_query, 0, 0)
        grid.addWidget(b, 0, 1)
        grid.addWidget(self.lbl_query, 0, 2, 1, 3)
        grid.addWidget(b1, 1, 0)
        grid.addWidget(b2, 1, 1)
        grid.addWidget(self.edit_raw, 2, 0, 1, 3)
        grid.addWidget(b3, 2, 3)
        col2.addWidget(g)

        lbox = QGroupBox("设备日志")
        lv = QVBoxLayout(lbox)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(1000)
        self.txt_log.setMinimumHeight(200)
        lv.addWidget(self.txt_log, 1)
        h = QHBoxLayout()
        b = btn("清空", 100)
        b.clicked.connect(self.txt_log.clear)
        h.addStretch(1)
        h.addWidget(b)
        lv.addLayout(h)
        col2.addWidget(lbox, 1)
        col1.addStretch(1)
        col2.addStretch(0)

        scroll.setWidget(body)
        v.addWidget(scroll, 1)
        return wrap

    # ---------------- 连接 ----------------
    def _refresh_ports(self):
        self.cmb_target.clear()
        kind = self.cmb_kind.currentData()
        if kind == "serial":
            for p in rc.list_ports():
                self.cmb_target.addItem(f"{p['device']}  {p['description']}",
                                        p["device"])
            auto = rc.auto_port()
            if auto:
                idx = self.cmb_target.findData(auto)
                if idx >= 0:
                    self.cmb_target.setCurrentIndex(idx)
        else:
            self.cmb_target.addItem("自动找 ESP_ 设备", None)
            self.cmb_target.setEnabled(False)
            return
        self.cmb_target.setEnabled(True)

    def _toggle_connect(self):
        if self.link.connected:
            self.link.close()
            self._set_conn_state(False, "未连接")
            self.btn_connect.setText("连接")
            self.btn_connect.setEnabled(True)
            return
        if self._connecting:
            return
        kind = self.cmb_kind.currentData()
        target = self.cmb_target.currentData()
        if kind == "serial" and not target:
            QMessageBox.warning(self, "提示", "没有找到串口")
            return
        self._connecting = True
        self.btn_connect.setEnabled(False)
        self._set_conn_state(False, "连接中…")
        self.link.connect_async(kind, target,
                                self.edit_ble.text().strip() or "ESP_")

    def _on_link_ready(self, ok, msg):
        self._connecting = False
        self.btn_connect.setEnabled(True)
        self._set_conn_state(ok, msg)
        self.btn_connect.setText("断开" if ok else "连接")

    def _set_conn_state(self, ok, msg):
        self.lbl_conn.setText(msg)
        self.lbl_conn.setStyleSheet(f"color:{GREEN if ok else RED};")

    def _poll_logs(self):
        text = self.link.poll_logs()
        if not text:
            return
        self.txt_log.appendPlainText(text)
        for line in text.splitlines():
            if line.startswith("QUERY "):
                self.lbl_query.setText(line)
                if "rtc_time=" in line:
                    self.tft.clock = line.split("=", 1)[1][-8:][:5]
                    self.tft.update()
                elif "boot_count=" in line:
                    try:
                        self.tft.boot_count = int(line.split("=", 1)[1])
                        self.tft.update()
                    except ValueError:
                        pass

    # ---------------- 命令 ----------------
    def _ensure_enter(self):
        if not self.link.control:
            self.link.send_frame(rc.build_frame(rc.MODE_ENTER))
            self.link.control = True

    def _cmd_enter(self):
        if not self._need_link():
            return
        self.link.send_frame(rc.build_frame(rc.MODE_ENTER))
        self.link.control = True
        self.txt_log.appendPlainText("→ ENTER 进入调试模式")

    def _cmd_exit(self):
        if not self._need_link():
            return
        self.link.send_frame(rc.build_frame(rc.MODE_EXIT))
        self.link.control = False
        self.txt_log.appendPlainText("→ EXIT 退出调试模式")

    def _cmd_goto(self, page):
        if not self._need_link():
            return
        self._ensure_enter()
        self.link.send_cmd(rc.MODE_GOTO, page, 0)
        self.tft.page = page
        self.tft.set_sel = 0
        self.tft.update()
        self.txt_log.appendPlainText(f"→ GOTO 页面 {page}")

    def _cmd_set(self):
        if not self._need_link():
            return
        self._ensure_enter()
        pid = self.cmb_param.currentData()
        val = self.spin_value.value()
        self.link.send_cmd(rc.MODE_SET, pid, val)
        self.txt_log.appendPlainText(f"→ SET 参数 {pid} = {val}")
        if pid == rc.PARAM_IDS.get("backlight"):
            self.tft.backlight = max(4, min(100, val))
            self.tft.update()

    def _cmd_reset(self, home):
        if not self._need_link():
            return
        self._ensure_enter()
        self.link.send_cmd(rc.MODE_RESET, 1 if home else 0, 0)
        self.txt_log.appendPlainText("→ RESET " + ("回 HOME" if home else "重启"))
        if home:
            self.tft.page = 0
            self.tft.home_sel = 0
            self.tft.update()

    def _cmd_query(self):
        if not self._need_link():
            return
        qid = self.cmb_query.currentData()
        self.link.send_frame(rc.build_frame(rc.MODE_QUERY, qid))
        self.lbl_query.setText("等待回复…")
        self.txt_log.appendPlainText(f"→ QUERY {qid}")

    def _cmd_raw(self):
        if not self._need_link():
            return
        try:
            data = bytes(int(x, 16) for x in self.edit_raw.text().split())
        except ValueError:
            QMessageBox.warning(self, "提示", "十六进制格式不对")
            return
        self.link.send_frame(data)
        self.txt_log.appendPlainText("→ RAW " + data.hex(" "))

    # ---- 按键 ----
    def _press_key(self, key):
        if not self._need_link():
            return
        self._ensure_enter()
        kb = rc.keys_to_byte([key])
        lx, ly, rx, ry = (s.value() for s in self.spin_joy)
        self.link.send_frame(rc.build_frame(rc.MODE_RUN, kb, lx, ly, rx, ry))
        self._pressed_key = (kb, lx, ly, rx, ry)
        self.tft.keys = kb
        self._key_sim(key)
        self.tft.update()
        QTimer.singleShot(150, self._release_key)

    def _release_key(self):
        if not self._pressed_key:
            return
        _, lx, ly, rx, ry = self._pressed_key
        self._pressed_key = None
        try:
            self.link.send_frame(rc.build_frame(rc.MODE_RUN, 0, lx, ly, rx, ry))
        except Exception:
            pass
        self.tft.keys = 0
        self.tft.update()

    def _key_sim(self, key):
        t = self.tft
        if t.page == 0:
            if key in ("r_up", "r_left"):
                t.home_sel = (t.home_sel - 1) % 6
            elif key in ("r_down", "r_right"):
                t.home_sel = (t.home_sel + 1) % 6
        elif t.page in (2, 3, 4, 6, 7, 8, 15, 21):
            if key in ("r_up", "r_left"):
                t.set_sel = max(0, t.set_sel - 1)
            elif key in ("r_down", "r_right"):
                t.set_sel = min(8, t.set_sel + 1)

    # ---- 摇杆 ----
    def _cmd_run(self):
        if not self._need_link():
            return
        self._ensure_enter()
        self._run_end = time.time() + self.spin_dur.value()
        self._run_timer.start()
        self.txt_log.appendPlainText(
            f"→ RUN {self.spin_dur.value()} 秒 joy={[s.value() for s in self.spin_joy]}")

    def _run_tick(self):
        if time.time() >= self._run_end:
            self._run_timer.stop()
            self._release_key()
            return
        lx, ly, rx, ry = (s.value() for s in self.spin_joy)
        try:
            self.link.send_frame(rc.build_frame(rc.MODE_RUN, 0, lx, ly, rx, ry))
        except Exception:
            self._run_timer.stop()

    def _run_stop(self):
        self._run_timer.stop()
        try:
            lx, ly, rx, ry = (s.value() for s in self.spin_joy)
            self.link.send_frame(rc.build_frame(rc.MODE_RUN, 0, lx, ly, rx, ry))
        except Exception:
            pass

    # ---- AUX ----
    def _cmd_aux(self):
        if not self._need_link():
            return
        self._ensure_enter()
        top = sum((1 << i) for i, cb in enumerate(self.chk_top) if cb.isChecked())
        lev = sum((1 << i) for i, cb in enumerate(self.chk_lever) if cb.isChecked())
        kl, kr = (s.value() for s in self.spin_knob)
        self.link.send_frame(rc.build_aux_frame(top, lev, kl, kr))
        self.tft.top = [cb.isChecked() for cb in self.chk_top]
        self.tft.lever = [cb.isChecked() for cb in self.chk_lever]
        self.tft.knob = [kl, kr]
        self.tft.update()
        self.txt_log.appendPlainText(f"→ AUX top=0x{top:X} lever=0x{lev:X} "
                                     f"knob={kl}/{kr}")

    def _sync_tft(self):
        self.tft.joy = [s.value() for s in self.spin_joy]
        self.tft.knob = [s.value() for s in self.spin_knob]
        self.tft.top = [cb.isChecked() for cb in self.chk_top]
        self.tft.lever = [cb.isChecked() for cb in self.chk_lever]
        self.tft.update()

    def _need_link(self):
        if not self.link.connected:
            QMessageBox.information(self, "提示", "请先连接遥控器")
            return False
        return True

    def closeEvent(self, e):
        self.link.close()
        super().closeEvent(e)


def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    win = MainWindow()
    win.showMaximized()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
