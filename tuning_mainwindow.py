#!/usr/bin/env python3
# ╔══════════════════════════════════════════════════════════════════════════╗
# ║  Phaco Tuning  —  v6                                                    ║
# ║  • Dual-channel sweep  : 0xA7 (CH2 Phaco current) + 0xE7 (CH3 Voltage) ║
# ║  • Raw register data   : every sample of every channel saved to TXT     ║
# ║  • UI                  : white-canvas plot, visible labels, info bar    ║
# ║  • FIX: CH2=orange/yellow, CH3=blue  (matches physical display)         ║
# ║  • FIX: X-axis range locked — no zoom-in after sweep completes          ║
# ║  • NEW: Hover magnifier — circular zoom lens overlay on mouse position  ║
# ║  • NEW: Impedance Tab  — Z = 0xE7 / 0xA7, live plot + metrics          ║
# ╚══════════════════════════════════════════════════════════════════════════╝

import os, sys, time, signal, threading, ctypes, ctypes.util
from datetime import datetime

from PyQt5.QtCore    import Qt, QObject, QTimer, pyqtSignal, pyqtSlot, QPoint
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QPushButton, QLabel, QVBoxLayout, QHBoxLayout,
    QLineEdit, QDialog, QGridLayout, QFrame, QStackedWidget, QButtonGroup
)
from PyQt5.QtGui import (
    QColor, QPainter, QPixmap, QPen, QFont, QBrush, QPainterPath
)

# ──────────────────────────────────────────────────────────────────────────────
# EXIT HANDLER
# ──────────────────────────────────────────────────────────────────────────────
def handle_exit(sig, frame):
    print("\n[INFO] Exit"); sys.exit(0)

signal.signal(signal.SIGINT,  handle_exit)
signal.signal(signal.SIGTERM, handle_exit)

os.system("fbset -fb /dev/fb0 -yoffset 0 2>/dev/null")
os.environ["QT_QPA_PLATFORM"]         = "linuxfb:fb=/dev/fb0:noblit:nographicsmodeswitch"
os.environ["QT_QPA_FB_DISABLE_INPUT"] = "0"
try:
    open("/sys/class/graphics/fb0/blank", "w").write("0")
except Exception:
    pass

# ──────────────────────────────────────────────────────────────────────────────
# CONSTANTS
# ──────────────────────────────────────────────────────────────────────────────
ADS7841_DEVICE = "/dev/spidev2.0"
LTC2604_DEVICE = "/dev/spidev2.1"

SPI_MODE  = 0
SPI_BITS  = 8
SPI_SPEED = 1_000_000

SPI_IOC_WR_MODE          = 0x40016b01
SPI_IOC_WR_BITS_PER_WORD = 0x40016b03
SPI_IOC_WR_MAX_SPEED_HZ  = 0x40046b04

ADC_FULLSCALE = 4095

CH_0xA7 = 0xA7
CH_0xE7 = 0xE7
CH_0x97 = 0x97
CH_0xD7 = 0xD7

XPAR_BASE       = 0x43C20000
MAP_SIZE        = 4096
MAP_MASK        = MAP_SIZE - 1

REG_PHACO_ONOFF = 0x00
REG_FS_COUNT    = 0x02
REG_PULSE_COUNT = 0x04
REG_PDM_MODE    = 0x06
REG_FREQ_COUNT  = 0x0C
REG_TUNE_REQ    = 0x0E

TUNE_REQUEST_MASK = 0x8000
PDM_CONTINUOUS    = 0x01
SAMPLES_PER_STEP  = 32

Y_TICKS = [0, 1000, 2000, 3000, 4000, 4095]


# ──────────────────────────────────────────────────────────────────────────────
# SPI STRUCT
# ──────────────────────────────────────────────────────────────────────────────
class SpiIocTransfer(ctypes.Structure):
    _fields_ = [
        ("tx_buf",           ctypes.c_uint64),
        ("rx_buf",           ctypes.c_uint64),
        ("len",              ctypes.c_uint32),
        ("speed_hz",         ctypes.c_uint32),
        ("delay_usecs",      ctypes.c_uint16),
        ("bits_per_word",    ctypes.c_uint8),
        ("cs_change",        ctypes.c_uint8),
        ("tx_nbits",         ctypes.c_uint8),
        ("rx_nbits",         ctypes.c_uint8),
        ("word_delay_usecs", ctypes.c_uint8),
        ("pad",              ctypes.c_uint8),
    ]

def _spi_msg(n):
    sz = ctypes.sizeof(SpiIocTransfer) * n
    return (0x40000000 | ((sz & 0x3FFF) << 16) | (0x6b << 8) | 0)

SPI_IOC_MESSAGE_1 = _spi_msg(1)


# ──────────────────────────────────────────────────────────────────────────────
# HARDWARE BRIDGE
# ──────────────────────────────────────────────────────────────────────────────
class HWBridge:

    def __init__(self):
        self.libc   = ctypes.CDLL(ctypes.util.find_library("c"), use_errno=True)
        self.fd_adc = self._open_spi(ADS7841_DEVICE)
        self.fd_dac = self._open_spi(LTC2604_DEVICE)
        self.memfd  = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        self._map_fpga()
        self.phaco_off()
        print("[INIT] Hardware ready.")

    def _open_spi(self, dev):
        try:
            fd = os.open(dev, os.O_RDWR)
            self.libc.ioctl(fd, SPI_IOC_WR_MODE,
                            ctypes.byref(ctypes.c_uint8(SPI_MODE)))
            self.libc.ioctl(fd, SPI_IOC_WR_BITS_PER_WORD,
                            ctypes.byref(ctypes.c_uint8(SPI_BITS)))
            self.libc.ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ,
                            ctypes.byref(ctypes.c_uint32(SPI_SPEED)))
            m = ctypes.c_uint8(0);  b = ctypes.c_uint8(0);  s = ctypes.c_uint32(0)
            self.libc.ioctl(fd, 0x40016b02, ctypes.byref(m))
            self.libc.ioctl(fd, 0x40016b04, ctypes.byref(b))
            self.libc.ioctl(fd, 0x40046b05, ctypes.byref(s))
            print(f"[SPI OK] {dev}  mode={m.value}  bits={b.value}  speed={s.value}")
            return fd
        except Exception as e:
            print(f"[SPI FAIL] {dev}: {e}")
            return -1

    def spi_read(self, cmd):
        tx = (ctypes.c_uint8 * 3)(cmd, 0x00, 0x00)
        rx = (ctypes.c_uint8 * 3)()
        tr = SpiIocTransfer()
        tr.tx_buf        = ctypes.cast(tx, ctypes.c_void_p).value
        tr.rx_buf        = ctypes.cast(rx, ctypes.c_void_p).value
        tr.len           = 3
        tr.speed_hz      = SPI_SPEED
        tr.bits_per_word = SPI_BITS
        tr.cs_change     = 0
        self.libc.ioctl(self.fd_adc, SPI_IOC_MESSAGE_1, ctypes.byref(tr))
        raw = (rx[1] << 8) | rx[2]
        return max(0, min(raw >> 3, ADC_FULLSCALE))

    def _map_fpga(self):
        page   = XPAR_BASE & ~MAP_MASK
        offset = XPAR_BASE &  MAP_MASK
        self.libc.mmap.restype = ctypes.c_void_p
        mapped = self.libc.mmap(None, MAP_SIZE, 3, 1, self.memfd, page)
        self.base = mapped + offset
        print("[FPGA] mmap OK")

    def write_reg(self, off, val):
        ptr = ctypes.cast(self.base + off, ctypes.POINTER(ctypes.c_uint16))
        ptr[0] = val & 0xFFFF

    def write_dac(self, val):
        os.write(self.fd_dac,
                 bytes([0x00, 0x30, (val >> 8) & 0xFF, val & 0xFF]))

    def phaco_power(self, percent):
        pct     = max(0, min(100, percent))
        dac_val = int(39321.0 + pct * 249.03)
        self.write_dac(min(dac_val, 64224))

    def emit_tune_start(self):
        self.write_reg(REG_TUNE_REQ, TUNE_REQUEST_MASK)

    def emit_tune_stop(self):
        self.write_reg(REG_TUNE_REQ, 0x0000)

    def freq_count(self, cnt):
        self.write_reg(REG_FREQ_COUNT, cnt)

    def phaco_off(self):
        self.write_reg(REG_PHACO_ONOFF, 0x0000)
        self.write_reg(REG_FREQ_COUNT,  0x0000)

    def sweep(self, min_freq_khz=38.0, max_freq_khz=46.0,
              progress_cb=None, stop_event=None):
        count_high = int(100000.0 / min_freq_khz)
        count_low  = int(100000.0 / max_freq_khz)
        print(f"[SWEEP] countHigh={count_high}  countLow={count_low}")

        self.write_reg(REG_FS_COUNT,    count_high)
        self.write_reg(REG_PULSE_COUNT, 500)
        self.write_reg(REG_PDM_MODE,    PDM_CONTINUOUS)
        self.write_reg(REG_PHACO_ONOFF, ((count_high << 1) & 0xFFFF) | 0x01)
        self.emit_tune_start()
        time.sleep(10_000e-6)

        os.makedirs("/home/sweep", exist_ok=True)
        ts       = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        log_path = f"/home/sweep/sweep_{ts}.txt"

        samples = []
        cnt     = count_high

        with open(log_path, "w") as log:
            log.write("Freq_kHz\tCH2_0xA7_avg\tCH3_0xE7_avg\tImpedance_Z\n")

            while cnt >= count_low:
                if stop_event and stop_event.is_set():
                    break

                self.freq_count(cnt)
                start = time.perf_counter()
                while (time.perf_counter() - start) < 300e-6:
                    pass

                sum_A7 = 0
                sum_E7 = 0

                for _ in range(SAMPLES_PER_STEP):
                    sum_A7 += self.spi_read(CH_0xA7)
                    sum_E7 += self.spi_read(CH_0xE7)

                avg_A7 = sum_A7 / SAMPLES_PER_STEP
                avg_E7 = sum_E7 / SAMPLES_PER_STEP

                # Impedance Z = Voltage / Current  (0xE7 / 0xA7)
                impedance = avg_E7 / avg_A7 if avg_A7 > 0 else 0.0

                freq_khz = 100_000.0 / cnt

                sample = {
                    'freq': freq_khz,
                    '0xA7': avg_A7,
                    '0xE7': avg_E7,
                    'Z':    impedance
                }
                samples.append(sample)

                log.write(f"{freq_khz:.4f}\t{avg_A7:.2f}\t{avg_E7:.2f}\t{impedance:.6f}\n")

                if progress_cb:
                    progress_cb(freq_khz, int(avg_A7), int(avg_E7))

                print(f"cnt={cnt:4d}  freq={freq_khz:.3f} kHz  "
                      f"0xA7={avg_A7:.1f}  0xE7={avg_E7:.1f}  Z={impedance:.4f}")

                cnt -= 2

        self.emit_tune_stop()
        self.phaco_off()

        print(f"[SWEEP] done — {len(samples)} steps — log: {log_path}")
        return samples, log_path

    def destroy(self):
        try:
            self.phaco_off()
        except Exception:
            pass


# ──────────────────────────────────────────────────────────────────────────────
# KEYPAD DIALOG
# ──────────────────────────────────────────────────────────────────────────────
class KeypadDialog(QDialog):

    STYLE = """
        QDialog {
            background: #1e1e2e;
            border: 2px solid #6a4a8a;
            border-radius: 10px;
        }
        QLabel#title {
            color: #ffffff;
            font-size: 18px;
            font-weight: bold;
        }
        QLabel#display {
            background: #0d0d1a;
            color: #ffdd00;
            border: 2px solid #8a6aaa;
            border-radius: 6px;
            font-size: 28px;
            font-weight: bold;
            padding: 8px 14px;
            min-height: 52px;
        }
        QPushButton {
            background: #4a3a6a;
            color: #ffffff;
            border: 1px solid #8a6aaa;
            border-radius: 8px;
            font-size: 22px;
            font-weight: bold;
            min-width: 82px;
            min-height: 68px;
        }
        QPushButton:pressed  { background: #7a5a9a; }
        QPushButton#btnOk  {
            background: #1a8a1a; border-color: #2acc2a;
            font-size: 18px; font-weight: bold; min-height: 58px;
        }
        QPushButton#btnOk:pressed  { background: #2aaa2a; }
        QPushButton#btnCan {
            background: #2255cc; border-color: #4488ff;
            font-size: 18px; font-weight: bold; min-height: 58px;
        }
        QPushButton#btnCan:pressed { background: #3366dd; }
        QPushButton#btnBack {
            background: #3355cc; border-color: #5577ee;
        }
    """

    def __init__(self, title="Enter value", parent=None):
        super().__init__(parent)
        self.setWindowTitle(title)
        self.setStyleSheet(self.STYLE)
        self.setWindowFlags(Qt.Dialog | Qt.FramelessWindowHint)
        self.setModal(True)
        self._buf = ""
        self._build(title)

    def _build(self, title):
        root = QVBoxLayout(self)
        root.setSpacing(12)
        root.setContentsMargins(24, 24, 24, 24)

        lbl = QLabel(title); lbl.setObjectName("title")
        lbl.setAlignment(Qt.AlignCenter)
        root.addWidget(lbl)

        self.display = QLabel("_"); self.display.setObjectName("display")
        self.display.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.display.setMinimumWidth(320)
        root.addWidget(self.display)

        grid = QGridLayout(); grid.setSpacing(10)
        for txt, r, c in [
            ("7",0,0),("8",0,1),("9",0,2),
            ("4",1,0),("5",1,1),("6",1,2),
            ("1",2,0),("2",2,1),("3",2,2),
            ("0",3,0),(".",3,1),
        ]:
            b = QPushButton(txt)
            b.clicked.connect(lambda _, t=txt: self._key(t))
            grid.addWidget(b, r, c)

        btn_back = QPushButton("⌫"); btn_back.setObjectName("btnBack")
        btn_back.clicked.connect(self._back)
        grid.addWidget(btn_back, 3, 2)
        root.addLayout(grid)

        row = QHBoxLayout(); row.setSpacing(12)
        btn_can = QPushButton("Cancel"); btn_can.setObjectName("btnCan")
        btn_can.clicked.connect(self.reject); row.addWidget(btn_can)
        btn_ok  = QPushButton("OK");     btn_ok.setObjectName("btnOk")
        btn_ok.clicked.connect(self._ok); row.addWidget(btn_ok)
        root.addLayout(row)

    def _key(self, ch):
        if ch == "." and "." in self._buf: return
        self._buf += ch; self.display.setText(self._buf)

    def _back(self):
        self._buf = self._buf[:-1]
        self.display.setText(self._buf or "_")

    def _ok(self):
        try:
            float(self._buf); self.accept()
        except ValueError:
            self.display.setText("invalid!")

    def getValue(self): return self._buf


# ──────────────────────────────────────────────────────────────────────────────
# PLOT WIDGET  (v5 — with hover magnifier lens)
# ──────────────────────────────────────────────────────────────────────────────
class PlotWidget(QWidget):
    """
    Dark-canvas dual-curve plot.

    COLOR MAP
    ---------
    CH2 (0xA7) Phaco current  →  orange-yellow  (#ffaa00)
    CH3 (0xE7) Voltage        →  blue            (#0088ff)
    Peak A7 marker            →  green dashed    (#00dd00)

    X-AXIS LOCK
    -----------
    Range is set once by set_x_range(); never auto-derived from data.

    HOVER MAGNIFIER
    ---------------
    A circular magnifier lens appears under the cursor whenever the
    mouse is inside the plot canvas.  Tunables (class attributes):

        MAG_RADIUS    (px)   radius of the lens circle        default 100
        MAG_ZOOM      (×)    unused directly; window controls zoom  3.5
        MAG_FREQ_HALF (kHz)  half-width of source data window  0.5
        MAG_ADC_HALF  (ADC)  half-height of source data window 400
    """

    COLOR_CH2  = "#ffaa00"
    COLOR_CH3  = "#0088ff"
    COLOR_PEAK = "#00dd00"

    # ── magnifier tunables — edit these to taste ──────────────────────────────
    MAG_RADIUS    = 100      # px   lens circle radius
    MAG_FREQ_HALF = 0.5      # kHz  half-width of zoomed window
    MAG_ADC_HALF  = 400      # ADC  half-height of zoomed window

    # canvas margins — MUST match _redraw()
    _ML, _MR, _MT, _MB = 72, 20, 40, 56

    def __init__(self):
        super().__init__()
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self.setAttribute(Qt.WA_NoSystemBackground)
        self.setMouseTracking(True)          # ← receive moves without click

        self._xs     = []
        self._ys_A7  = []
        self._ys_E7  = []
        self._x_min  = 38.0
        self._x_max  = 44.0
        self._peak_A7_freq = None
        self._buf    = None
        self._dirty  = True
        self._mouse_pos = None              # QPoint | None

    # ── public API ────────────────────────────────────────────────────────────
    def set_x_range(self, xmin, xmax):
        if xmin >= xmax: return
        self._x_min = xmin;  self._x_max = xmax
        self._dirty = True;  self.update()

    def set_data(self, xs, ys_A7, ys_E7, peak_A7_freq=None):
        self._xs           = list(xs)
        self._ys_A7        = list(ys_A7)
        self._ys_E7        = list(ys_E7)
        self._peak_A7_freq = peak_A7_freq
        self._dirty = True;  self.update()

    def clear(self):
        self._xs = [];  self._ys_A7 = [];  self._ys_E7 = []
        self._peak_A7_freq = None
        self._dirty = True;  self.update()

    def resizeEvent(self, e):
        self._dirty = True;  super().resizeEvent(e)

    # ── mouse events ──────────────────────────────────────────────────────────
    def mouseMoveEvent(self, e):
        ML, MR, MT, MB = self._ML, self._MR, self._MT, self._MB
        rx = ML;  ry = MT
        rw = max(self.width()  - ML - MR, 1)
        rh = max(self.height() - MT - MB, 1)
        pos = e.pos()
        if (rx <= pos.x() <= rx + rw) and (ry <= pos.y() <= ry + rh):
            self._mouse_pos = QPoint(pos)
        else:
            self._mouse_pos = None
        self.update()
        super().mouseMoveEvent(e)

    def leaveEvent(self, e):
        self._mouse_pos = None
        self.update()
        super().leaveEvent(e)

    # ── full graph render (cached to pixmap) ──────────────────────────────────
    def _redraw(self):
        W, H = self.width(), self.height()
        ML, MR, MT, MB = self._ML, self._MR, self._MT, self._MB

        self._buf = QPixmap(W, H)
        p = QPainter(self._buf)
        p.setRenderHint(QPainter.Antialiasing)

        # ── same teal background as impedance tab ─────────────────────────────
        BG = QColor("#0d1f1a")
        p.fillRect(0, 0, W, H, BG)

        rx, ry = ML, MT
        rw = max(W - ML - MR, 1)
        rh = max(H - MT - MB, 1)
        p.fillRect(rx, ry, rw, rh, BG)

        ymin, ymax = 0.0, float(ADC_FULLSCALE)
        xmin, xmax = self._x_min, self._x_max
        NUM_X = 9

        def yp(v):
            return ry + rh - int((v - ymin) / (ymax - ymin) * rh)

        def xp(v):
            if xmax == xmin: return rx
            return rx + int((v - xmin) / (xmax - xmin) * rw)

        # ── grid — teal tint matching impedance tab ───────────────────────────
        p.setPen(QPen(QColor(0, 255, 180, 40), 1))
        for yt in Y_TICKS:
            p.drawLine(rx, yp(yt), rx + rw, yp(yt))
        for i in range(NUM_X):
            gx = rx + int(i * rw / (NUM_X - 1))
            p.drawLine(gx, ry, gx, ry + rh)

        p.setPen(QPen(QColor(0, 255, 180, 80), 1))
        p.drawRect(rx, ry, rw, rh)

        f_tick  = QFont("Sans", 10)
        f_axis  = QFont("Sans", 10); f_axis.setBold(True)
        f_title = QFont("Sans", 12); f_title.setBold(True)
        f_leg   = QFont("Sans",  9)
        f_peak  = QFont("Sans",  9); f_peak.setBold(True)
        TEXT    = QColor("#ccffee")      # same soft teal-white as impedance tab

        # Y ticks
        p.setFont(f_tick); p.setPen(TEXT); fm = p.fontMetrics()
        for yt in Y_TICKS:
            lbl = str(yt)
            p.drawText(rx - fm.horizontalAdvance(lbl) - 5,
                       yp(yt) + fm.ascent() // 2, lbl)

        # X ticks
        p.setFont(f_tick); p.setPen(TEXT); fm = p.fontMetrics()
        x_lbl_y = ry + rh + fm.height() + 2
        for i in range(NUM_X):
            val = xmin + (xmax - xmin) * i / (NUM_X - 1)
            gx  = rx + int(i * rw / (NUM_X - 1))
            lbl = f"{val:.1f}"
            p.drawText(gx - fm.horizontalAdvance(lbl) // 2, x_lbl_y, lbl)

        # Y axis title
        p.setFont(f_axis); p.setPen(TEXT); p.save()
        p.translate(12, ry + rh // 2); p.rotate(-90)
        lbl_y = "ADC Counts"; fm = p.fontMetrics()
        p.drawText(-fm.width(lbl_y) // 2, fm.ascent() - 2, lbl_y)
        p.restore()

        # X axis title
        p.setFont(f_axis); p.setPen(TEXT); fm = p.fontMetrics()
        lbl_x = "Freq (kHz)"
        p.drawText(rx + rw // 2 - fm.width(lbl_x) // 2,
                   x_lbl_y + fm.height() + 1, lbl_x)

        # plot title — cyan-green accent matching impedance tab title
        p.setFont(f_title); p.setPen(QColor("#00ffcc")); fm = p.fontMetrics()
        lbl_t = "Frequency Sweep — CH2 (Current)  CH3 (Voltage)"
        p.drawText(rx + rw // 2 - fm.width(lbl_t) // 2, MT - 8, lbl_t)

        # legend (inside canvas top-right)
        p.setClipRect(rx, ry, rw, rh)
        p.setFont(f_leg); fm = p.fontMetrics()
        sw, gap = 24, 5
        lbl2 = "CH2  0xA7  Phaco (orange)"
        lbl3 = "CH3  0xE7  Voltage (blue)"
        lx2 = rx + rw - 260 - 10
        ly2 = ry + fm.height() + 8
        ly3 = ly2 + fm.height() + 4
        p.fillRect(lx2 - 6, ly2 - fm.height(), 260,
                   fm.height() * 2 + fm.height() + 6, QColor(0, 0, 0, 100))
        p.setPen(QPen(QColor(self.COLOR_CH2), 3))
        p.drawLine(lx2, ly2 - 4, lx2 + sw, ly2 - 4)
        p.setPen(TEXT); p.drawText(lx2 + sw + gap, ly2, lbl2)
        p.setPen(QPen(QColor(self.COLOR_CH3), 3))
        p.drawLine(lx2, ly3 - 4, lx2 + sw, ly3 - 4)
        p.setPen(TEXT); p.drawText(lx2 + sw + gap, ly3, lbl3)
        p.setClipping(False)

        # peak marker — red dashed matching impedance tab peak style
        if self._peak_A7_freq is not None:
            xpk = xp(self._peak_A7_freq)
            if rx < xpk < rx + rw:
                p.setClipRect(rx, ry, rw, rh)
                p.setPen(QPen(QColor(self.COLOR_PEAK), 2, Qt.DashLine))
                p.drawLine(xpk, ry, xpk, ry + rh)
                p.setClipping(False)
                p.setFont(f_peak); p.setPen(QColor(self.COLOR_PEAK))
                p.drawText(xpk + 4, ry + 18, "Peak")

        # filled areas under each curve (same as impedance fill effect)
        p.setClipRect(rx, ry, rw, rh)
        if len(self._xs) >= 2:
            # fill under CH3 (blue/voltage)
            path_e7 = QPainterPath()
            path_e7.moveTo(xp(self._xs[0]), ry + rh)
            for xi, yi in zip(self._xs, self._ys_E7):
                path_e7.lineTo(xp(xi), yp(yi))
            path_e7.lineTo(xp(self._xs[-1]), ry + rh)
            path_e7.closeSubpath()
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(QColor(0, 136, 255, 22)))
            p.drawPath(path_e7)

            # fill under CH2 (orange/current)
            path_a7 = QPainterPath()
            path_a7.moveTo(xp(self._xs[0]), ry + rh)
            for xi, yi in zip(self._xs, self._ys_A7):
                path_a7.lineTo(xp(xi), yp(yi))
            path_a7.lineTo(xp(self._xs[-1]), ry + rh)
            path_a7.closeSubpath()
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(QColor(255, 170, 0, 22)))
            p.drawPath(path_a7)

        p.setClipping(False)

        # curves
        p.setClipRect(rx, ry, rw, rh)

        def draw_curve(xs, ys, color, width=2.5):
            if len(xs) < 2: return
            pen = QPen(QColor(color), width)
            pen.setCapStyle(Qt.RoundCap)
            pen.setJoinStyle(Qt.RoundJoin)
            p.setPen(pen)
            for i in range(len(xs) - 1):
                p.drawLine(xp(xs[i]), yp(ys[i]), xp(xs[i+1]), yp(ys[i+1]))

        draw_curve(self._xs, self._ys_E7, self.COLOR_CH3, 2.5)
        draw_curve(self._xs, self._ys_A7, self.COLOR_CH2, 2.5)
        p.setClipping(False)
        p.end()
        self._dirty = False

    # ── magnifier lens (drawn live on top of cached pixmap) ───────────────────
    def _draw_magnifier(self, painter):
        """
        Circular zoom-lens overlay centred near the mouse cursor.

        Steps
        -----
        1. Convert pixel position → data (freq, adc).
        2. Define a small source window ± MAG_FREQ_HALF / MAG_ADC_HALF.
        3. Re-render both curves into a fresh QPixmap sized 2R × 2R.
        4. Clip to circle, draw with glass-border effect.
        5. Crosshair at exact cursor position inside lens.
        6. Readout tag (freq + nearest ADC values) below the lens.
        7. Dotted connector from lens to cursor.
        """
        if self._mouse_pos is None or len(self._xs) < 2:
            return

        ML, MR, MT, MB = self._ML, self._MR, self._MT, self._MB
        W, H = self.width(), self.height()
        rx = ML;  ry = MT
        rw = max(W - ML - MR, 1)
        rh = max(H - MT - MB, 1)

        mx, my = self._mouse_pos.x(), self._mouse_pos.y()

        xmin, xmax = self._x_min, self._x_max
        ymin, ymax = 0.0, float(ADC_FULLSCALE)

        # ── 1. pixel → data ───────────────────────────────────────────────────
        freq_c = xmin + (mx - rx) / rw * (xmax - xmin)
        adc_c  = ymax - (my - ry) / rh * (ymax - ymin)
        adc_c  = max(ymin, min(ymax, adc_c))

        # ── 2. source window ──────────────────────────────────────────────────
        sx0 = max(xmin, freq_c - self.MAG_FREQ_HALF)
        sx1 = min(xmax, freq_c + self.MAG_FREQ_HALF)
        sy0 = max(ymin, adc_c  - self.MAG_ADC_HALF)
        sy1 = min(ymax, adc_c  + self.MAG_ADC_HALF)
        if sx1 <= sx0 or sy1 <= sy0:
            return

        # ── 3. render into lens pixmap ────────────────────────────────────────
        R = self.MAG_RADIUS
        D = R * 2
        mp = QPixmap(D, D)
        mp.fill(QColor("#120820"))

        pp = QPainter(mp)
        pp.setRenderHint(QPainter.Antialiasing)

        PAD = 8                          # inner padding inside lens pixmap
        lw  = D - 2 * PAD
        lh  = D - 2 * PAD

        def lxp(v):
            if sx1 == sx0: return PAD
            return PAD + int((v - sx0) / (sx1 - sx0) * lw)

        def lyp(v):
            if sy1 == sy0: return PAD
            return PAD + lh - int((v - sy0) / (sy1 - sy0) * lh)

        # subtle inner grid — teal tint
        pp.setPen(QPen(QColor(0, 255, 180, 20), 1))
        for gi in range(5):
            gx = PAD + int(gi * lw / 4)
            gy = PAD + int(gi * lh / 4)
            pp.drawLine(gx, PAD, gx, PAD + lh)
            pp.drawLine(PAD, gy, PAD + lw, gy)

        # curves inside lens
        def draw_mag_curve(xs, ys, color, width=2.5):
            if len(xs) < 2: return
            pen = QPen(QColor(color), width)
            pen.setCapStyle(Qt.RoundCap)
            pen.setJoinStyle(Qt.RoundJoin)
            pp.setPen(pen)
            for i in range(len(xs) - 1):
                x0, y0 = xs[i], ys[i]
                x1, y1 = xs[i+1], ys[i+1]
                if x1 < sx0 or x0 > sx1:
                    continue
                pp.drawLine(lxp(x0), lyp(y0), lxp(x1), lyp(y1))

        draw_mag_curve(self._xs, self._ys_E7, self.COLOR_CH3, 2.5)
        draw_mag_curve(self._xs, self._ys_A7, self.COLOR_CH2, 2.5)

        # crosshair at cursor data position
        cx = lxp(freq_c);  cy = lyp(adc_c)
        pp.setPen(QPen(QColor(255, 255, 255, 140), 1, Qt.DashLine))
        pp.drawLine(PAD, cy, PAD + lw, cy)
        pp.drawLine(cx, PAD, cx, PAD + lh)
        pp.setPen(Qt.NoPen)
        pp.setBrush(QBrush(QColor("#ffffff")))
        pp.drawEllipse(cx - 3, cy - 3, 6, 6)
        pp.end()

        # ── 4. place lens — offset to top-right of cursor ─────────────────────
        OFFSET = R + 14
        lx = mx + OFFSET
        ly = my - OFFSET - D
        if lx + D > W - 6:   lx = mx - OFFSET - D
        if ly < 4:            ly = my + OFFSET
        if ly + D > H - 4:    ly = H - D - 4

        painter.save()
        painter.setRenderHint(QPainter.Antialiasing)
        painter.translate(lx, ly)

        # circular clip
        clip = QPainterPath()
        clip.addEllipse(0, 0, D, D)
        painter.setClipPath(clip)
        painter.drawPixmap(0, 0, mp)
        painter.setClipping(False)

        # ── 5. glass border rings — teal style matching impedance tab ─────────
        painter.setPen(QPen(QColor(5, 20, 10, 230), 5))
        painter.setBrush(Qt.NoBrush)
        painter.drawEllipse(2, 2, D - 4, D - 4)
        # teal accent ring
        painter.setPen(QPen(QColor(0, 180, 130, 160), 2))
        painter.drawEllipse(4, 4, D - 8, D - 8)
        # bright teal inner highlight
        painter.setPen(QPen(QColor(100, 255, 200, 80), 1))
        painter.drawEllipse(6, 6, D - 12, D - 12)
        # outermost thin teal border
        painter.setPen(QPen(QColor(0, 200, 150, 200), 1))
        painter.drawEllipse(0, 0, D, D)

        painter.restore()

        # ── 6. readout tag below (or above) the lens ──────────────────────────
        # nearest data point
        n_A7 = n_E7 = None
        if self._xs:
            dists = [abs(x - freq_c) for x in self._xs]
            idx   = dists.index(min(dists))
            n_A7  = int(self._ys_A7[idx]) if self._ys_A7 else None
            n_E7  = int(self._ys_E7[idx]) if self._ys_E7 else None

        f_tag = QFont("Monospace", 9); f_tag.setBold(True)
        painter.setFont(f_tag)
        fm = painter.fontMetrics()

        line1 = f"  {freq_c:.3f} kHz  "
        line2 = (f"  A7:{n_A7}  E7:{n_E7}  "
                 if n_A7 is not None else "  -- no data --  ")
        tw = max(fm.horizontalAdvance(line1), fm.horizontalAdvance(line2))
        th = fm.height()

        tag_x = lx + R - tw // 2
        tag_y = ly + D + 8
        # flip above lens if tag would fall off bottom
        if tag_y + th * 2 + 8 > H - 4:
            tag_y = ly - th * 2 - 8

        tag_x = max(2, min(tag_x, W - tw - 6))

        # tag background + border — teal style
        painter.setBrush(QBrush(QColor(0, 20, 12, 215)))
        painter.setPen(QPen(QColor(0, 150, 110, 180), 1))
        painter.drawRoundedRect(tag_x - 4, tag_y - th,
                                tw + 8, th * 2 + 8, 6, 6)
        painter.setPen(QColor("#88ffdd"))
        painter.drawText(tag_x, tag_y, line1)
        painter.setPen(QColor("#ffaa44"))   # orange for A7 readout line
        painter.drawText(tag_x, tag_y + th + 2, line2)

        # ── 7. dotted connector from lens edge to cursor ───────────────────────
        painter.setPen(QPen(QColor(0, 200, 140, 90), 1, Qt.DotLine))
        # connect from nearest lens edge towards cursor
        dx = mx - (lx + R);  dy = my - (ly + R)
        dist = (dx*dx + dy*dy) ** 0.5
        if dist > 1:
            edge_x = int(lx + R + dx / dist * R)
            edge_y = int(ly + R + dy / dist * R)
            painter.drawLine(edge_x, edge_y, mx, my)

    def paintEvent(self, e):
        if self._buf is None or self._dirty:
            self._redraw()
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.drawPixmap(0, 0, self._buf)
        self._draw_magnifier(p)   # always live; never cached
        p.end()


# ──────────────────────────────────────────────────────────────────────────────
# IMPEDANCE PLOT WIDGET  (NEW — v6)
# ──────────────────────────────────────────────────────────────────────────────
class ImpedancePlotWidget(QWidget):
    """
    Plots Z = 0xE7 (Voltage) / 0xA7 (Current) vs frequency.

    COLOR MAP
    ---------
    Impedance curve   →  cyan-green  (#00ffcc)
    Peak Z marker     →  red dashed  (#ff3333)

    Features
    --------
    • Dynamic Y-axis that auto-scales to the data range
    • Peak Z frequency + value annotated on graph
    • Hover magnifier (same design as PlotWidget)
    • Info readout: frequency at cursor + nearest Z value
    """

    COLOR_Z    = "#00ffcc"
    COLOR_PEAK = "#ff3333"
    COLOR_FILL = "#003322"   # semi-transparent fill under curve

    MAG_RADIUS    = 100
    MAG_FREQ_HALF = 0.5
    MAG_Z_HALF    = 0.05     # half-height of zoomed window in Z units

    _ML, _MR, _MT, _MB = 84, 20, 40, 56

    def __init__(self):
        super().__init__()
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self.setAttribute(Qt.WA_NoSystemBackground)
        self.setMouseTracking(True)

        self._xs      = []    # freq kHz
        self._ys_Z    = []    # impedance = E7/A7
        self._x_min   = 38.0
        self._x_max   = 46.0
        self._peak_Z_freq = None
        self._peak_Z_val  = None
        self._buf     = None
        self._dirty   = True
        self._mouse_pos = None

    # ── public API ────────────────────────────────────────────────────────────
    def set_x_range(self, xmin, xmax):
        if xmin >= xmax: return
        self._x_min = xmin;  self._x_max = xmax
        self._dirty = True;  self.update()

    def set_data(self, xs, ys_A7, ys_E7):
        """Compute Z = E7 / A7 for each sample, skip where A7 == 0."""
        self._xs   = []
        self._ys_Z = []
        for f, a7, e7 in zip(xs, ys_A7, ys_E7):
            if a7 > 0:
                self._xs.append(f)
                self._ys_Z.append(e7 / a7)

        if self._ys_Z:
            peak_idx          = self._ys_Z.index(max(self._ys_Z))
            self._peak_Z_freq = self._xs[peak_idx]
            self._peak_Z_val  = self._ys_Z[peak_idx]
        else:
            self._peak_Z_freq = None
            self._peak_Z_val  = None

        self._dirty = True;  self.update()

    def clear(self):
        self._xs = [];  self._ys_Z = []
        self._peak_Z_freq = None;  self._peak_Z_val = None
        self._dirty = True;  self.update()

    def resizeEvent(self, e):
        self._dirty = True;  super().resizeEvent(e)

    # ── mouse events ──────────────────────────────────────────────────────────
    def mouseMoveEvent(self, e):
        ML, MR, MT, MB = self._ML, self._MR, self._MT, self._MB
        rx = ML;  ry = MT
        rw = max(self.width()  - ML - MR, 1)
        rh = max(self.height() - MT - MB, 1)
        pos = e.pos()
        if (rx <= pos.x() <= rx + rw) and (ry <= pos.y() <= ry + rh):
            self._mouse_pos = QPoint(pos)
        else:
            self._mouse_pos = None
        self.update()
        super().mouseMoveEvent(e)

    def leaveEvent(self, e):
        self._mouse_pos = None
        self.update()
        super().leaveEvent(e)

    # ── Y axis auto-scale ─────────────────────────────────────────────────────
    def _y_range(self):
        if not self._ys_Z:
            return 0.0, 5.0
        lo = min(self._ys_Z)
        hi = max(self._ys_Z)
        pad = max((hi - lo) * 0.12, 0.1)
        return max(0.0, lo - pad), hi + pad

    def _y_ticks(self, ymin, ymax):
        span = ymax - ymin
        if span <= 0:
            return [ymin, ymax]
        raw_step = span / 6
        magnitude = 10 ** int(f"{raw_step:.0e}".split("e")[1])
        nice = [0.1, 0.2, 0.25, 0.5, 1, 2, 2.5, 5, 10]
        step = magnitude
        for n in nice:
            if n * magnitude >= raw_step:
                step = n * magnitude
                break
        import math
        start = math.floor(ymin / step) * step
        ticks = []
        v = start
        while v <= ymax + 1e-9:
            if v >= ymin - 1e-9:
                ticks.append(round(v, 6))
            v += step
        return ticks

    # ── full graph render ─────────────────────────────────────────────────────
    def _redraw(self):
        W, H = self.width(), self.height()
        ML, MR, MT, MB = self._ML, self._MR, self._MT, self._MB

        self._buf = QPixmap(W, H)
        p = QPainter(self._buf)
        p.setRenderHint(QPainter.Antialiasing)

        BG = QColor("#0d1f1a")       # dark teal background for impedance tab
        p.fillRect(0, 0, W, H, BG)

        rx, ry = ML, MT
        rw = max(W - ML - MR, 1)
        rh = max(H - MT - MB, 1)
        p.fillRect(rx, ry, rw, rh, BG)

        ymin, ymax = self._y_range()
        xmin, xmax = self._x_min, self._x_max
        NUM_X = 9

        def yp(v):
            if ymax == ymin: return ry + rh // 2
            return ry + rh - int((v - ymin) / (ymax - ymin) * rh)

        def xp(v):
            if xmax == xmin: return rx
            return rx + int((v - xmin) / (xmax - xmin) * rw)

        y_ticks = self._y_ticks(ymin, ymax)

        # grid
        p.setPen(QPen(QColor(0, 255, 180, 40), 1))
        for yt in y_ticks:
            p.drawLine(rx, yp(yt), rx + rw, yp(yt))
        for i in range(NUM_X):
            gx = rx + int(i * rw / (NUM_X - 1))
            p.drawLine(gx, ry, gx, ry + rh)

        p.setPen(QPen(QColor(0, 255, 180, 80), 1))
        p.drawRect(rx, ry, rw, rh)

        f_tick  = QFont("Sans", 10)
        f_axis  = QFont("Sans", 10); f_axis.setBold(True)
        f_title = QFont("Sans", 12); f_title.setBold(True)
        f_leg   = QFont("Sans",  9)
        f_peak  = QFont("Sans",  9); f_peak.setBold(True)
        TEXT    = QColor("#ccffee")

        # Y ticks
        p.setFont(f_tick); p.setPen(TEXT); fm = p.fontMetrics()
        for yt in y_ticks:
            lbl = f"{yt:.3f}"
            p.drawText(rx - fm.horizontalAdvance(lbl) - 5,
                       yp(yt) + fm.ascent() // 2, lbl)

        # X ticks
        p.setFont(f_tick); p.setPen(TEXT); fm = p.fontMetrics()
        x_lbl_y = ry + rh + fm.height() + 2
        for i in range(NUM_X):
            val = xmin + (xmax - xmin) * i / (NUM_X - 1)
            gx  = rx + int(i * rw / (NUM_X - 1))
            lbl = f"{val:.1f}"
            p.drawText(gx - fm.horizontalAdvance(lbl) // 2, x_lbl_y, lbl)

        # Y axis title
        p.setFont(f_axis); p.setPen(TEXT); p.save()
        p.translate(12, ry + rh // 2); p.rotate(-90)
        lbl_y = "Impedance Z  (V/I  ratio)"
        fm = p.fontMetrics()
        p.drawText(-fm.width(lbl_y) // 2, fm.ascent() - 2, lbl_y)
        p.restore()

        # X axis title
        p.setFont(f_axis); p.setPen(TEXT); fm = p.fontMetrics()
        lbl_x = "Freq (kHz)"
        p.drawText(rx + rw // 2 - fm.width(lbl_x) // 2,
                   x_lbl_y + fm.height() + 1, lbl_x)

        # plot title
        p.setFont(f_title); p.setPen(QColor("#00ffcc")); fm = p.fontMetrics()
        lbl_t = "Impedance  Z = 0xE7 (Voltage) / 0xA7 (Current)"
        p.drawText(rx + rw // 2 - fm.width(lbl_t) // 2, MT - 8, lbl_t)

        # legend
        p.setClipRect(rx, ry, rw, rh)
        p.setFont(f_leg); fm = p.fontMetrics()
        sw, gap = 24, 5
        lbl_z = "Impedance Z  (cyan-green)"
        lx2   = rx + rw - 240 - 10
        ly2   = ry + fm.height() + 8
        p.fillRect(lx2 - 6, ly2 - fm.height(), 240,
                   fm.height() + fm.height() + 4, QColor(0, 0, 0, 100))
        p.setPen(QPen(QColor(self.COLOR_Z), 3))
        p.drawLine(lx2, ly2 - 4, lx2 + sw, ly2 - 4)
        p.setPen(TEXT); p.drawText(lx2 + sw + gap, ly2, lbl_z)
        p.setClipping(False)

        # peak marker
        if self._peak_Z_freq is not None and self._peak_Z_val is not None:
            xpk = xp(self._peak_Z_freq)
            if rx < xpk < rx + rw:
                p.setClipRect(rx, ry, rw, rh)
                p.setPen(QPen(QColor(self.COLOR_PEAK), 2, Qt.DashLine))
                p.drawLine(xpk, ry, xpk, ry + rh)
                p.setClipping(False)
                p.setFont(f_peak); p.setPen(QColor(self.COLOR_PEAK))
                p.drawText(xpk + 4, ry + 18,
                           f"Peak  {self._peak_Z_freq:.2f} kHz")
                p.drawText(xpk + 4, ry + 34,
                           f"Z = {self._peak_Z_val:.4f}")

        # filled area under curve
        if len(self._xs) >= 2:
            p.setClipRect(rx, ry, rw, rh)
            path = QPainterPath()
            path.moveTo(xp(self._xs[0]), ry + rh)
            for xi, zi in zip(self._xs, self._ys_Z):
                path.lineTo(xp(xi), yp(zi))
            path.lineTo(xp(self._xs[-1]), ry + rh)
            path.closeSubpath()
            fill_color = QColor(0, 255, 180, 30)
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(fill_color))
            p.drawPath(path)
            p.setClipping(False)

        # main Z curve
        p.setClipRect(rx, ry, rw, rh)
        if len(self._xs) >= 2:
            pen = QPen(QColor(self.COLOR_Z), 2.5)
            pen.setCapStyle(Qt.RoundCap)
            pen.setJoinStyle(Qt.RoundJoin)
            p.setPen(pen)
            for i in range(len(self._xs) - 1):
                p.drawLine(xp(self._xs[i]),   yp(self._ys_Z[i]),
                           xp(self._xs[i+1]), yp(self._ys_Z[i+1]))
        p.setClipping(False)
        p.end()
        self._dirty = False

    # ── magnifier lens for impedance tab ─────────────────────────────────────
    def _draw_magnifier(self, painter):
        if self._mouse_pos is None or len(self._xs) < 2:
            return

        ML, MR, MT, MB = self._ML, self._MR, self._MT, self._MB
        W, H = self.width(), self.height()
        rx = ML;  ry = MT
        rw = max(W - ML - MR, 1)
        rh = max(H - MT - MB, 1)

        mx, my = self._mouse_pos.x(), self._mouse_pos.y()

        xmin, xmax  = self._x_min, self._x_max
        ymin, ymax  = self._y_range()

        freq_c = xmin + (mx - rx) / rw * (xmax - xmin)
        z_c    = ymax - (my - ry) / rh * (ymax - ymin)
        z_c    = max(ymin, min(ymax, z_c))

        sx0 = max(xmin, freq_c - self.MAG_FREQ_HALF)
        sx1 = min(xmax, freq_c + self.MAG_FREQ_HALF)
        sy0 = max(ymin, z_c    - self.MAG_Z_HALF)
        sy1 = min(ymax, z_c    + self.MAG_Z_HALF)
        if sx1 <= sx0 or sy1 <= sy0:
            return

        R = self.MAG_RADIUS
        D = R * 2
        mp = QPixmap(D, D)
        mp.fill(QColor("#001a10"))

        pp = QPainter(mp)
        pp.setRenderHint(QPainter.Antialiasing)

        PAD = 8
        lw  = D - 2 * PAD
        lh  = D - 2 * PAD

        def lxp(v):
            if sx1 == sx0: return PAD
            return PAD + int((v - sx0) / (sx1 - sx0) * lw)

        def lyp(v):
            if sy1 == sy0: return PAD
            return PAD + lh - int((v - sy0) / (sy1 - sy0) * lh)

        pp.setPen(QPen(QColor(0, 255, 180, 20), 1))
        for gi in range(5):
            gx = PAD + int(gi * lw / 4)
            gy = PAD + int(gi * lh / 4)
            pp.drawLine(gx, PAD, gx, PAD + lh)
            pp.drawLine(PAD, gy, PAD + lw, gy)

        # Z curve in lens
        if len(self._xs) >= 2:
            pen = QPen(QColor(self.COLOR_Z), 2.5)
            pen.setCapStyle(Qt.RoundCap)
            pen.setJoinStyle(Qt.RoundJoin)
            pp.setPen(pen)
            for i in range(len(self._xs) - 1):
                x0, y0 = self._xs[i], self._ys_Z[i]
                x1, y1 = self._xs[i+1], self._ys_Z[i+1]
                if x1 < sx0 or x0 > sx1:
                    continue
                pp.drawLine(lxp(x0), lyp(y0), lxp(x1), lyp(y1))

        cx = lxp(freq_c);  cy = lyp(z_c)
        pp.setPen(QPen(QColor(255, 255, 255, 140), 1, Qt.DashLine))
        pp.drawLine(PAD, cy, PAD + lw, cy)
        pp.drawLine(cx, PAD, cx, PAD + lh)
        pp.setPen(Qt.NoPen)
        pp.setBrush(QBrush(QColor("#ffffff")))
        pp.drawEllipse(cx - 3, cy - 3, 6, 6)
        pp.end()

        OFFSET = R + 14
        lx = mx + OFFSET
        ly = my - OFFSET - D
        if lx + D > W - 6:   lx = mx - OFFSET - D
        if ly < 4:            ly = my + OFFSET
        if ly + D > H - 4:    ly = H - D - 4

        painter.save()
        painter.setRenderHint(QPainter.Antialiasing)
        painter.translate(lx, ly)

        clip = QPainterPath()
        clip.addEllipse(0, 0, D, D)
        painter.setClipPath(clip)
        painter.drawPixmap(0, 0, mp)
        painter.setClipping(False)

        painter.setPen(QPen(QColor(5, 20, 10, 230), 5))
        painter.setBrush(Qt.NoBrush)
        painter.drawEllipse(2, 2, D - 4, D - 4)
        painter.setPen(QPen(QColor(0, 180, 130, 160), 2))
        painter.drawEllipse(4, 4, D - 8, D - 8)
        painter.setPen(QPen(QColor(100, 255, 200, 80), 1))
        painter.drawEllipse(6, 6, D - 12, D - 12)
        painter.setPen(QPen(QColor(0, 200, 150, 200), 1))
        painter.drawEllipse(0, 0, D, D)
        painter.restore()

        # readout tag
        n_Z = None
        if self._xs:
            dists = [abs(x - freq_c) for x in self._xs]
            idx   = dists.index(min(dists))
            n_Z   = self._ys_Z[idx] if self._ys_Z else None

        f_tag = QFont("Monospace", 9); f_tag.setBold(True)
        painter.setFont(f_tag)
        fm = painter.fontMetrics()

        line1 = f"  {freq_c:.3f} kHz  "
        line2 = (f"  Z = {n_Z:.5f}  " if n_Z is not None else "  -- no data --  ")
        tw = max(fm.horizontalAdvance(line1), fm.horizontalAdvance(line2))
        th = fm.height()

        tag_x = lx + R - tw // 2
        tag_y = ly + D + 8
        if tag_y + th * 2 + 8 > H - 4:
            tag_y = ly - th * 2 - 8
        tag_x = max(2, min(tag_x, W - tw - 6))

        painter.setBrush(QBrush(QColor(0, 20, 12, 215)))
        painter.setPen(QPen(QColor(0, 150, 110, 180), 1))
        painter.drawRoundedRect(tag_x - 4, tag_y - th,
                                tw + 8, th * 2 + 8, 6, 6)
        painter.setPen(QColor("#88ffdd"))
        painter.drawText(tag_x, tag_y, line1)
        painter.setPen(QColor("#00ffcc"))
        painter.drawText(tag_x, tag_y + th + 2, line2)

        painter.setPen(QPen(QColor(0, 200, 140, 90), 1, Qt.DotLine))
        dx = mx - (lx + R);  dy = my - (ly + R)
        dist = (dx*dx + dy*dy) ** 0.5
        if dist > 1:
            edge_x = int(lx + R + dx / dist * R)
            edge_y = int(ly + R + dy / dist * R)
            painter.drawLine(edge_x, edge_y, mx, my)

    def paintEvent(self, e):
        if self._buf is None or self._dirty:
            self._redraw()
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.drawPixmap(0, 0, self._buf)
        self._draw_magnifier(p)
        p.end()


# ──────────────────────────────────────────────────────────────────────────────
# IMPEDANCE METRICS PANEL  (NEW — v6)
# ──────────────────────────────────────────────────────────────────────────────
class ImpedanceMetricsPanel(QWidget):
    """
    Compact 2-row metrics panel shown below the impedance plot.
    Uses a grid layout so it stays narrow enough to fit any screen height
    without pushing content off-screen.

    Row 0: Peak Z | @ Freq | Avg Z | Z Range
    Row 1: Z@Fmin | Z@Fmax | Current@Peak | Voltage@Peak
    """

    PANEL_SS = """
        QWidget#imp_metrics {
            background: #091510;
            border-top: 1px solid #005533;
        }
        QLabel#imp_hdr {
            color: #00ffcc;
            font-size: 12px;
            font-weight: bold;
            padding: 0px 6px;
        }
        QLabel#imp_key {
            color: #88bbaa;
            font-size: 11px;
            padding-left: 6px;
        }
        QLabel#imp_val {
            color: #ffffff;
            font-size: 11px;
            font-weight: bold;
            padding-right: 8px;
        }
        QLabel#imp_val_peak {
            color: #00ffcc;
            font-size: 12px;
            font-weight: bold;
            padding-right: 8px;
        }
        QLabel#imp_val_warn {
            color: #ffaa00;
            font-size: 11px;
            font-weight: bold;
            padding-right: 8px;
        }
    """

    def __init__(self):
        super().__init__()
        self.setObjectName("imp_metrics")
        self.setStyleSheet(self.PANEL_SS)
        # No setFixedHeight — let the layout size it naturally (2 rows ≈ 48 px)
        self._build()

    def _build(self):
        outer = QHBoxLayout(self)
        outer.setContentsMargins(8, 3, 8, 3)
        outer.setSpacing(0)

        hdr = QLabel("⚡ Z"); hdr.setObjectName("imp_hdr")
        outer.addWidget(hdr)

        sep = QFrame(); sep.setFrameShape(QFrame.VLine)
        sep.setStyleSheet("color:#003322; margin:2px 6px;")
        outer.addWidget(sep)

        # Grid: 2 rows × 8 columns  (key, val) × 4 pairs per row
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(4)
        grid.setVerticalSpacing(1)

        self._pairs = {}

        # (field_id, label_text, obj_name, grid_row, grid_col_key)
        layout = [
            ("peak_z",   "Peak Z",       "imp_val_peak", 0, 0),
            ("peak_f",   "@ Freq",       "imp_val_peak", 0, 2),
            ("z_avg",    "Avg Z",        "imp_val",      0, 4),
            ("z_range",  "Z Range",      "imp_val",      0, 6),
            ("z_lo",     "Z @ F-min",    "imp_val",      1, 0),
            ("z_hi",     "Z @ F-max",    "imp_val",      1, 2),
            ("cur_peak", "I @ Peak",     "imp_val_warn", 1, 4),
            ("vol_peak", "V @ Peak",     "imp_val_warn", 1, 6),
        ]

        for fid, key, obj, row, col in layout:
            k = QLabel(key + ":"); k.setObjectName("imp_key")
            v = QLabel("--");      v.setObjectName(obj)
            grid.addWidget(k, row, col)
            grid.addWidget(v, row, col + 1)
            self._pairs[fid] = v

        outer.addLayout(grid)
        outer.addStretch()

    def update_metrics(self, xs, ys_A7, ys_E7):
        """Recompute all metrics from raw channel data."""
        if not xs or not ys_A7 or not ys_E7:
            for v in self._pairs.values():
                v.setText("--")
            return

        zs = [e7 / a7 if a7 > 0 else 0.0 for a7, e7 in zip(ys_A7, ys_E7)]

        if not zs:
            return

        peak_idx  = zs.index(max(zs))
        peak_z    = zs[peak_idx]
        peak_f    = xs[peak_idx]
        peak_a7   = ys_A7[peak_idx]
        peak_e7   = ys_E7[peak_idx]
        z_avg     = sum(zs) / len(zs)
        z_range   = max(zs) - min(zs)

        sorted_pairs = sorted(zip(xs, zs), key=lambda t: t[0])
        z_lo_f, z_lo = sorted_pairs[0]
        z_hi_f, z_hi = sorted_pairs[-1]

        self._pairs["peak_z"].setText(f"{peak_z:.5f}")
        self._pairs["peak_f"].setText(f"{peak_f:.2f} kHz")
        self._pairs["z_lo"].setText(f"{z_lo:.4f} ({z_lo_f:.1f}k)")
        self._pairs["z_hi"].setText(f"{z_hi:.4f} ({z_hi_f:.1f}k)")
        self._pairs["z_avg"].setText(f"{z_avg:.5f}")
        self._pairs["z_range"].setText(f"{z_range:.5f}")
        self._pairs["cur_peak"].setText(f"{int(peak_a7)} cts")
        self._pairs["vol_peak"].setText(f"{int(peak_e7)} cts")

    def clear(self):
        for v in self._pairs.values():
            v.setText("--")


# ──────────────────────────────────────────────────────────────────────────────
# SIGNAL BRIDGE
# ──────────────────────────────────────────────────────────────────────────────
class SweepBridge(QObject):
    done     = pyqtSignal(object)
    progress = pyqtSignal(float, int, int)


# ──────────────────────────────────────────────────────────────────────────────
# MAIN WINDOW  (v6 — with tab bar)
# ──────────────────────────────────────────────────────────────────────────────
class Main(QMainWindow):

    SS = """
        QMainWindow, QWidget#central { background:#1a1a2e; color:#ffffff; }
        QWidget#topbar    { background:#0d1117; border-bottom:1px solid #333355; }
        QWidget#bottombar { background:#0d1117; border-top:1px solid #333355; }
        QWidget#infobar   { background:#111122; border-top:1px solid #333333; }
        QWidget#tabbar    { background:#080d0a; border-bottom:1px solid #224433; }

        QLabel            { font-size:14px; color:#cccccc; }
        QLabel#lbl_status { color:#00ee00; font-size:15px; font-weight:bold; }
        QLabel#lbl_peak_A7{ color:#ffaa00; font-size:14px; font-weight:bold; }
        QLabel#lbl_peak_E7{ color:#55aaff; font-size:14px; font-weight:bold; }
        QLabel#lbl_info1,
        QLabel#lbl_info2,
        QLabel#lbl_info3  { color:#dddddd; font-size:13px; padding-left:6px; }
        QLabel#ctrl_lbl   { color:#ffffff; font-size:14px; font-weight:bold; }

        QPushButton {
            background:#3a2a5a; color:#ffffff;
            border:1px solid #6a4a8a; border-radius:5px;
            padding:6px 14px; font-size:14px; font-weight:bold;
        }
        QPushButton:pressed  { background:#5a3a7a; }
        QPushButton:disabled { background:#1a1a2a; color:#555555; }

        QPushButton#btnSweep {
            background:#1a7a1a; border:2px solid #2aaa2a;
            border-radius:6px; padding:8px 20px;
            font-size:15px; font-weight:bold; color:#ffffff;
        }
        QPushButton#btnSweep:pressed  { background:#2a9a2a; }
        QPushButton#btnSweep:disabled { background:#0a3a0a; color:#555555; }
        QPushButton#btnClear {
            background:#3a2a5a; border:1px solid #6a4a8a;
            font-size:13px; padding:6px 12px; color:#ffffff;
        }

        /* Tab buttons */
        QPushButton#tab_sweep {
            background:#1a1a2e; color:#aaaacc;
            border:none; border-bottom:3px solid transparent;
            border-radius:0px; padding:6px 24px;
            font-size:14px; font-weight:bold;
            min-width:160px;
        }
        QPushButton#tab_sweep[active="true"] {
            color:#ffffff; border-bottom:3px solid #8855ff;
            background:#1a1a2e;
        }
        QPushButton#tab_impedance {
            background:#080d0a; color:#66aa88;
            border:none; border-bottom:3px solid transparent;
            border-radius:0px; padding:6px 24px;
            font-size:14px; font-weight:bold;
            min-width:160px;
        }
        QPushButton#tab_impedance[active="true"] {
            color:#00ffcc; border-bottom:3px solid #00ffcc;
            background:#080d0a;
        }

        QLineEdit {
            background:#2a1a3a; color:#ffffff;
            border:2px solid #6a4a8a; border-radius:4px;
            padding:5px 8px; font-size:15px; font-weight:bold;
            min-width:70px;
        }
    """

    def __init__(self):
        super().__init__()
        self.hw            = HWBridge()
        self.sweep_running = False
        self.bridge        = SweepBridge()
        self.bridge.done.connect(self._on_sweep_done)
        self.bridge.progress.connect(self._on_progress)

        self._live_xs  = []
        self._live_A7  = []
        self._live_E7  = []
        self._peak_A7_val  = 0.0;  self._peak_A7_freq = 0.0
        self._peak_E7_val  = 0.0;  self._peak_E7_freq = 0.0
        self._n_samples    = 0
        self._last_log     = ""

        self._min_freq = 38.0
        self._max_freq = 46.0

        self.setWindowTitle("Phaco Tuning  v6")
        self.setStyleSheet(self.SS)
        self._build_ui()

    def _build_ui(self):
        central = QWidget(); central.setObjectName("central")
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0); root.setSpacing(0)

        # ── top status bar ────────────────────────────────────────────────────
        topbar = QWidget(); topbar.setObjectName("topbar")
        topbar.setFixedHeight(30)
        tl = QHBoxLayout(topbar)
        tl.setContentsMargins(8, 2, 8, 2); tl.setSpacing(6)

        self.lbl_status = QLabel("Hardware ready")
        self.lbl_status.setObjectName("lbl_status")
        tl.addWidget(self.lbl_status); tl.addStretch()

        self.lbl_peak_A7 = QLabel("Peak CH2 (0xA7): --")
        self.lbl_peak_A7.setObjectName("lbl_peak_A7")
        tl.addWidget(self.lbl_peak_A7)

        sep = QLabel(" | "); sep.setStyleSheet("color:#555577;")
        tl.addWidget(sep)

        self.lbl_peak_E7 = QLabel("Peak CH3 (0xE7): --")
        self.lbl_peak_E7.setObjectName("lbl_peak_E7")
        tl.addWidget(self.lbl_peak_E7)

        root.addWidget(topbar)

        # ── TAB BAR (NEW) ─────────────────────────────────────────────────────
        tabbar = QWidget(); tabbar.setObjectName("tabbar")
        tabbar.setFixedHeight(32)
        tbl = QHBoxLayout(tabbar)
        tbl.setContentsMargins(0, 0, 0, 0); tbl.setSpacing(0)

        self.btn_tab_sweep = QPushButton("📊  Sweep")
        self.btn_tab_sweep.setObjectName("tab_sweep")
        self.btn_tab_sweep.setProperty("active", "true")
        self.btn_tab_sweep.clicked.connect(lambda: self._switch_tab(0))
        tbl.addWidget(self.btn_tab_sweep)

        self.btn_tab_imp = QPushButton("⚡  Impedance  Z = V/I")
        self.btn_tab_imp.setObjectName("tab_impedance")
        self.btn_tab_imp.setProperty("active", "false")
        self.btn_tab_imp.clicked.connect(lambda: self._switch_tab(1))
        tbl.addWidget(self.btn_tab_imp)

        tbl.addStretch()
        root.addWidget(tabbar)

        # ── STACKED content area ──────────────────────────────────────────────
        self.stack = QStackedWidget()
        root.addWidget(self.stack, stretch=1)

        # ─── PAGE 0 : Sweep view ──────────────────────────────────────────────
        page_sweep = QWidget()
        ps_lay = QVBoxLayout(page_sweep)
        ps_lay.setContentsMargins(0, 0, 0, 0); ps_lay.setSpacing(0)

        self.plot = PlotWidget()
        self.plot.set_x_range(self._min_freq, self._max_freq)
        ps_lay.addWidget(self.plot, stretch=1)

        # info bar (sweep page)
        infobar = QWidget(); infobar.setObjectName("infobar")
        infobar.setFixedHeight(48)
        il = QVBoxLayout(infobar)
        il.setContentsMargins(8, 2, 8, 2); il.setSpacing(1)

        self.lbl_info1 = QLabel("Saved — (no sweep yet)")
        self.lbl_info1.setObjectName("lbl_info1"); il.addWidget(self.lbl_info1)
        self.lbl_info2 = QLabel("Peak Impedance (0xE7): --")
        self.lbl_info2.setObjectName("lbl_info2"); il.addWidget(self.lbl_info2)
        self.lbl_info3 = QLabel("Peak Current  (0xA7): --")
        self.lbl_info3.setObjectName("lbl_info3"); il.addWidget(self.lbl_info3)

        ps_lay.addWidget(infobar)
        self.stack.addWidget(page_sweep)

        # ─── PAGE 1 : Impedance view (NEW) ───────────────────────────────────
        page_imp = QWidget()
        pi_lay = QVBoxLayout(page_imp)
        pi_lay.setContentsMargins(0, 0, 0, 0); pi_lay.setSpacing(0)

        self.imp_plot = ImpedancePlotWidget()
        self.imp_plot.set_x_range(self._min_freq, self._max_freq)
        pi_lay.addWidget(self.imp_plot, stretch=1)

        self.imp_metrics = ImpedanceMetricsPanel()
        pi_lay.addWidget(self.imp_metrics)

        self.stack.addWidget(page_imp)

        # ── BOTTOM BAR (shared, always visible) ───────────────────────────────
        bottombar = QWidget(); bottombar.setObjectName("bottombar")
        bottombar.setFixedHeight(40)
        bl = QHBoxLayout(bottombar)
        bl.setContentsMargins(8, 4, 8, 4); bl.setSpacing(8)

        for lbl_txt, attr in [("Min (kHz):", "edit_min"), ("Max (kHz):", "edit_max")]:
            lbl = QLabel(lbl_txt); lbl.setObjectName("ctrl_lbl")
            bl.addWidget(lbl)
            default = f"{self._min_freq:.1f}" if "Min" in lbl_txt else f"{self._max_freq:.1f}"
            edit = QLineEdit(default); edit.setReadOnly(True)
            target = "min" if "Min" in lbl_txt else "max"
            edit.mousePressEvent = (lambda e, t=target: self._open_keypad(t))
            setattr(self, attr, edit)
            bl.addWidget(edit)

        btn_apply = QPushButton("Apply Range")
        btn_apply.clicked.connect(self._apply_range)
        bl.addWidget(btn_apply)

        bl.addSpacing(10)

        self.btn_sweep = QPushButton("▶  Start Sweep")
        self.btn_sweep.setObjectName("btnSweep")
        self.btn_sweep.clicked.connect(self._start_sweep)
        bl.addWidget(self.btn_sweep)

        btn_clear = QPushButton("Clear Graph")
        btn_clear.setObjectName("btnClear")
        btn_clear.clicked.connect(self._clear)
        bl.addWidget(btn_clear)

        bl.addStretch()
        root.addWidget(bottombar)

    # ── Tab switching ─────────────────────────────────────────────────────────
    def _switch_tab(self, idx):
        self.stack.setCurrentIndex(idx)
        if idx == 0:
            self.btn_tab_sweep.setProperty("active", "true")
            self.btn_tab_imp.setProperty("active", "false")
        else:
            self.btn_tab_sweep.setProperty("active", "false")
            self.btn_tab_imp.setProperty("active", "true")
        # Force stylesheet re-evaluation for dynamic properties
        self.btn_tab_sweep.style().unpolish(self.btn_tab_sweep)
        self.btn_tab_sweep.style().polish(self.btn_tab_sweep)
        self.btn_tab_imp.style().unpolish(self.btn_tab_imp)
        self.btn_tab_imp.style().polish(self.btn_tab_imp)

    # ── Range / keypad ────────────────────────────────────────────────────────
    def _open_keypad(self, target):
        dlg = KeypadDialog(
            "Min Frequency (kHz)" if target == "min" else "Max Frequency (kHz)",
            self)
        if dlg.exec_() == QDialog.Accepted:
            try:
                v = float(dlg.getValue())
                if v <= 0: raise ValueError
                if target == "min":
                    self._min_freq = v; self.edit_min.setText(f"{v:.1f}")
                else:
                    self._max_freq = v; self.edit_max.setText(f"{v:.1f}")
                if self._min_freq < self._max_freq:
                    self.plot.set_x_range(self._min_freq, self._max_freq)
                    self.imp_plot.set_x_range(self._min_freq, self._max_freq)
            except ValueError:
                self._status("Invalid value", "#ff4444")

    def _apply_range(self):
        try:
            xmin = float(self.edit_min.text())
            xmax = float(self.edit_max.text())
            if xmin >= xmax: raise ValueError
        except ValueError:
            self._status("Invalid range — min must be < max", "#ff4444")
            return
        self._min_freq = xmin; self._max_freq = xmax
        self.plot.set_x_range(xmin, xmax)
        self.imp_plot.set_x_range(xmin, xmax)
        self._status(f"Range set: {xmin} – {xmax} kHz", "#00ee00")

    # ── Sweep control ─────────────────────────────────────────────────────────
    def _start_sweep(self):
        if self.sweep_running: return
        if self._min_freq <= 0 or self._max_freq <= self._min_freq:
            self._status("Invalid frequency range", "#ff4444"); return

        self.sweep_running = True
        self.btn_sweep.setEnabled(False)
        self._status("Sweeping…", "#ffbb00")
        self.plot.set_x_range(self._min_freq, self._max_freq)
        self.imp_plot.set_x_range(self._min_freq, self._max_freq)

        self._live_xs  = []; self._live_A7 = []; self._live_E7 = []
        self._peak_A7_val = 0.0; self._peak_A7_freq = 0.0
        self._peak_E7_val = 0.0; self._peak_E7_freq = 0.0
        self._n_samples   = 0

        self.lbl_info1.setText("Sweeping — please wait…")
        self.lbl_info2.setText("Peak Impedance (0xE7): --")
        self.lbl_info3.setText("Peak Current  (0xA7): --")

        min_f = self._min_freq; max_f = self._max_freq

        def _cb(f, a7, e7):
            self.bridge.progress.emit(f, a7, e7)

        def work():
            try:
                samples, log_path = self.hw.sweep(min_f, max_f, progress_cb=_cb)
            except Exception as ex:
                samples, log_path = [], ""
                print(f"[SWEEP ERROR] {ex}")
            self.bridge.done.emit((samples, log_path))

        threading.Thread(target=work, daemon=True).start()

    @pyqtSlot(float, int, int)
    def _on_progress(self, freq, a7, e7):
        self._live_xs.append(freq)
        self._live_A7.append(a7)
        self._live_E7.append(e7)
        self._n_samples += 1

        if a7 > self._peak_A7_val:
            self._peak_A7_val = a7; self._peak_A7_freq = freq
        if e7 > self._peak_E7_val:
            self._peak_E7_val = e7; self._peak_E7_freq = freq

        # update sweep plot
        self.plot.set_data(self._live_xs, self._live_A7, self._live_E7,
                           peak_A7_freq=self._peak_A7_freq)

        # update impedance plot live
        self.imp_plot.set_data(self._live_xs, self._live_A7, self._live_E7)
        self.imp_metrics.update_metrics(self._live_xs, self._live_A7, self._live_E7)

        self._status(f"Sweeping…  {freq:.2f} kHz  |  "
                     f"0xA7={a7}  0xE7={e7}", "#ffbb00")

    @pyqtSlot(object)
    def _on_sweep_done(self, payload):
        samples, log_path = payload
        self._last_log = log_path

        if samples:
            self.plot.set_data(self._live_xs, self._live_A7, self._live_E7,
                               peak_A7_freq=self._peak_A7_freq)

            # final impedance tab update
            self.imp_plot.set_data(self._live_xs, self._live_A7, self._live_E7)
            self.imp_metrics.update_metrics(self._live_xs, self._live_A7, self._live_E7)

            self.lbl_peak_A7.setText(
                f"Peak CH2: {self._peak_A7_freq:.2f} kHz "
                f"({int(self._peak_A7_val)} cts)")
            self.lbl_peak_E7.setText(
                f"Peak CH3: {self._peak_E7_freq:.2f} kHz "
                f"({int(self._peak_E7_val)} cts)")
            self._status(
                f"Sweep done  |  "
                f"CH2 peak @ {self._peak_A7_freq:.2f} kHz  |  "
                f"CH3 peak @ {self._peak_E7_freq:.2f} kHz", "#00ee00")
            self.lbl_info1.setText(
                f"Saved {self._n_samples} points  →  {log_path}")
            if self._peak_A7_val > 0:
                z = self._peak_E7_val / self._peak_A7_val
                self.lbl_info2.setText(
                    f"Peak Impedance (0xE7): {self._peak_E7_freq:.2f} kHz  "
                    f"(Z = {z:.3f})")
            else:
                self.lbl_info2.setText(
                    f"Peak Impedance (0xE7): {self._peak_E7_freq:.2f} kHz")
            self.lbl_info3.setText(
                f"Peak Current  (0xA7): {self._peak_A7_freq:.2f} kHz  "
                f"({int(self._peak_A7_val)} cts)")
        else:
            self._status("Sweep returned no data", "#ff4444")

        self.sweep_running = False
        self.btn_sweep.setEnabled(True)

    def _clear(self):
        self.plot.clear()
        self.plot.set_x_range(self._min_freq, self._max_freq)
        self.imp_plot.clear()
        self.imp_plot.set_x_range(self._min_freq, self._max_freq)
        self.imp_metrics.clear()
        self._live_xs  = []; self._live_A7 = []; self._live_E7 = []
        self.lbl_peak_A7.setText("Peak CH2 (0xA7): --")
        self.lbl_peak_E7.setText("Peak CH3 (0xE7): --")
        self.lbl_info1.setText("Saved — (no sweep yet)")
        self.lbl_info2.setText("Peak Impedance (0xE7): --")
        self.lbl_info3.setText("Peak Current  (0xA7): --")
        self._status("Graph cleared", "#00ee00")

    def _status(self, msg, color="#00ee00"):
        self.lbl_status.setText(msg)
        self.lbl_status.setStyleSheet(
            f"color:{color}; font-size:9px; font-weight:bold;")

    def closeEvent(self, e):
        try: self.hw.destroy()
        except Exception: pass
        e.accept()


# ──────────────────────────────────────────────────────────────────────────────
# ENTRY POINT
# ──────────────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    app = QApplication(sys.argv)
    w   = Main()
    w.showFullScreen()
    app.processEvents()

    def _hw_init():
        try:
            w.hw.phaco_off()
            print("[HW] init done", flush=True)
        except Exception as e:
            print(f"[HW] init error: {e}", flush=True)

    QTimer.singleShot(500, _hw_init)
    sys.exit(app.exec_())
