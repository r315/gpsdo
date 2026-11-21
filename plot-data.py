#!/usr/bin/env python3
"""
Live ADC plotter with full history and a scroll bar.

Expected line format:  $<timestamp_ms>,<mV ch0>,<mV ch1>,...

Install:  pip install pyserial pyqtgraph numpy PySide6
          (PyQt5 / PyQt6 also work)
Usage:    python adc_plot.py --list
          python adc_plot.py COM5
          python adc_plot.py /dev/ttyUSB0 -b 115200 -w 10 --names VBAT,SENSE,TEMP --volts

Controls:
  - Scroll bar         : move through the whole recording
  - Window (s)         : visible time span
  - Full               : show the entire recording
  - Follow live        : stick to the newest data (turns off when you scroll back)
  - Auto Y             : autoscale Y; untick to zoom/pan Y with the mouse
  - Save CSV / Clear
"""
import argparse
import sys

import numpy as np
import serial
import serial.tools.list_ports
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

MAX_PLOT_POINTS = 4000      # per channel; larger spans are min/max decimated
REDRAW_MS = 50              # 20 fps max, and only when something changed
SERIAL_POLL_MS = 15


def parse_line(raw: bytes):
    """Return (t_ms, [values]) or None for malformed lines."""
    try:
        line = raw.decode("ascii").strip()
    except UnicodeDecodeError:
        return None
    if not line.startswith("$"):
        return None
    try:
        f = [int(x) for x in line[1:].split(",")]
    except ValueError:
        return None
    if len(f) < 2:
        return None
    return f[0], f[1:]


def decimate(x, y, max_pts=MAX_PLOT_POINTS):
    """Min/max decimation: keeps peaks, constant rendering cost."""
    n = len(x)
    if n <= max_pts * 2:
        return x, y
    k = n // max_pts
    m = (n // k) * k
    xs = x[:m].reshape(-1, k)[:, 0]
    yr = y[:m].reshape(-1, k)
    xo = np.repeat(xs, 2)
    yo = np.empty(2 * len(xs))
    yo[0::2] = yr.min(axis=1)
    yo[1::2] = yr.max(axis=1)
    return xo, yo


class Plotter(QtWidgets.QWidget):
    def __init__(self, ser, names, volts, window_s):
        super().__init__()
        self.ser = ser
        self.names = names
        self.scale = 1000.0 if volts else 1.0
        self.unit = "V" if volts else "mV"

        # ---- data storage (everything from the start) ----
        self.nch = 0
        self.n = 0
        self.cap = 0
        self.t = np.empty(0)                 # seconds
        self.y = np.empty((0, 0))            # shape (nch, cap), contiguous per channel
        self.rxbuf = bytearray()
        self.bad = 0
        self.last_raw = None
        self.t_acc_ms = 0
        self.dirty = False
        self.curves = []

        # ---- UI ----
        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("bottom", "time", units="s")
        self.plot.setLabel("left", f"voltage ({self.unit})")
        self.plot.setMouseEnabled(x=False, y=False)
        self.plot.setClipToView(True)
        self.legend = self.plot.addLegend()

        self.scroll = QtWidgets.QScrollBar(QtCore.Qt.Orientation.Horizontal)
        self.scroll.setRange(0, 0)

        self.win_spin = QtWidgets.QDoubleSpinBox()
        self.win_spin.setRange(0.1, 86400)
        self.win_spin.setDecimals(1)
        self.win_spin.setValue(window_s)
        self.win_spin.setSuffix(" s")

        self.full_btn = QtWidgets.QPushButton("Full")
        self.full_btn.setCheckable(True)
        self.follow_cb = QtWidgets.QCheckBox("Follow live")
        self.follow_cb.setChecked(True)
        self.auto_y_cb = QtWidgets.QCheckBox("Auto Y")
        self.auto_y_cb.setChecked(True)
        self.save_btn = QtWidgets.QPushButton("Save CSV")
        self.clear_btn = QtWidgets.QPushButton("Clear")
        self.status = QtWidgets.QLabel("waiting for data...")
        self.status.setStyleSheet("font-family: monospace;")

        bar = QtWidgets.QHBoxLayout()
        bar.addWidget(QtWidgets.QLabel("Window:"))
        bar.addWidget(self.win_spin)
        bar.addWidget(self.full_btn)
        bar.addWidget(self.follow_cb)
        bar.addWidget(self.auto_y_cb)
        bar.addStretch(1)
        bar.addWidget(self.save_btn)
        bar.addWidget(self.clear_btn)

        lay = QtWidgets.QVBoxLayout(self)
        lay.addWidget(self.plot, 1)
        lay.addWidget(self.scroll)
        lay.addLayout(bar)
        lay.addWidget(self.status)
        self.setWindowTitle("ADC plot")
        self.resize(1000, 600)

        # ---- signals ----
        self.scroll.actionTriggered.connect(self.on_user_scroll)
        self.win_spin.valueChanged.connect(self.mark_dirty)
        self.full_btn.toggled.connect(self.mark_dirty)
        self.follow_cb.toggled.connect(self.mark_dirty)
        self.auto_y_cb.toggled.connect(self.on_auto_y)
        self.save_btn.clicked.connect(self.save_csv)
        self.clear_btn.clicked.connect(self.clear)

        self.serial_timer = QtCore.QTimer(self)
        self.serial_timer.timeout.connect(self.poll_serial)
        self.serial_timer.start(SERIAL_POLL_MS)

        self.redraw_timer = QtCore.QTimer(self)
        self.redraw_timer.timeout.connect(self.redraw)
        self.redraw_timer.start(REDRAW_MS)

    # ------------------------------------------------------------------ data
    def ensure_channels(self, nch):
        self.nch = nch
        self.cap = 4096
        self.t = np.empty(self.cap)
        self.y = np.empty((nch, self.cap))
        for i in range(nch):
            label = self.names[i] if i < len(self.names) else f"CH{i}"
            pen = pg.mkPen(pg.intColor(i, hues=max(nch, 6)), width=1.5)
            self.curves.append(self.plot.plot([], [], pen=pen, name=label))

    def append(self, ts, rows):
        k = len(ts)
        need = self.n + k
        if need > self.cap:
            newcap = max(self.cap * 2, need)
            t2 = np.empty(newcap)
            y2 = np.empty((self.nch, newcap))
            t2[:self.n] = self.t[:self.n]
            y2[:, :self.n] = self.y[:, :self.n]
            self.t, self.y, self.cap = t2, y2, newcap
        self.t[self.n:need] = ts
        self.y[:, self.n:need] = np.asarray(rows, dtype=float).T / self.scale
        self.n = need
        self.dirty = True

    def poll_serial(self):
        try:
            waiting = self.ser.in_waiting
            data = self.ser.read(waiting) if waiting else b""
        except (serial.SerialException, OSError) as e:
            self.serial_timer.stop()
            self.status.setText(f"serial error: {e}")
            return
        if not data:
            return
        self.rxbuf.extend(data)

        ts, rows = [], []
        while True:
            nl = self.rxbuf.find(b"\n")
            if nl < 0:
                break
            raw = bytes(self.rxbuf[:nl])
            del self.rxbuf[:nl + 1]

            p = parse_line(raw)
            if p is None:
                self.bad += 1
                continue
            t_ms, vals = p
            if self.nch == 0:
                self.ensure_channels(len(vals))
            if len(vals) != self.nch:
                self.bad += 1
                continue

            # cumulative time; handles 32-bit wrap, treats backwards jump (MCU reset) as dt=0
            if self.last_raw is not None:
                dt = (t_ms - self.last_raw) & 0xFFFFFFFF
                if dt > 0x80000000:
                    dt = 0
                self.t_acc_ms += dt
            self.last_raw = t_ms
            ts.append(self.t_acc_ms / 1000.0)
            rows.append(vals)

        if ts:
            self.append(ts, rows)
        if len(self.rxbuf) > 4096:       # runaway garbage without newline
            self.rxbuf.clear()
            self.bad += 1

    # ------------------------------------------------------------------ view
    def mark_dirty(self, *_):
        self.dirty = True

    def on_auto_y(self, on):
        self.plot.setMouseEnabled(x=False, y=not on)
        self.dirty = True

    def on_user_scroll(self, _action):
        # user touched the scroll bar: leave live mode unless at the far right
        at_end = self.scroll.sliderPosition() >= self.scroll.maximum()
        self.follow_cb.blockSignals(True)
        self.follow_cb.setChecked(at_end)
        self.follow_cb.blockSignals(False)
        self.scroll.setValue(self.scroll.sliderPosition())
        self.dirty = True

    def redraw(self):
        if not self.dirty or self.n == 0:
            return
        self.dirty = False

        tmax = self.t[self.n - 1]
        if self.full_btn.isChecked():
            win = max(tmax, 1.0)
        else:
            win = self.win_spin.value()

        page = max(1, int(win * 100))               # scroll units: 10 ms
        total = max(page, int(tmax * 100))
        smax = total - page

        self.scroll.blockSignals(True)
        self.scroll.setPageStep(page)
        self.scroll.setRange(0, smax)
        if self.follow_cb.isChecked() or self.full_btn.isChecked():
            self.scroll.setValue(smax)
        self.scroll.blockSignals(False)

        start = self.scroll.value() / 100.0
        end = start + win
        if self.follow_cb.isChecked():
            end = max(end, tmax)
            start = max(0.0, end - win)

        t = self.t[:self.n]
        i0 = int(np.searchsorted(t, start, side="left"))
        i1 = int(np.searchsorted(t, end, side="right"))
        if i1 <= i0:
            return

        x = t[i0:i1]
        lo, hi = np.inf, -np.inf
        for c, curve in enumerate(self.curves):
            seg = self.y[c, i0:i1]
            lo = min(lo, float(seg.min()))
            hi = max(hi, float(seg.max()))
            xd, yd = decimate(x, seg)
            curve.setData(xd, yd)

        self.plot.setXRange(start, end, padding=0)
        if self.auto_y_cb.isChecked():
            pad = (hi - lo) * 0.08 or 1.0
            self.plot.setYRange(lo - pad, hi + pad, padding=0)

        last = "  ".join(
            f"{self.names[c] if c < len(self.names) else f'CH{c}'}="
            f"{self.y[c, self.n - 1]:.3f}"
            for c in range(self.nch))
        self.status.setText(
            f"{last} {self.unit} | samples: {self.n} | "
            f"t={tmax:.1f}s | bad lines: {self.bad}")

    # ------------------------------------------------------------------ actions
    def save_csv(self):
        if self.n == 0:
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save CSV", "adc_log.csv", "CSV (*.csv)")
        if not path:
            return
        cols = [self.names[c] if c < len(self.names) else f"CH{c}"
                for c in range(self.nch)]
        data = np.vstack((self.t[:self.n], self.y[:, :self.n])).T
        np.savetxt(path, data, delimiter=",", fmt="%.6g",
                   header="t_s," + ",".join(f"{c}_{self.unit}" for c in cols),
                   comments="")
        self.status.setText(f"saved {self.n} samples to {path}")

    def clear(self):
        self.n = 0
        self.last_raw = None
        self.t_acc_ms = 0
        self.bad = 0
        for c in self.curves:
            c.setData([], [])
        self.scroll.setRange(0, 0)
        self.status.setText("cleared")

    def closeEvent(self, ev):
        self.serial_timer.stop()
        self.redraw_timer.stop()
        try:
            self.ser.close()
        except Exception:
            pass
        super().closeEvent(ev)


def main():
    ap = argparse.ArgumentParser(description="Plot ADC voltages from serial port")
    ap.add_argument("port", nargs="?", help="e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-w", "--window", type=float, default=10.0,
                    help="initial visible window in seconds")
    ap.add_argument("--names", help="comma-separated channel names")
    ap.add_argument("--volts", action="store_true", help="plot V instead of mV")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    args = ap.parse_args()

    if args.list:
        for p in serial.tools.list_ports.comports():
            print(f"{p.device}\t{p.description}")
        return
    if not args.port:
        ap.error("port is required (use --list)")

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0)
    except serial.SerialException as e:
        sys.exit(f"Cannot open {args.port}: {e}")

    app = pg.mkQApp("ADC plot")
    names = args.names.split(",") if args.names else []
    w = Plotter(ser, names, args.volts, args.window)
    w.show()
    pg.exec()


if __name__ == "__main__":
    main()