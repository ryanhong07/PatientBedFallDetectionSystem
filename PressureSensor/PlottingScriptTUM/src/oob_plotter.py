"""Live plotter of the simple debug mode: the 20 pixels, the bed state and both IMUs.

Keys: m cycles the pixel view (calibrated / raw / baseline / drift), r starts and stops a
recording, s saves a screenshot to plots/, p switches to the next serial port, x pauses the serial
stream, q quits.

The baseline view and the recording show the baseline including the IMU offset, so
calibrated = raw - baseline - drift - 10. A recording is written by the serial thread (every frame,
independent of the redraw rate) to recordings/bed_recording_<start>.csv, the IMU samples at their
own 12.5 Hz to recordings/bed_recording_<start>_imu.csv, see oob_recording.py.
"""
import sys
import os
import json
import socket
import threading
from os import path
from datetime import datetime
from typing import Any

from PyQt5 import QtWidgets, QtCore, QtGui
import pyqtgraph as pg

# OPTIMIZATION: Enable PyOpenGL Hardware Acceleration (Fallbacks if missing)
try:
    import OpenGL
    pg.setConfigOptions(useOpenGL=True)
except ImportError:
    pass
# Disable anti-aliasing to massively improve live rendering speed
pg.setConfigOptions(antialias=False)

import oob_serial_handler_simple as bsh
from oob_control_panel_simple import CollapsibleControlPanel

# ==============================================================================
# CONFIG & GLOBALS
# ==============================================================================
serial_thread = None
RECORDINGS_DIR = path.abspath(path.join(path.dirname(__file__), "..", "..", "..", "mat_recordings"))
NUM_SENSORS = 20
HISTORY_LENGTH = 100
ANIMATION_INTERVAL_MS = 25

# --- Flags ---
# Index into DATA_SOURCES, cycled with 'm'
select_data_source = 0

# (mode name, fixed y range of the pixel plots). Drift gets its own, much smaller range: the drift
# model stays well below 80 counts even for a heavily loaded pixel after a whole night. Baseline is
# the baseline including the IMU offset.
DATA_SOURCES = [
    ("Calibrated", (0, 250)),
    ("Raw", (0, 250)),
    ("Baseline", (0, 250)),
    ("Drift", (0, 80)),
]

def start_serial_thread(panel_callback=None):
    global serial_thread
    if serial_thread and serial_thread.is_alive():
        return
    bsh.stop_serial_event.clear()

    log_func = (lambda t: QtCore.QMetaObject.invokeMethod(panel_callback, "log_terminal",
        QtCore.Qt.QueuedConnection, QtCore.Q_ARG(str, t))) if panel_callback else None

    serial_thread = threading.Thread(
        target=bsh.serial_reader,
        args=(log_func,),
        daemon=True
    )
    serial_thread.start()


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Sensor Visualization")
        self.resize(1920, 1080)

        self.cw = QtWidgets.QWidget()
        self.setCentralWidget(self.cw)
        self.main_layout = QtWidgets.QVBoxLayout()
        self.cw.setLayout(self.main_layout)

        self.title_label = QtWidgets.QLabel("Initializing...")
        self.title_label.setAlignment(QtCore.Qt.AlignCenter)
        self.title_label.setFont(QtGui.QFont("Arial", 12, QtGui.QFont.Bold))

        self.main_layout.addWidget(self.title_label)

        self.glw = pg.GraphicsLayoutWidget()
        self.glw.setBackground('w')
        self.main_layout.addWidget(self.glw, stretch=10)

        self.control_panel = CollapsibleControlPanel()
        self.main_layout.addWidget(self.control_panel, stretch=0)

        self.colors = [
            (31, 119, 180), (255, 127, 14), (44, 160, 44), (214, 39, 40),
            (148, 103, 189), (140, 86, 75), (227, 119, 194), (127, 127, 127),
            (188, 189, 34), (23, 190, 207)
        ]

        self.sensor_plots = []
        self.text_items = []
        self.all_plots = []

        # OPTIMIZATION: Cache to prevent redundant Text updates
        self.last_text_vals: list[Any] = [None] * NUM_SENSORS
        self.last_text_colors: list[Any] = [None] * NUM_SENSORS

        font_large = QtGui.QFont()
        font_large.setPointSize(20)
        font_large.setBold(True)

        for i in range(NUM_SENSORS):
            col = i // 5
            row = i % 5
            p = self.glw.addPlot(row=col, col=row) # type: ignore
            p.setYRange(*DATA_SOURCES[select_data_source][1])
            p.setXRange(0, HISTORY_LENGTH, padding=0)
            p.showGrid(x=True, y=True, alpha=0.3)
            p.setMouseEnabled(x=False, y=False)
            p.hideButtons()
            self.all_plots.append(p)

            legend = p.addLegend(offset=(5, 5))
            legend.setLabelTextSize('7pt')
            legend.setBrush(pg.mkBrush(255, 255, 255, 150))

            color = self.colors[col]
            pen_raw = pg.mkPen(color=color, width=3.0)
            pen_thresh = pg.mkPen(color=color, width=2.0, style=QtCore.Qt.DashLine)

            curve_raw = p.plot(pen=pen_raw, name=f"S{i} raw")
            curve_thresh = p.plot(pen=pen_thresh, name=f"S{i} thresh")

            text = pg.TextItem(text="", color='k', anchor=(1, 0))
            text.setPos(HISTORY_LENGTH - 1, DATA_SOURCES[select_data_source][1][1] * 1.12)
            text.setFont(font_large)
            p.addItem(text)

            self.sensor_plots.append({
                'raw': curve_raw,
                'thresh': curve_thresh,
                'plot': p
            })
            self.text_items.append(text)

        pen_blue = pg.mkPen(color=self.colors[0], width=3)
        pen_red = pg.mkPen(color=self.colors[3], width=3)
        pen_green = pg.mkPen(color=self.colors[2], width=3)

        def add_spec(row, col, title):
            p = self.glw.addPlot(row=row, col=col, title=title) # type: ignore
            self.all_plots.append(p)
            p.addLegend(offset=(5, 5)).setLabelTextSize('7pt')
            return p

        self.p_state = add_spec(0, 5, "Bed State")
        self.curve_state_dev = self.p_state.plot(pen=pen_blue, name="Device")
        self.p_state.getAxis('left').setTicks([[(0, 'Empty'), (1, 'Sit'), (2, 'Lying')]])
        self.p_state.setYRange(-0.2, 2.2)

        # One column per IMU (5: IMU 1, 6: IMU 2), each with accelerometer, gyroscope and angles.
        # IMU 1 and 2 are the sensors in the order the STM reports them, not the head and leg rest.
        def add_imu_column(col, name):
            curves = {}
            p_accel = add_spec(1, col, f"Accelerometer ({name}) [m/s²]")
            curves['accel'] = [p_accel.plot(pen=pen, name=axis)
                               for pen, axis in ((pen_blue, "X"), (pen_green, "Y"), (pen_red, "Z"))]

            p_gyro = add_spec(2, col, f"Gyroscope ({name}) [rad/s]")
            curves['gyro'] = [p_gyro.plot(pen=pen, name=axis)
                              for pen, axis in ((pen_blue, "X"), (pen_green, "Y"), (pen_red, "Z"))]

            p_pitch_roll = add_spec(3, col, f"Roll & Pitch ({name}) [deg]")
            curves['roll'] = p_pitch_roll.plot(pen=pen_blue, name="Roll")
            curves['pitch'] = p_pitch_roll.plot(pen=pen_red, name="Pitch")
            curves['text'] = pg.TextItem(anchor=(1, 0), color='k')
            curves['text'].setFont(font_large)
            curves['text'].setPos(HISTORY_LENGTH - 2, 200)
            p_pitch_roll.addItem(curves['text'])
            p_pitch_roll.setYRange(-100, 200)
            return curves

        self.imu_curves = [add_imu_column(5, "IMU 1"), add_imu_column(6, "IMU 2")]

        for p in self.all_plots:
            p.showGrid(x=True, y=True, alpha=0.3)
            p.setXRange(0, HISTORY_LENGTH, padding=0)
            p.getAxis('left').setWidth(30)
            p.setMinimumWidth(0)

            if p in self.all_plots[NUM_SENSORS:]:
                p.addLegend(offset=(5, 5)).setLabelTextSize('7pt')

            if p.titleLabel is not None:
                p.titleLabel.setMinimumWidth(0)
                p.titleLabel.item.setFont(QtGui.QFont("Arial", 9))
                p.titleLabel.setMaximumHeight(20)

        grid_layout: QtWidgets.QGraphicsGridLayout = self.glw.ci.layout # type: ignore
        for i in range(7):
            grid_layout.setColumnStretchFactor(i, 1)
        for i in range(4):
            grid_layout.setRowStretchFactor(i, 1)

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_plots)
        self.timer.start(ANIMATION_INTERVAL_MS)

        # Non-blocking UDP bridge for synchronized recording with record_fall_radar.py
        self.sync_sock = None
        try:
            self.sync_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sync_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.sync_sock.bind(("127.0.0.1", 50555))
            self.sync_sock.setblocking(False)
        except Exception:
            self.sync_sock = None

        self.update_title()

    def _send_radar_event(self, payload: dict):
        if self.sync_sock is None:
            return
        try:
            self.sync_sock.sendto(json.dumps(payload).encode("utf-8"), ("127.0.0.1", 50556))
        except Exception:
            pass

    def _poll_sync_commands(self):
        if self.sync_sock is None:
            return
        while True:
            try:
                data, addr = self.sync_sock.recvfrom(4096)
            except (BlockingIOError, OSError):
                break
            try:
                msg = json.loads(data.decode("utf-8"))
                cmd = msg.get("cmd")
                if cmd == "START":
                    if not bsh.recorder.is_recording:
                        rec_dir = msg.get("directory") or RECORDINGS_DIR
                        bsh.recorder.start(rec_dir)
                        print(f"[Radar Sync] Recording started: {bsh.recorder.frame_path} & {bsh.recorder.imu_path}")
                        self.update_title()
                    if msg.get("event_label"):
                        bsh.recorder.mark_event(msg["event_label"])
                elif cmd == "MARK":
                    if msg.get("event_label"):
                        bsh.recorder.mark_event(msg["event_label"])
                elif cmd == "STOP":
                    if bsh.recorder.is_recording:
                        fp, ip = bsh.recorder.frame_path, bsh.recorder.imu_path
                        bsh.recorder.stop()
                        print(f"[Radar Sync] Recording stopped: {fp}, {ip}")
                        self.update_title()
                reply = {
                    "ok": True,
                    "recording": bsh.recorder.is_recording,
                    "frame_path": path.abspath(bsh.recorder.frame_path) if bsh.recorder.frame_path else None,
                    "imu_path": path.abspath(bsh.recorder.imu_path) if bsh.recorder.imu_path else None,
                }
                self.sync_sock.sendto(json.dumps(reply).encode("utf-8"), addr)
            except Exception:
                pass

    def update_title(self):
        p_mode = DATA_SOURCES[select_data_source][0]

        rec_status = (f" | [RECORDING: {path.basename(bsh.recorder.frame_path)}]"
                      if bsh.recorder.is_recording else "")
        pause_status = " | [SERIAL PAUSED]" if bsh.pause_serial_event.is_set() else ""
        txt = (
            f"[{bsh.data_fps:05.2f} Data FPS] | Sensor Visualization [Port (p): {bsh.current_serial_port} | Mode (m): {p_mode} | "
            f"Screenshot (s) | Record (r) | Push+Rec (1/f) | Landed (2/l)]"
            f"{rec_status}{pause_status}")
        self.title_label.setText(txt)

    def keyPressEvent(self, event):
        global select_data_source
        key = event.text()
        if key == 'x':
            if bsh.pause_serial_event.is_set():
                bsh.pause_serial_event.clear()
            else:
                bsh.pause_serial_event.set()
            self.update_title()
        elif key == 'q':
            self.close()
        elif key == 's':
            self.save_screenshot()
        elif key == 'm':
            select_data_source = (select_data_source + 1) % len(DATA_SOURCES)
            self.apply_data_source_range()
            self.update_title()
            # Force redraw on mode switch
            bsh.new_data_event.set()
        elif key == 'p':
            if serial_thread and serial_thread.is_alive():
                bsh.stop_serial_event.set()
                serial_thread.join(1.0)
            bsh.refresh_available_ports()
            try:
                curr_idx = bsh.AVAILABLE_PORTS.index(bsh.current_serial_port)
                bsh.current_serial_port = bsh.AVAILABLE_PORTS[(curr_idx + 1) % len(bsh.AVAILABLE_PORTS)]
            except ValueError:
                bsh.current_serial_port = bsh.AVAILABLE_PORTS[0]
            start_serial_thread(self.control_panel)
            self.update_title()
        elif key == 'r':
            self.toggle_recording()
        elif key in ('1', 'f'):
            if not bsh.recorder.is_recording:
                bsh.recorder.start(RECORDINGS_DIR)
                print(f"[Push+Record] Recording to {bsh.recorder.frame_path} and {bsh.recorder.imu_path}")
                self.update_title()
            bsh.recorder.mark_event("PUSH_START")
            self._send_radar_event({"event_key": "p", "frame_path": path.abspath(bsh.recorder.frame_path) if bsh.recorder.frame_path else None})
        elif key in ('2', 'l'):
            bsh.recorder.mark_event("LANDED_FLOOR")
            self._send_radar_event({"event_key": "l"})
        elif key == ' ':
            bsh.recorder.mark_event("SYNC_TAP")
            self._send_radar_event({"event_key": " "})

    def apply_data_source_range(self):
        """Sets the pixel plots' fixed y range, and the value labels' position, for the mode."""
        y_min, y_max = DATA_SOURCES[select_data_source][1]
        for sensor_plot, text in zip(self.sensor_plots, self.text_items):
            sensor_plot['plot'].setYRange(y_min, y_max)
            text.setPos(HISTORY_LENGTH - 1, y_max * 1.12)

    def toggle_recording(self):
        if bsh.recorder.is_recording:
            bsh.recorder.stop()
            print(f"Recording stopped: {bsh.recorder.frame_path}, {bsh.recorder.imu_path}")
        else:
            bsh.recorder.start(RECORDINGS_DIR)
            print(f"Recording to {bsh.recorder.frame_path} and {bsh.recorder.imu_path}")
        self.update_title()

    def closeEvent(self, event):
        if serial_thread and serial_thread.is_alive():
            bsh.stop_serial_event.set()
            serial_thread.join(1.0)
        bsh.recorder.stop()
        if self.sync_sock is not None:
            try:
                self.sync_sock.close()
            except Exception:
                pass
        super().closeEvent(event)

    def save_screenshot(self):
        target_dir = path.join("plots", "")
        os.makedirs(target_dir, exist_ok=True)
        ts = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        fn = path.join(target_dir, f"capture_{ts}.png")
        # QScreen.grabWindow() returns an empty pixmap on Wayland; render the widget itself instead
        if self.grab().save(fn, 'png'):
            print(f"Screenshot saved successfully: {fn}")
        else:
            print(f"Screenshot failed: {fn}")


    def update_plots(self):
        self._poll_sync_commands()
        # OPTIMIZATION: State-driven updates. Skip drawing if no new data!
        if not bsh.new_data_event.is_set():
            return
        bsh.new_data_event.clear()

        self.update_title()

        # Update Grid Plots
        for i in range(NUM_SENSORS):
            if select_data_source == 0:
                data = bsh.calibrated_hist[i]
            elif select_data_source == 1:
                data = bsh.raw_sensor_hist[i]
            elif select_data_source == 2:
                data = bsh.baseline_hist[i] + bsh.imu_offsets_hist[i]
            else:
                data = bsh.drift_hist[i]

            # Direct pass to NumPy Array, ZERO reallocation memory copies
            self.sensor_plots[i]['raw'].setData(data)

            # Only the raw view has a threshold curve (baseline + offset + IMU offset)
            if select_data_source == 1:
                self.sensor_plots[i]['thresh'].setData(bsh.raw_thresh_hist[i])
            else:
                self.sensor_plots[i]['thresh'].clear()

            # OPTIMIZATION: Update Text UI selectively
            val = data[-1]
            text_str = f"{val:.1f}"
            is_active = bsh.calibrated_hist[i][-1] >= 0
            color = self.colors[3] if is_active else 'k'

            if text_str != self.last_text_vals[i]:
                self.text_items[i].setText(text_str)
                self.last_text_vals[i] = text_str
            if color != self.last_text_colors[i]:
                self.text_items[i].setColor(color)
                self.last_text_colors[i] = color

        # Update Device Bed State
        self.curve_state_dev.setData(bsh.state_hist)

        imu_data = [
            ((bsh.accel_x_hist, bsh.accel_y_hist, bsh.accel_z_hist),
             (bsh.gyro_x_hist, bsh.gyro_y_hist, bsh.gyro_z_hist),
             bsh.imu1_roll_hist, bsh.imu1_pitch_hist),
            ((bsh.accel2_x_hist, bsh.accel2_y_hist, bsh.accel2_z_hist),
             (bsh.gyro2_x_hist, bsh.gyro2_y_hist, bsh.gyro2_z_hist),
             bsh.imu2_roll_hist, bsh.imu2_pitch_hist),
        ]
        for curves, (accel, gyro, roll, pitch) in zip(self.imu_curves, imu_data):
            for curve, data in zip(curves['accel'], accel):
                curve.setData(data)
            for curve, data in zip(curves['gyro'], gyro):
                curve.setData(data)
            curves['roll'].setData(roll)
            curves['pitch'].setData(pitch)
            curves['text'].setText(f"{roll[-1]:.1f} {pitch[-1]:.1f}")


def main():
    app = QtWidgets.QApplication(sys.argv)
    window = MainWindow()
    start_serial_thread(window.control_panel)
    window.showMaximized()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()