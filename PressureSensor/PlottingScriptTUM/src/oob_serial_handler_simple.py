"""Serial handler for the simple debug mode: raw, baselines/drift, IMU offsets, calibrated, IMU and
bed state.

Requests "debug simple" on connect and handles the frames r, b, c, i, s and o; anything else is
skipped by its length. Import as a module and run serial_reader() in a thread. While `recorder` is
recording, the reader writes every complete frame cycle and every IMU sample to it (oob_recording).
"""
import threading
import time
import queue
import numpy as np

from oob_serial_base import (
    DEFAULT_FPS,
    auto_discover_serial_ports,
    BaseOOBSerialReader
)
from oob_recording import BedRecorder, ImuClock

BAUD_RATE = 115200
NUM_SENSORS = 20
HISTORY_LENGTH = 100

# --- Connection state shared with the plotter ---
# The plotter sets current_serial_port and the events; the reader thread publishes data_fps/data_dt
# and signals new_data_event after every chunk that contained a handled frame.
AVAILABLE_PORTS = auto_discover_serial_ports()
current_serial_port = AVAILABLE_PORTS[0]

stop_serial_event = threading.Event()
pause_serial_event = threading.Event()
command_queue = queue.Queue()
new_data_event = threading.Event()

data_dt = 1.0 / DEFAULT_FPS
data_fps = DEFAULT_FPS

# Constants the plotters read from here. BASELINE_OFFSET must match Config::BASELINE_OFFSET.
WEAK_ACTIVATION_THRESHOLD = 0
STRONG_ACTIVATION_THRESHOLD = 10
EPSILON = 0.02
BASELINE_OFFSET = 10

state_map = {"empty": 0, "sitting": 1, "lying": 2}

# --- Pre-allocated NumPy circular buffers, newest sample last ---
state_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)                                # 's'

# Per pixel, shape (NUM_SENSORS, HISTORY_LENGTH)
calibrated_hist = np.zeros((NUM_SENSORS, HISTORY_LENGTH), dtype=np.float32)             # 'c'
raw_sensor_hist = np.zeros((NUM_SENSORS, HISTORY_LENGTH), dtype=np.float32)             # 'r'
baseline_hist = np.zeros((NUM_SENSORS, HISTORY_LENGTH), dtype=np.float32)               # 'b'
drift_hist = np.zeros((NUM_SENSORS, HISTORY_LENGTH), dtype=np.float32)                  # 'b'
raw_thresh_hist = np.zeros((NUM_SENSORS, HISTORY_LENGTH), dtype=np.float32)             # 'b': baseline + offset + IMU offset
# Subtracted in the calibrated value like the baseline; the plotter and the recording show the
# baseline including it
imu_offsets_hist = np.zeros((NUM_SENSORS, HISTORY_LENGTH), dtype=np.float32)            # 'o'

# IMU 1 / IMU 2 angles in degrees (roll as absolute value) and motion intensity ('i'), one entry
# per frame. IMU 1 and 2 are the sensors, not the head and leg rest.
imu1_roll_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
imu1_pitch_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
imu2_roll_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
imu2_pitch_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
imu_motion_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)

# IMU 1 and IMU 2 samples ('i'), one entry per sample
accel_x_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
accel_y_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
accel_z_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
gyro_x_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
gyro_y_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
gyro_z_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)

accel2_x_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
accel2_y_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
accel2_z_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
gyro2_x_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
gyro2_y_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)
gyro2_z_hist = np.zeros(HISTORY_LENGTH, dtype=np.float32)


# Written by the reader thread; the plotter starts and stops it
recorder = BedRecorder(NUM_SENSORS)


def refresh_available_ports():
    """Re-scans the serial ports, e.g. after the controller was plugged in."""
    global AVAILABLE_PORTS
    AVAILABLE_PORTS = auto_discover_serial_ports()


def _sync_fps(fps, dt):
    global data_fps, data_dt
    data_fps = fps
    data_dt = dt


class SimpleSerialReader(BaseOOBSerialReader):
    """Base reader that also feeds `recorder`.

    The simple mode sends s, c, i, o, b, r per frame, 'r' last. A frame row is written at 'r' when
    s, c, b and r (and o, once the device has sent one) of the cycle all arrived, so a row never
    mixes values of two frames; a cycle with a dropped frame is skipped and logged. The IMU samples
    of every 'i' frame are timestamped on their own grid (ImuClock), recording or not, so the grid
    has settled when a recording starts.
    """

    CYCLE_FRAMES = {'s', 'c', 'b', 'r'}

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.imu_clocks = (ImuClock(), ImuClock())
        self._cycle = set()
        self._cycles = 0
        self._has_imu_offsets = False

    def get_recording_dispatch_map(self):
        """The base dispatch map, with every handler reporting its frame to _frame_handled()."""
        def tracked(frame_type, handler):
            def handle(payload):
                result = handler(payload)
                self._frame_handled(frame_type)
                return result
            return handle
        return {frame_type: tracked(frame_type, handler)
                for frame_type, handler in self.get_base_dispatch_map().items()}

    def _frame_handled(self, frame_type):
        now = time.time()
        self._cycle.add(frame_type)
        if frame_type == 'o':
            self._has_imu_offsets = True
        elif frame_type == 'i':
            timed = [(t, imu, sample)
                     for imu, (clock, samples) in enumerate(zip(self.imu_clocks, self.last_imu_samples), start=1)
                     for t, sample in clock.add(now, samples)]
            if recorder.is_recording:
                recorder.write_imu(timed)
        elif frame_type == 'r':
            self._end_cycle(now)

    def _end_cycle(self, now):
        required = self.CYCLE_FRAMES | ({'o'} if self._has_imu_offsets else set())
        missing = required - self._cycle
        self._cycle = set()
        self._cycles += 1
        # The first cycle after connecting usually starts mid-frame
        if self._cycles == 1:
            return
        if self._cycles == 2 and not self._has_imu_offsets:
            self._emit_text("No IMU offsets ('o') from the device: the recorded baseline does not "
                            "include them - update the ESP firmware")
        if not recorder.is_recording:
            return
        if missing:
            self._emit_text(f"Recording: skipped a frame without {', '.join(sorted(missing))}")
            return
        recorder.write_frame(
            now,
            state_hist[-1],
            raw_sensor_hist[:, -1],
            calibrated_hist[:, -1],
            baseline_hist[:, -1] + imu_offsets_hist[:, -1],
            drift_hist[:, -1],
            (imu1_roll_hist[-1], imu1_pitch_hist[-1], imu2_roll_hist[-1], imu2_pitch_hist[-1]),
        )


def serial_reader(log_callback=None):
    """Thread target: reads current_serial_port until stop_serial_event is set.

    `log_callback(line)` receives every text line the device prints.
    """
    buffers = {
        'state_hist': state_hist,
        'calibrated_hist': calibrated_hist,
        'raw_thresh_hist': raw_thresh_hist,
        'raw_sensor_hist': raw_sensor_hist,
        'baseline_hist': baseline_hist,
        'drift_hist': drift_hist,
        'imu_offsets_hist': imu_offsets_hist,
        'imu1_roll_hist': imu1_roll_hist,
        'imu1_pitch_hist': imu1_pitch_hist,
        'imu2_roll_hist': imu2_roll_hist,
        'imu2_pitch_hist': imu2_pitch_hist,
        'imu_motion_hist': imu_motion_hist,
        'accel_x_hist': accel_x_hist,
        'accel_y_hist': accel_y_hist,
        'accel_z_hist': accel_z_hist,
        'gyro_x_hist': gyro_x_hist,
        'gyro_y_hist': gyro_y_hist,
        'gyro_z_hist': gyro_z_hist,
        'accel2_x_hist': accel2_x_hist,
        'accel2_y_hist': accel2_y_hist,
        'accel2_z_hist': accel2_z_hist,
        'gyro2_x_hist': gyro2_x_hist,
        'gyro2_y_hist': gyro2_y_hist,
        'gyro2_z_hist': gyro2_z_hist,
    }

    reader = SimpleSerialReader(
        port=current_serial_port,
        baud_rate=BAUD_RATE,
        num_sensors=NUM_SENSORS,
        stop_event=stop_serial_event,
        pause_event=pause_serial_event,
        command_queue=command_queue,
        new_data_event=new_data_event,
        buffers=buffers,
        baseline_offset=BASELINE_OFFSET,
        fps_callback=_sync_fps,
        log_callback=log_callback
    )

    # The unified base handlers (r, b, c, i, s, o); every other frame type is skipped
    reader.run(debug_mode='simple', dispatch_map=reader.get_recording_dispatch_map())