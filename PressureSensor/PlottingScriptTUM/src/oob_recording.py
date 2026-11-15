"""Recording of the simple debug mode, written by the serial thread (no Qt).

A recording is two CSV files:
    bed_recording_<start>.csv      one row per frame cycle (10 Hz): bed state, per pixel raw,
                                   calibrated, baseline and drift, and the IMU angles. The baseline
                                   includes the IMU offset, so Calibrated = Raw - Baseline - Drift - 10
                                   (Config::BASELINE_OFFSET) holds in every row.
    bed_recording_<start>_imu.csv  every IMU sample (12.5 Hz per IMU), on its own time grid, see
                                   ImuClock.
Timestamps are local wall-clock time, '%Y-%m-%d %H:%M:%S.%f'. Values are the device's float32
values in their shortest exact form, so the identity above holds to float32 rounding.
"""
import csv
import os
import threading
from collections import deque
from datetime import datetime
from os import path

import numpy as np

# Config::IMU_FPS: the LSM6 output data rate the STM samples both IMUs at
IMU_RATE_HZ = 12.5
# Config::BASELINE_OFFSET, subtracted in every calibrated value
BASELINE_OFFSET = 10

TIMESTAMP_FORMAT = '%Y-%m-%d %H:%M:%S.%f'

IMU_SAMPLE_COLUMNS = ["Accel_X", "Accel_Y", "Accel_Z", "Gyro_X", "Gyro_Y", "Gyro_Z"]


def format_timestamp(t):
    return datetime.fromtimestamp(t).strftime(TIMESTAMP_FORMAT)


class ImuClock:
    """Timestamps for the samples of one IMU on its own 12.5 Hz grid.

    The samples are measured at 12.5 Hz but reach the host bundled with the 10 Hz frames, usually one
    and sometimes two per frame, so the arrival time of a frame says little about when each of its
    samples was taken. Sample n of a grid gets t0 + n * period instead:
      period  1 / 12.5 s at first, then the least-squares slope of arrival time over sample index
              once RATE_FIT_MIN_S of data are in: the IMU runs on its own oscillator, and a fixed
              nominal period would slowly drift away from the host clock (and the pixel frames)
      t0      the lower envelope of arrival - n * period over the last WINDOW_S: the newest sample
              of a frame cannot have been taken after the frame arrived, and the frames that waited
              least pin the grid down; frames delayed by the host or USB do not move it
    The samples of the first SETTLE_S of a grid are held back until the envelope has seen a few
    frames, so the first timestamps do not have to be corrected afterwards. A pause of more than
    GAP_S between frames with samples (restart, lost connection) starts a new grid. Timestamps never
    decrease and never lie after the arrival of their frame.
    """

    WINDOW_S = 10.0
    SETTLE_S = 2.0
    RATE_FIT_MIN_S = 5.0
    GAP_S = 2.0
    # Sanity bound for the fitted period, relative to the nominal one
    MAX_RATE_DEVIATION = 0.1

    def __init__(self, rate_hz=IMU_RATE_HZ):
        self.nominal_period = 1.0 / rate_hz
        self._last_time = None
        self._reset()

    def _reset(self):
        self.period = self.nominal_period
        self._next_index = 0
        self._grid_start = None
        self._last_arrival = None
        self._window = deque()  # (arrival, index of the frame's newest sample)
        self._pending = []      # (index, sample) not yet timestamped
        # Running least-squares fit of arrival (relative to the grid start) over sample index
        self._fit_count = 0
        self._mean_index = 0.0
        self._mean_arrival = 0.0
        self._m_index_index = 0.0
        self._m_index_arrival = 0.0

    def add(self, arrival, samples):
        """Takes the samples of a frame that arrived at `arrival` (s, time.time()).

        Returns the (timestamp, sample) pairs that are ready, oldest first - possibly from earlier
        frames, possibly none yet.
        """
        if not samples:
            return []
        ready = []
        if self._last_arrival is not None and arrival - self._last_arrival > self.GAP_S:
            ready = self._release()
            self._reset()
        self._last_arrival = arrival
        if self._grid_start is None:
            self._grid_start = arrival

        first = self._next_index
        newest = first + len(samples) - 1
        self._next_index = newest + 1
        self._fit_period(arrival - self._grid_start, newest)

        self._window.append((arrival, newest))
        while self._window[0][0] < arrival - self.WINDOW_S:
            self._window.popleft()

        self._pending.extend(zip(range(first, newest + 1), samples))
        if arrival - self._grid_start >= self.SETTLE_S:
            ready += self._release()
        return ready

    def _fit_period(self, arrival, index):
        # Welford's update of the means and co-moments, stable over a whole night
        self._fit_count += 1
        d_index = index - self._mean_index
        self._mean_index += d_index / self._fit_count
        self._mean_arrival += (arrival - self._mean_arrival) / self._fit_count
        self._m_index_index += d_index * (index - self._mean_index)
        self._m_index_arrival += d_index * (arrival - self._mean_arrival)
        if arrival >= self.RATE_FIT_MIN_S and self._m_index_index > 0.0:
            slope = self._m_index_arrival / self._m_index_index
            low = self.nominal_period * (1.0 - self.MAX_RATE_DEVIATION)
            high = self.nominal_period * (1.0 + self.MAX_RATE_DEVIATION)
            self.period = min(max(slope, low), high)

    def _release(self):
        if not self._pending:
            return []
        t0 = min(arrival - index * self.period for arrival, index in self._window)
        ready = []
        for index, sample in self._pending:
            t = t0 + index * self.period
            if self._last_time is not None:
                t = max(t, self._last_time)
            self._last_time = t
            ready.append((t, sample))
        self._pending = []
        return ready


class BedRecorder:
    """Writes the two CSV files of a recording; start()/stop() from any thread, write_*() from the
    serial thread."""

    def __init__(self, num_sensors):
        self.num_sensors = num_sensors
        self._lock = threading.Lock()
        self._files = None
        self._frame_writer = None
        self._imu_writer = None
        self.frame_path = None
        self.imu_path = None
        self._pending_events = []

    @property
    def is_recording(self):
        return self._files is not None

    def mark_event(self, label: str):
        """Queue an event label (e.g. 'PUSH_START', 'LANDED_FLOOR', 'SYNC_TAP') to be stamped on the next recorded frame row."""
        with self._lock:
            if self._files is not None and label:
                self._pending_events.append(str(label))

    def frame_headers(self):
        headers = ["Timestamp", "Bed_State"]
        for i in range(self.num_sensors):
            headers.extend([f"S{i}_Raw", f"S{i}_Calibrated", f"S{i}_Baseline", f"S{i}_Drift"])
        # Degrees; roll as absolute value, as the plotter shows it
        headers.extend(["IMU1_Roll", "IMU1_Pitch", "IMU2_Roll", "IMU2_Pitch", "Event"])
        return headers

    @staticmethod
    def imu_headers():
        # Accel in m/s², gyro in rad/s
        return ["Timestamp", "IMU"] + IMU_SAMPLE_COLUMNS

    def start(self, directory):
        """Opens a new recording in `directory`; returns the path of the frame file."""
        os.makedirs(directory, exist_ok=True)
        stem = path.join(directory, f"bed_recording_{datetime.now().strftime('%Y-%m-%d_%H-%M-%S')}")
        with self._lock:
            self._close()
            self.frame_path = f"{stem}.csv"
            self.imu_path = f"{stem}_imu.csv"
            frame_file = open(self.frame_path, 'w', newline='')
            imu_file = open(self.imu_path, 'w', newline='')
            self._files = (frame_file, imu_file)
            self._frame_writer = csv.writer(frame_file)
            self._imu_writer = csv.writer(imu_file)
            self._frame_writer.writerow(self.frame_headers())
            self._imu_writer.writerow(self.imu_headers())
        return self.frame_path

    def stop(self):
        with self._lock:
            self._close()

    def _close(self):
        if self._files is None:
            return
        for f in self._files:
            f.close()
        self._files = None
        self._frame_writer = None
        self._imu_writer = None
        self._pending_events.clear()

    def write_frame(self, t, state, raw, calibrated, baseline, drift, angles):
        """One frame cycle: per-pixel sequences, `baseline` including the IMU offset, `angles` =
        (IMU 1 roll, IMU 1 pitch, IMU 2 roll, IMU 2 pitch)."""
        columns = [np.asarray(values, dtype=np.float32) for values in (raw, calibrated, baseline, drift)]
        row = [format_timestamp(t), int(state)]
        for i in range(self.num_sensors):
            row.extend(values[i] for values in columns)
        row.extend(np.float32(a) for a in angles)
        with self._lock:
            if self._files is None:
                return
            ev_str = ";".join(self._pending_events) if self._pending_events else ""
            self._pending_events.clear()
            row.append(ev_str)
            self._frame_writer.writerow(row)
            # Once per frame keeps at most 0.1 s of data in the buffers if the tool is killed
            for f in self._files:
                f.flush()

    def write_imu(self, timed_samples):
        """`timed_samples`: (timestamp, IMU number, accel/gyro sextuple), written in time order.

        Each IMU's rows are in time order across the file; the two IMUs have grids of their own, so
        rows of IMU 1 and IMU 2 from neighbouring frames may interleave out of order.
        """
        if not timed_samples:
            return
        rows = [[format_timestamp(t), imu] + [np.float32(v) for v in sample]
                for t, imu, sample in sorted(timed_samples, key=lambda s: s[0])]
        with self._lock:
            if self._files is None:
                return
            self._imu_writer.writerows(rows)
