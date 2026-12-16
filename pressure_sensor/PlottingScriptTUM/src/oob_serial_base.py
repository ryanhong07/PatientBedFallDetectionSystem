"""Shared core of the USB debug-stream readers (see docs/serialDebugProtocol.md).

FrameParser splits the byte stream into CRC-checked frames and text log lines. BaseOOBSerialReader
owns the port: it requests a debug output mode on connect, forwards queued commands, and dispatches
each frame to the handler subscribed to its type. The handler modules build on it:

    oob_serial_handler_raw       r (w, x, y skipped)        ("debug raw", oob_plotter_raw.py)
    oob_serial_handler_simple    r, b, c, i, s, o           ("debug simple")
    oob_serial_handler_extended  r, b, c, i, s, o, a, g, m, k  ("debug extended")
"""
import atexit
import time
import threading
import queue
import struct
import os
import sys
import weakref


def _load_pyserial():
    try:
        import serial as serial_module
        if hasattr(serial_module, "Serial"):
            return serial_module
    except ImportError:
        pass

    sys.modules.pop("serial", None)
    for path in ("/usr/lib/python3/dist-packages", "/usr/local/lib/python3/dist-packages"):
        if os.path.exists(os.path.join(path, "serial", "serialutil.py")):
            sys.path.insert(0, path)
            break

    import serial as serial_module
    if not hasattr(serial_module, "Serial"):
        raise ImportError("pyserial is required; the installed 'serial' package is not pyserial")
    return serial_module


serial = _load_pyserial()
from serial.tools import list_ports


def auto_discover_serial_ports():
    ports = list(list_ports.comports())
    valid_ports = []

    for p in ports:
        desc = (p.description or "").lower()
        dev = (p.device or "").lower()
        mfr = (getattr(p, "manufacturer", "") or "").lower()

        # Skip Bluetooth ports and Infineon Radar SDK USB CDC devices (VID 0x058B)
        if any(b in desc or b in dev for b in ["bluetooth", "incoming", "bthnum"]):
            continue
        if getattr(p, "vid", None) == 0x058B or "infineon" in mfr or "ifx" in desc:
            continue
        if sys.platform.startswith('darwin') and dev.startswith('/dev/cu.'):
            continue

        is_usb_serial = "serial" in desc or "usbmodem" in desc or "usbserial" in desc
        is_valid_pattern = any(x in dev for x in ["ttyacm", "ttyusb", "tty.usbmodem", "tty.usbserial", "com"])

        if is_usb_serial or is_valid_pattern:
            valid_ports.append(p.device)

    if valid_ports:
        return valid_ports

    if sys.platform.startswith('win'):
        return ["COM3"]
    elif sys.platform.startswith('darwin'):
        return ["/dev/tty.usbmodem101"]
    else:
        return ["/dev/ttyACM0", "/dev/ttyACM1"]


def push_1d(arr, val):
    """Appends `val` to a history buffer in place, dropping the oldest sample."""
    arr[:-1] = arr[1:]
    arr[-1] = val


def crc16_ccitt_false(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final xor.

    Must stay identical to DebugFrame::crc16() in the firmware. Check vector: b"123456789" -> 0x29B1.
    """
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class FrameParser:
    """Incremental parser for the framed debug stream (see ESPFirmware/include/DebugFrame.hpp).

        +--------+--------+------+----------+-------------+----------+
        |  0xAB  |  0xCD  | type | len (LE) |   payload   | crc (LE) |
        +--------+--------+------+----------+-------------+----------+

    Everything that is not inside a valid frame is text - log lines - and comes back as such, so the
    two share one link without either being able to be mistaken for the other. Both magic bytes are
    >= 0x80 and therefore cannot occur in ASCII log output at all, and the CRC catches the remaining
    case: a magic that appears by chance inside binary the parser is out of step with.
    """

    MAGIC = b'\xab\xcd'
    HEADER_SIZE = 5
    TRAILER_SIZE = 2
    # Matches DebugMessenger::FRAME_BUFFER_SIZE, so a length that could not have been produced is
    # rejected immediately instead of making the parser wait for bytes that will never come.
    MAX_PAYLOAD = 1024

    # A "line" longer than this is not a log line, so the text buffer is dropped rather than grown
    # without bound - which is what binary that never happens to contain 0x0A would otherwise do.
    MAX_TEXT_LINE = 4096

    def __init__(self):
        self._buffer = bytearray()
        self._text = bytearray()
        self._resyncing = False
        self.frames_ok = 0
        self.frames_bad = 0
        self.bytes_discarded = 0

    def feed(self, data):
        """Consumes raw bytes, returns a list of ('frame', type_char, payload) / ('text', line)."""
        self._buffer.extend(data)
        out = []

        while True:
            index = self._buffer.find(self.MAGIC)

            if index < 0:
                # No frame start in sight. Everything is text, except a trailing 0xAB that might be
                # the first half of a magic split across two reads.
                keep = 1 if self._buffer[-1:] == self.MAGIC[:1] else 0
                if len(self._buffer) > keep:
                    self._take(len(self._buffer) - keep, out)
                break

            if index > 0:
                self._take(index, out)
            self._resyncing = False  # at a fresh candidate

            if len(self._buffer) < self.HEADER_SIZE:
                break  # header still incomplete

            length = self._buffer[3] | (self._buffer[4] << 8)
            if length > self.MAX_PAYLOAD:
                self._reject()  # a length no firmware could have produced
                continue

            total = self.HEADER_SIZE + length + self.TRAILER_SIZE
            if len(self._buffer) < total:
                break  # payload still incomplete

            body_end = self.HEADER_SIZE + length
            expected = self._buffer[body_end] | (self._buffer[body_end + 1] << 8)
            if crc16_ccitt_false(self._buffer[2:body_end]) != expected:
                self._reject()
                continue

            out.append(('frame', chr(self._buffer[2]), bytes(self._buffer[self.HEADER_SIZE:body_end])))
            del self._buffer[:total]
            self.frames_ok += 1

        return out

    def _reject(self):
        """Discards a failed frame candidate and resumes scanning one byte later.

        Everything up to the next magic is then thrown away instead of being reported as text: both
        magic bytes are >= 0x80, so a candidate can only have started inside binary, and printing
        that binary to the log view is how a desynchronised stream used to announce itself.
        """
        self.frames_bad += 1
        self._resyncing = True
        del self._buffer[:1]

    def _take(self, count, out):
        """Moves `count` leading bytes out of the buffer, as text or as discarded resync garbage."""
        chunk = self._buffer[:count]
        del self._buffer[:count]
        if self._resyncing:
            self.bytes_discarded += count
            return
        self._text.extend(chunk)
        if len(self._text) > self.MAX_TEXT_LINE:
            self.bytes_discarded += len(self._text)
            self._text.clear()
            return
        while True:
            newline = self._text.find(b'\n')
            if newline < 0:
                break
            raw = bytes(self._text[:newline])
            del self._text[:newline + 1]
            if not self._is_text(raw):
                self.bytes_discarded += len(raw)
                continue
            line = raw.decode('utf-8', errors='replace').strip()
            if line:
                out.append(('text', line, None))

    @staticmethod
    def _is_text(raw):
        """A log line is overwhelmingly printable; a fragment of a frame is not.

        This is the safety net for the one case the magic cannot cover: connecting mid-frame, where
        the bytes before the first magic are binary but nothing has failed a CRC yet.
        """
        if not raw:
            return False
        printable = sum(1 for byte in raw if 0x20 <= byte <= 0x7E or byte in (0x09, 0x0D))
        return printable >= len(raw) * 0.8


# Frame rate assumed until the first frames have been timed - the firmware's default (Config FPS),
# so the smoothed rate starts where it will settle instead of converging from elsewhere.
DEFAULT_FPS = 10.0

# Sent when a reader stops, so the device does not keep streaming to a closed tool.
DEBUG_OFF_COMMAND = b"debug off\n"

# Logged by the firmware (ESP_LOGI in the DebugMessenger constructor) whenever its debug interface
# starts, i.e. after every ESP restart; the output mode is off again at that point. The full line is
# "I (<ms>) DebugMessenger: serial debug messenger ready", so only the tag and text are matched.
BOOT_MARKER = "DebugMessenger: serial debug messenger ready"

# Fallback for a missed boot marker: with no valid frame for this long, the mode command is sent
# again. Well above the frame interval at the lowest frame rate (1 fps).
FRAME_SILENCE_TIMEOUT_S = 10.0
# Faster initial retry when no valid frame has arrived yet after connecting (e.g. if stray bytes
# in the ESP32 RX buffer corrupted the first mode command into "Unknown command: ...").
INITIAL_FRAME_TIMEOUT_S = 1.5

# Readers with a port open. The reader threads are daemons and are killed at interpreter exit
# without ever seeing their stop event, so the exit hook below sends "debug off" for them.
_active_readers = weakref.WeakSet()


@atexit.register
def _stop_debug_output_at_exit():
    for reader in list(_active_readers):
        reader.stop_debug_output()


class BaseOOBSerialReader:
    """Serial reader with the connection logic and the common handlers (r, b, c, i, s, o).

    `buffers` maps history names to the NumPy arrays the handlers push into; a handler only needs
    the buffers of the frames it is subscribed to. `baseline_offset` must match
    Config::BASELINE_OFFSET, as it is added to the baseline for `raw_thresh_hist`.
    `fps_callback(fps, dt)` reports the smoothed 'r' frame rate, `log_callback(line)` every text
    line from the device (it is also printed).
    """

    def __init__(self, port, baud_rate, num_sensors, stop_event, pause_event,
                 command_queue, new_data_event, buffers, baseline_offset=10,
                 fps_callback=None, log_callback=None):
        self.port = port
        self.baud_rate = baud_rate
        self.num_sensors = num_sensors
        self.stop_event = stop_event
        self.pause_event = pause_event
        self.command_queue = command_queue
        self.new_data_event = new_data_event
        self.buffers = buffers
        self.baseline_offset = baseline_offset
        self.fps_callback = fps_callback
        self.log_callback = log_callback

        # The open port, and a lock so the exit hook cannot interleave with a command write.
        self._ser = None
        self._write_lock = threading.Lock()

        self.data_dt = 1.0 / DEFAULT_FPS
        self.data_fps = DEFAULT_FPS
        self.fps_smoothing = 0.98
        self.last_frame_time = None

        self.imu_angles_initialized = False
        self.imu1_initialized = False
        self.imu2_initialized = False
        self.last_imu_samples = ([], [])

    def update_fps(self):
        """Updates the exponentially smoothed frame interval; called once per 'r' frame."""
        now = time.perf_counter()
        if self.last_frame_time is not None:
            dt = now - self.last_frame_time
            if dt > 0:
                self.data_dt = (self.data_dt * self.fps_smoothing) + (dt * (1.0 - self.fps_smoothing))
                self.data_fps = 1.0 / self.data_dt
        self.last_frame_time = now

        # Real-time synchronization callback for module-level variables
        if self.fps_callback:
            self.fps_callback(self.data_fps, self.data_dt)

    # =========================================================================
    # UNIFIED COMMON FRAME HANDLERS
    # =========================================================================
    # Every handler receives the complete payload of one CRC-checked frame. Its length comes from
    # the frame header, so no handler needs to know how many bytes to read - a payload that does not
    # match the layout a handler expects raises struct.error and the frame is dropped by run().

    def handle_r(self, payload):
        """Raw pixel values ('r'): 20 x float32, STM frame value / 256. Also clocks the FPS."""
        self.update_fps()

        raw_values = struct.unpack('<' + 'f' * self.num_sensors, payload)
        raw_sensor_hist = self.buffers['raw_sensor_hist']
        for i in range(self.num_sensors):
            push_1d(raw_sensor_hist[i], raw_values[i])

        return True

    def handle_b(self, payload):
        """Baselines and drift ('b'): 20 x float32 each, sent every frame.

        Also derives `raw_thresh_hist` (baseline + offset + IMU offset) when the reader has it. The
        IMU offset is the per-pixel one from the 'o' frame if the reader has it, else the row offset
        from the 'a' frame; both modes send 'o' (and extended 'a') before 'b'.
        """
        unpacked = struct.unpack('<' + 'f' * self.num_sensors * 2, payload)
        baselines = unpacked[:self.num_sensors]
        drift = unpacked[self.num_sensors:]

        baseline_hist = self.buffers['baseline_hist']
        drift_hist = self.buffers['drift_hist']
        raw_thresh_hist = self.buffers.get('raw_thresh_hist')

        for i in range(self.num_sensors):
            push_1d(baseline_hist[i], baselines[i])
            push_1d(drift_hist[i], drift[i])

            if raw_thresh_hist is None:
                continue

            raw_threshold = baselines[i] + self.baseline_offset

            # Prefer the per-pixel IMU offset ('o'); the row offset is only its upper bound
            row = i % 5
            if 'imu_offsets_hist' in self.buffers:
                raw_threshold += self.buffers['imu_offsets_hist'][i][-1]
            elif row == 1 and 'row_1_imu_offsets_hist' in self.buffers:
                raw_threshold += self.buffers['row_1_imu_offsets_hist'][-1]
            elif row == 2 and 'row_2_imu_offsets_hist' in self.buffers:
                raw_threshold += self.buffers['row_2_imu_offsets_hist'][-1]
            elif row == 3 and 'row_3_imu_offsets_hist' in self.buffers:
                raw_threshold += self.buffers['row_3_imu_offsets_hist'][-1]

            push_1d(raw_thresh_hist[i], raw_threshold)

        return True

    def handle_c(self, payload):
        """Calibrated pixel values ('c'): 20 x float32, raw - baseline - drift - IMU offset - offset."""
        current_calibrated = struct.unpack('<' + 'f' * self.num_sensors, payload)
        calibrated_hist = self.buffers['calibrated_hist']
        for i in range(self.num_sensors):
            push_1d(calibrated_hist[i], current_calibrated[i])

        return True

    def handle_o(self, payload):
        """Per-pixel IMU offsets ('o'): 20 x float32, as subtracted in the calibrated value."""
        values = struct.unpack('<' + 'f' * self.num_sensors, payload)
        imu_offsets_hist = self.buffers['imu_offsets_hist']
        for i in range(self.num_sensors):
            push_1d(imu_offsets_hist[i], values[i])
        return True

    def handle_i(self, payload):
        """IMU telemetry packet ('i').

        IMU 1 roll/pitch, IMU 2 roll/pitch (degrees) and the motion value, then each IMU's samples
        as a count byte followed by that many accel/gyro sextuples - the only variable-length
        payload in the protocol. IMU 1 and 2 are the sensors, independent of the rest they sit on.
        The samples of this frame are kept in `last_imu_samples` (IMU 1 list, IMU 2 list).
        """
        unpacked = struct.unpack_from('<fffffB', payload)
        offset = struct.calcsize('<fffffB')

        if not self.imu_angles_initialized:
            self.buffers['imu1_roll_hist'][:] = abs(unpacked[0])
            self.buffers['imu1_pitch_hist'][:] = unpacked[1]
            self.buffers['imu2_roll_hist'][:] = abs(unpacked[2])
            self.buffers['imu2_pitch_hist'][:] = unpacked[3]
            self.buffers['imu_motion_hist'][:] = unpacked[4] * 1000
            self.imu_angles_initialized = True
        else:
            push_1d(self.buffers['imu1_roll_hist'], abs(unpacked[0]))
            push_1d(self.buffers['imu1_pitch_hist'], unpacked[1])
            push_1d(self.buffers['imu2_roll_hist'], abs(unpacked[2]))
            push_1d(self.buffers['imu2_pitch_hist'], unpacked[3])
            push_1d(self.buffers['imu_motion_hist'], unpacked[4] * 1000)

        imu1_samples, offset = self._unpack_imu_samples(payload, offset, unpacked[5])
        for sample in imu1_samples:
            if not self.imu1_initialized:
                self.buffers['accel_x_hist'][:] = sample[0]
                self.buffers['accel_y_hist'][:] = sample[1]
                self.buffers['accel_z_hist'][:] = sample[2]
                self.buffers['gyro_x_hist'][:] = sample[3]
                self.buffers['gyro_y_hist'][:] = sample[4]
                self.buffers['gyro_z_hist'][:] = sample[5]
                self.imu1_initialized = True
            else:
                push_1d(self.buffers['accel_x_hist'], sample[0])
                push_1d(self.buffers['accel_y_hist'], sample[1])
                push_1d(self.buffers['accel_z_hist'], sample[2])
                push_1d(self.buffers['gyro_x_hist'], sample[3])
                push_1d(self.buffers['gyro_y_hist'], sample[4])
                push_1d(self.buffers['gyro_z_hist'], sample[5])

        self.last_imu_samples = (imu1_samples, [])
        if offset >= len(payload):
            return True

        imu2_size = payload[offset]
        imu2_samples, _ = self._unpack_imu_samples(payload, offset + 1, imu2_size)
        self.last_imu_samples = (imu1_samples, imu2_samples)
        for sample in imu2_samples:
            if not self.imu2_initialized:
                self.buffers['accel2_x_hist'][:] = sample[0]
                self.buffers['accel2_y_hist'][:] = sample[1]
                self.buffers['accel2_z_hist'][:] = sample[2]
                self.buffers['gyro2_x_hist'][:] = sample[3]
                self.buffers['gyro2_y_hist'][:] = sample[4]
                self.buffers['gyro2_z_hist'][:] = sample[5]
                self.imu2_initialized = True
            else:
                push_1d(self.buffers['accel2_x_hist'], sample[0])
                push_1d(self.buffers['accel2_y_hist'], sample[1])
                push_1d(self.buffers['accel2_z_hist'], sample[2])
                push_1d(self.buffers['gyro2_x_hist'], sample[3])
                push_1d(self.buffers['gyro2_y_hist'], sample[4])
                push_1d(self.buffers['gyro2_z_hist'], sample[5])

        return True

    @staticmethod
    def _unpack_imu_samples(payload, offset, count):
        """Unpacks `count` accel/gyro sextuples starting at `offset`; returns them and the new offset."""
        sample_size = struct.calcsize('<ffffff')
        samples = [struct.unpack_from('<ffffff', payload, offset + n * sample_size) for n in range(count)]
        return samples, offset + count * sample_size

    def handle_s(self, payload):
        """Bed state ('s'): uint8, 0 empty, 1 sitting, 2 lying, 3 starting."""
        push_1d(self.buffers['state_hist'], struct.unpack('<B', payload)[0])
        return True

    def get_base_dispatch_map(self):
        """Frame type -> handler for the common frames of the simple mode."""
        return {
            'r': self.handle_r,
            'b': self.handle_b,
            'c': self.handle_c,
            'i': self.handle_i,
            's': self.handle_s,
            'o': self.handle_o,
        }

    def _pump_commands(self, ser):
        """Writes every queued command (a text line ending in newline) to the device."""
        while not self.command_queue.empty():
            try:
                cmd = self.command_queue.get_nowait()
            except queue.Empty:
                break
            self._write(ser, cmd.encode('utf-8'))

    def _write(self, ser, data):
        with self._write_lock:
            ser.write(data)
            ser.flush()

    def stop_debug_output(self):
        """Best effort "debug off" on the open port; called on stop and at interpreter exit."""
        ser = self._ser
        if ser is None:
            return
        try:
            if ser.is_open:
                self._write(ser, DEBUG_OFF_COMMAND)
        except Exception:
            pass  # the port is already gone - nothing left to switch off

    def _emit_text(self, line):
        """Prints a device log line and forwards it to the log callback."""
        print(line)
        if self.log_callback:
            self.log_callback(line)

    def run(self, debug_mode='simple', dispatch_map=None, retry=True):
        """Reads the device stream until stopped.

        `debug_mode` is the firmware output mode requested on connect ('raw', 'simple' or
        'extended'), and `dispatch_map` maps a frame type to its handler. Frames of any other type
        are skipped - the length in their header is all that is needed to step over them. When the
        stop event ends the reader, it sends "debug off" before closing the port. With `retry` the
        port is reopened every 2 s after an error or disconnect; without it the reader returns.
        """
        if dispatch_map is None:
            dispatch_map = self.get_base_dispatch_map()

        # Leading newline flushes any stray partial bytes left in the ESP32's RX line buffer so
        # `debug simple` cannot be concatenated onto leftover characters (e.g. "bdebug").
        mode_command = f"\ndebug {debug_mode}\n".encode('utf-8')

        while not self.stop_event.is_set():
            try:
                # The short timeout lets the loop notice the stop event quickly, so a restarting
                # plotter's join() returns before the new reader sends its mode command - otherwise
                # the old reader's "debug off" could arrive after it.
                with serial.Serial(self.port, self.baud_rate, timeout=0.1) as ser:
                    self._ser = ser
                    _active_readers.add(self)
                    try:
                        self._write(ser, mode_command)
                        self._read_loop(ser, dispatch_map, mode_command)
                    finally:
                        if self.stop_event.is_set():
                            self.stop_debug_output()
                        _active_readers.discard(self)
                        self._ser = None

            except Exception as e:
                if not self.stop_event.is_set():
                    msg = f"Serial reader error: {e}"
                    if self.log_callback:
                        self.log_callback(msg)
                    else:
                        print(msg)
                    if not retry:
                        return
                    time.sleep(2)
                continue
            if not retry:
                return

    def _read_loop(self, ser, dispatch_map, mode_command):
        """Reads chunks until stopped or disconnected; sets new_data_event after handled frames.

        Re-sends `mode_command` when the device reports a restart (BOOT_MARKER), or when no valid
        frame has arrived for FRAME_SILENCE_TIMEOUT_S - a restart without a visible marker, or a
        mode command that got lost.
        """
        parser = FrameParser()
        last_frame_time = time.monotonic()

        while not self.stop_event.is_set():
            if self.pause_event.is_set():
                time.sleep(0.05)
                last_frame_time = time.monotonic()  # a pause is not device silence
                continue

            frames_before = parser.frames_ok

            self._pump_commands(ser)

            if not ser.is_open:
                break

            # Blocks up to the port timeout when idle, and drains in bulk when the device is
            # streaming, rather than paying a syscall per byte.
            chunk = ser.read(max(1, min(ser.in_waiting, 4096)))
            events = parser.feed(chunk) if chunk else []

            now = time.monotonic()
            timeout_s = INITIAL_FRAME_TIMEOUT_S if parser.frames_ok == 0 else FRAME_SILENCE_TIMEOUT_S
            if parser.frames_ok != frames_before:
                last_frame_time = now
            elif now - last_frame_time > timeout_s:
                self._emit_text(f"No debug frames for {timeout_s:g} s - "
                                f"re-sending '{mode_command.decode().strip()}'")
                self._write(ser, mode_command)
                last_frame_time = now

            data_parsed = False
            for kind, value, payload in events:
                if kind == 'text':
                    self._emit_text(value)
                    if BOOT_MARKER in value:
                        self._emit_text(f"Device restarted - re-sending '{mode_command.decode().strip()}'")
                        self._write(ser, mode_command)
                        last_frame_time = time.monotonic()
                    elif parser.frames_ok == 0 and "Unknown command:" in value:
                        self._emit_text(f"Command rejected before stream started - re-sending '{mode_command.decode().strip()}'")
                        self._write(ser, mode_command)
                        last_frame_time = time.monotonic()
                    continue

                handler = dispatch_map.get(value)
                if handler is None:
                    continue  # a packet type this reader does not subscribe to
                try:
                    if handler(payload):
                        data_parsed = True
                except struct.error as e:
                    # The CRC passed, so the payload is what the firmware sent - just not the
                    # layout this tool expects, which means the two are out of step.
                    self._emit_text(f"Dropped '{value}' frame ({len(payload)} bytes): {e}")

            if data_parsed:
                self.new_data_event.set()
