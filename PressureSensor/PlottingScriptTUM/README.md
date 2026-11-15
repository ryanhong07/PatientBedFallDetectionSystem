# OOB live plotter

Live view and recording of the Out-of-Bed controller's data over USB.

## Requirements

- Python 3.9 or newer (Windows: installer from python.org; Linux: `python3` and `python3-venv`)
- an internet connection on the first start
- the controller connected by USB

## Start

| | Windows | Linux |
|---|---|---|
| Start | double-click `start_plotter.bat` | `./start_plotter.sh` |
| Update packages, then start | `update_plotter.bat` | `./update_plotter.sh` |

The first start creates a virtual environment in `.venv` and installs numpy, PyQt5, pyqtgraph and
pyserial into it. Later starts only check them. To start from scratch, delete `.venv`.

## Keys in the plotter window

| Key | Action |
|---|---|
| `r` | Start / stop a recording |
| `m` | Pixel view: calibrated / raw / baseline / drift |
| `s` | Screenshot, saved in `plots/` |
| `p` | Next serial port |
| `x` | Pause the serial stream |
| `q` | Quit |

## Recordings

A recording consists of two CSV files in `recordings/`. Timestamps are local time,
`YYYY-MM-DD HH:MM:SS.ffffff`.

### `bed_recording_<start>.csv`: one row per frame (10 Hz)

| Column | Content |
|---|---|
| `Timestamp` | Arrival time of the frame |
| `Bed_State` | 0 empty, 1 sitting, 2 lying, 3 starting (no decision yet since boot) |
| `S<n>_Raw`, `S<n>_Calibrated`, `S<n>_Baseline`, `S<n>_Drift` | Per pixel n = 0 to 19 |
| `IMU1_Roll`, `IMU1_Pitch`, `IMU2_Roll`, `IMU2_Pitch` | Degrees, roll as absolute value |

Pixel n lies on strip `n // 5` (0 to 3) and in row `n % 5` (0 to 4, head end to foot end).
The baseline includes the IMU offset (the correction for raised head and leg rests), so every row
satisfies

```
S<n>_Calibrated = S<n>_Raw - S<n>_Baseline - S<n>_Drift - 10
```

A pixel counts as loaded when its calibrated value is above 0.

### `bed_recording_<start>_imu.csv`: every raw IMU sample (12.5 Hz per IMU)

| Column | Content |
|---|---|
| `Timestamp` | Sample time, see below |
| `IMU` | 1 or 2 |
| `Accel_X`, `Accel_Y`, `Accel_Z` | m/s² |
| `Gyro_X`, `Gyro_Y`, `Gyro_Z` | rad/s |

The IMUs are sampled at 12.5 Hz but arrive with the 10 Hz frames, usually one and sometimes two
samples per frame. Their timestamps are therefore recomputed on an even 12.5 Hz grid that follows
the arrival times of the frames, instead of using the time of the frame they arrived with. Each
IMU's rows are in time order; rows of IMU 1 and IMU 2 may interleave slightly out of order.

## Serial output format

This section is for anyone who wants to read the controller directly instead of using the plotter.
It covers only what the plotter uses. `src/oob_serial_base.py` is a working reference
implementation (`FrameParser`, `BaseOOBSerialReader`).

### Connection

- Open the controller's USB serial port at 115200 baud, 8N1.
- Debug output is off after every boot. Send `debug simple\n` to enable it and `debug off\n` when
  you stop reading.
- The device sends text log lines and binary frames on the same stream.
- After a restart of the controller, the output is off again, and the device logs a line that
  contains `DebugMessenger: serial debug messenger ready`. Send `debug simple` again when you see
  it, and also when no valid frame has arrived for a few seconds.

### Frames

```
+--------+--------+--------+----------+-------------------+----------+
|  0xAB  |  0xCD  |  type  | len (LE) |      payload      | crc (LE) |
+--------+--------+--------+----------+-------------------+----------+
    1        1        1         2              len              2      bytes
```

- **Byte order:** all values are little-endian, `float32` is IEEE 754 single precision, and there
  is no padding.
- **Type:** an ASCII letter that names the payload layout.
- **CRC:** CRC-16/CCITT-FALSE over type, length and payload (not the magic bytes):

  ```python
  def crc16(data, crc=0xFFFF):
      for byte in data:
          crc ^= byte << 8
          for _ in range(8):
              crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
      return crc
  ```

- **Example:** bed state 2 is the frame `AB CD 73 01 00 02 1B 4A`.
- **Text:** everything outside a frame is text. Log lines end in `\n`.

To read the stream:

1. Search for `0xAB 0xCD`. The bytes before it are text.
2. Read the 5 header bytes. A `len` above 1024 is a false start.
3. Read the payload and the CRC, and check the CRC.
4. If the CRC is wrong, drop only the first byte and search again.
5. Skip frame types you don't need: `len` tells you where the next frame starts.

### Frames of `debug simple`

Each mattress frame (10 Hz by default) produces one group of frames in this order:
`s`, `c`, `i`, `o`, `b`, `r`. All values in a group belong to the same mattress frame, and `r` is
always last. Other types (for example the calibration wizard's `w`, `x` and `y`) can appear in the
stream and can be skipped.

| Type | Payload | Content |
|---|---|---|
| `s` | `uint8` | Bed state: 0 empty, 1 sitting, 2 lying, 3 starting |
| `c` | 20 x `float32` | Calibrated value per pixel |
| `i` | variable, see below | IMU angles and raw samples |
| `o` | 20 x `float32` | IMU offset per pixel |
| `b` | 20 x `float32` baseline, then 20 x `float32` drift | Per pixel |
| `r` | 20 x `float32` | Raw value per pixel, 0 to 256 |

The device computes

```
calibrated = raw - baseline - drift - imuOffset - 10
```

so the baseline in the recordings is `baseline + imuOffset`.

`i` payload:

| Offset | Type | Field |
|---:|---|---|
| 0 | 4 x `float32` | IMU 1 roll, IMU 1 pitch, IMU 2 roll, IMU 2 pitch (degrees) |
| 16 | `float32` | Motion intensity |
| 20 | `uint8` | n1: number of IMU 1 samples |
| 21 | n1 x 6 `float32` | IMU 1 samples: accel x, y, z (m/s²), gyro x, y, z (rad/s) |
| 21 + 24 x n1 | `uint8` | n2: number of IMU 2 samples |
| 22 + 24 x n1 | n2 x 6 `float32` | IMU 2 samples |

The samples are the ones the IMUs measured since the previous frame. The frame doesn't contain
their sample times.

### Minimal reader

```python
import struct, serial          # pip install pyserial
from oob_serial_base import FrameParser

with serial.Serial("/dev/ttyACM0", 115200, timeout=0.1) as port:   # Windows: "COM3"
    port.write(b"debug simple\n")
    parser = FrameParser()
    try:
        while True:
            for kind, value, payload in parser.feed(port.read(4096)):
                if kind == "text":
                    print("log:", value)
                elif value == "c":
                    calibrated = struct.unpack("<20f", payload)
                    print("calibrated pixel 0:", calibrated[0])
    finally:
        port.write(b"debug off\n")
```

Run it from `src/` (or put `src/` on the Python path) with the venv's Python, for example
`.venv/bin/python` on Linux or `.venv\Scripts\python.exe` on Windows.

### Useful commands

Commands are text lines ending in `\n`; the device answers with lines starting with `OK:` or
`ERROR:`.

| Command | Effect |
|---|---|
| `debug simple` / `debug off` | Turns the output on / off |
| `fps <n>` | Frame rate, frames per second (default 10) |
| `calibrate_flat` | Takes the current raw values as baseline and calibrates the IMUs; the bed must be flat and empty |
| `restart_esp` | Restarts the controller; the debug output is off afterwards |
