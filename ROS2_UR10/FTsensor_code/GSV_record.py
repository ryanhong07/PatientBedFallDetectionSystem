import csv
import os
import time
from datetime import datetime
from gsv86lib import gsv86

PORT = "/dev/ttyACM0"
BAUDRATE = 230400  # Match your GSV-86 baud rate
OUTPUT_DIR = "./output"
delta_t = 5.0  # Recording duration in seconds


def read_six_channels(dev):
  """Returns [ch1..ch6] or None if no measurement frame is ready yet."""
  measurement = dev.ReadValue()
  if measurement is None or getattr(measurement, "data", None) is None:
    return None

  getters = [
      getattr(measurement, f"getChannel{i}", None) for i in range(1, 7)
  ]
  if not all(callable(g) for g in getters):
    raise AttributeError(
        "Could not find getChannel1..getChannel6 on measurement object. "
        f"Available attributes: {[a for a in dir(measurement) if not a.startswith('_')]}"
    )

  try:
    return [g() for g in getters]
  except TypeError:
    # Happens if self.data or a channel entry inside self.data is None
    return None


if __name__ == "__main__":
  os.makedirs(OUTPUT_DIR, exist_ok=True)
  timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
  csv_path = os.path.join(OUTPUT_DIR, f"six_axis_{timestamp_str}.csv")
  print(f"Recording six-axis data to {csv_path} for {delta_t}s...")
  
  dev1 = gsv86(PORT, BAUDRATE)
  try:
    dev1.StartTransmission()
    time.sleep(0.05)  # Brief moment for initial frames to arrive

    rows = []
    start_time = time.monotonic()
    while (time.monotonic() - start_time) < delta_t:
      elapsed = time.monotonic() - start_time
      ch_values = read_six_channels(dev1)
      if ch_values is not None:
        rows.append([elapsed, *ch_values])
      else:
        time.sleep(0.002)

    with open(csv_path, mode="w", newline="", encoding="utf-8") as f:
      writer = csv.writer(f)
      writer.writerow(["elapsed_s", "ch1", "ch2", "ch3", "ch4", "ch5", "ch6"])
      writer.writerows(rows)

    print(f"Recorded {len(rows)} samples over {delta_t}s to {csv_path}")
  finally:
    try:
      dev1.stopCSVrecording()
      print("Stopped CSV recording on GSV-86 device.")
    except Exception:
      pass
    dev1 = None