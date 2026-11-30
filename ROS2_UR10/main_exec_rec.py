"""
ee_poses are recorded relative to base_frame; so X moves in base frame, TCP changes in Z
"""

import csv
import os
import sys
import threading
import time
from datetime import datetime
import pandas as pd

from gsv86lib import gsv86
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from ur_dashboard_msgs.srv import IsProgramRunning, Load
from pathlib import Path

class RecordAndRunURP(Node):
    def __init__(
        self,
        urp_filename: str = "MRBE_team_project/force.urp",
        gsv_port: str = "/dev/ttyACM0",
        gsv_baudrate: int = 230400,
        output_dir: str = "./ROS2_UR10/output",
        rate_hz: float = 50.0,
        base_frame: str = "base_link",
        ee_frame: str = "tool0",
        poll_interval_sec: float = 0.2,
        start_timeout_sec: float = 10.0,
        max_run_timeout_sec: float = 300.0,
    ):
        super().__init__("record_and_run_urp")
        self.urp_filename = urp_filename
        self.gsv_port = gsv_port
        self.gsv_baudrate = gsv_baudrate
        self.output_dir = output_dir
        self.base_frame = base_frame
        self.ee_frame = ee_frame
        self.period = 1.0 / rate_hz
        self.poll_interval_sec = poll_interval_sec
        self.start_timeout_sec = start_timeout_sec
        self.max_run_timeout_sec = max_run_timeout_sec

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)

        self.load_client = self.create_client(Load, "/dashboard_client/load_program")
        self.play_client = self.create_client(Trigger, "/dashboard_client/play")
        self.program_running_client = self.create_client(
            IsProgramRunning, "/dashboard_client/program_running"
        )

        os.makedirs(self.output_dir, exist_ok=True)
        stamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.timestamp = stamp_str

        # UR EE pose CSV setup
        self.ee_pose_csv_path = os.path.join(
            self.output_dir, f"ee_pose_{stamp_str}.csv"
        )
        self.ee_pose_csv_file = open(self.ee_pose_csv_path, mode="w", newline="")
        self.ee_pose_writer = csv.writer(self.ee_pose_csv_file)
        self.ee_pose_writer.writerow(
            ["stamp_sec", "x", "y", "z", "qx", "qy", "qz", "qw"]
        )
        self.ee_pose_csv_file.flush()



        # GSV-86 6-channel CSV setup
        self.gsv_csv_path = os.path.join(
            self.output_dir, f"gsv_six_axis_{stamp_str}.csv"
        )
        self.gsv_csv_file = open(self.gsv_csv_path, mode="w", newline="", encoding="utf-8")
        self.gsv_writer = csv.writer(self.gsv_csv_file)
        self.gsv_writer.writerow(
            ["host_time_sec", "ch1", "ch2", "ch3", "ch4", "ch5", "ch6"]
        )
        self.gsv_csv_file.flush()

        self._gsv_dev = None
        self._gsv_lock = threading.Lock()

        self._stop_event = threading.Event()
        self._log_thread = threading.Thread(target=self._record_loop, daemon=True)
        self._gsv_thread = threading.Thread(target=self._gsv_record_loop, daemon=True)
        self.get_logger().info(f"Logging {self.base_frame} -> {self.ee_frame} to {self.ee_pose_csv_path}")
        self.get_logger().info(f"Logging GSV 6 channels to {self.gsv_csv_path}")

    def _init_gsv(self):
        with self._gsv_lock:
            if self._gsv_dev is None:
                self._gsv_dev = gsv86(self.gsv_port, self.gsv_baudrate)
                self._gsv_dev.StartTransmission()
                time.sleep(0.05)

    def _read_six_channels(self):
        with self._gsv_lock:
            if self._gsv_dev is None:
                return None
            measurement = self._gsv_dev.ReadValue()

        if measurement is None or getattr(measurement, "data", None) is None:
            return None

        getters = [
            getattr(measurement, f"getChannel{i}", None) for i in range(1, 7)
        ]
        if not all(callable(g) for g in getters):
            raise AttributeError(
                "Could not find getChannel1..getChannel6 on measurement object."
            )

        try:
            return [g() for g in getters]
        except TypeError:
            return None

    def start_recording(self):
        self._init_gsv()
        self._log_thread.start()
        self._gsv_thread.start()

    def _record_loop(self):
        next_tick = time.monotonic()
        while not self._stop_event.is_set():
            try:
                trans = self.tf_buffer.lookup_transform(
                    self.base_frame, self.ee_frame, rclpy.time.Time()
                )
                stamp = trans.header.stamp.sec + trans.header.stamp.nanosec * 1e-9
                t = trans.transform.translation
                q = trans.transform.rotation
                self.ee_pose_writer.writerow([f"{stamp:.6f}", t.x, t.y, t.z, q.x, q.y, q.z, q.w])
            except TransformException as ex:
                self.get_logger().warn(
                    f"Waiting for TF ({self.base_frame} -> {self.ee_frame}): {ex}",
                    throttle_duration_sec=2.0,
                )

            next_tick += self.period
            sleep_time = next_tick - time.monotonic()
            if sleep_time > 0:
                self._stop_event.wait(sleep_time)
            else:
                next_tick = time.monotonic()

    def _gsv_record_loop(self):
        t0 = time.monotonic()
        while not self._stop_event.is_set():
            try:
                ch_values = self._read_six_channels()
                if ch_values is not None:
                    now_rel = time.monotonic() - t0
                    self.gsv_writer.writerow([f"{now_rel:.6f}", *ch_values])
                else:
                    time.sleep(0.002)
            except Exception as ex:
                self.get_logger().warn(
                    f"GSV read error: {ex}",
                    throttle_duration_sec=2.0,
                )
                time.sleep(0.01)

    def _call_service_sync(self, client, request, srv_name: str, timeout_sec: float = 10.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError(f"Service {srv_name} not available after {timeout_sec}s")

        future = client.call_async(request)
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)

        if not future.done() or future.result() is None:
            raise RuntimeError(f"Service call to {srv_name} failed or timed out")
        return future.result()

    def _wait_for_tf(self, timeout_sec: float = 10.0):
        deadline = time.monotonic() + timeout_sec
        last_err = ""
        while time.monotonic() < deadline and not self._stop_event.is_set():
            try:
                self.tf_buffer.lookup_transform(
                    self.base_frame, self.ee_frame, rclpy.time.Time()
                )
                self.get_logger().info(f"TF available: {self.base_frame} -> {self.ee_frame}")
                return
            except TransformException as ex:
                last_err = str(ex)
                time.sleep(0.1)
        raise RuntimeError(
            f"Timed out waiting for TF {self.base_frame} -> {self.ee_frame}: {last_err}"
        )

    def _is_program_running(self) -> bool:
        res = self._call_service_sync(
            self.program_running_client,
            IsProgramRunning.Request(),
            "/dashboard_client/program_running",
            timeout_sec=5.0,
        )
        if not res.success:
            raise RuntimeError(f"Failed to query program_running: {res.answer}")
        return bool(res.program_running)

    def load_and_play(self):
        self._wait_for_tf(timeout_sec=10.0)

        load_req = Load.Request()
        load_req.filename = self.urp_filename
        load_res = self._call_service_sync(
            self.load_client, load_req, "/dashboard_client/load_program"
        )
        self.get_logger().info(
            f"load_program ({self.urp_filename}): success={load_res.success}, answer='{load_res.answer}'"
        )
        if not load_res.success:
            raise RuntimeError(f"Failed to load program: {load_res.answer}")

        play_res = self._call_service_sync(
            self.play_client, Trigger.Request(), "/dashboard_client/play"
        )
        self.get_logger().info(
            f"play: success={play_res.success}, msg='{play_res.message}'"
        )
        if not play_res.success:
            raise RuntimeError(f"Failed to play program: {play_res.message}")

    def wait_until_program_finishes(self):
        start_deadline = time.monotonic() + self.start_timeout_sec
        saw_running = False
        while rclpy.ok() and not self._stop_event.is_set() and time.monotonic() < start_deadline:
            if self._is_program_running():
                saw_running = True
                self.get_logger().info("UR program is running.")
                break
            time.sleep(self.poll_interval_sec)

        if not saw_running:
            self.get_logger().warn(
                f"Did not observe program_running=True within {self.start_timeout_sec}s; "
                "checking if already finished."
            )
            if not self._is_program_running():
                self.get_logger().info("UR program is not running; finishing recording.")
                return

        run_deadline = time.monotonic() + self.max_run_timeout_sec
        while rclpy.ok() and not self._stop_event.is_set() and time.monotonic() < run_deadline:
            if not self._is_program_running():
                self.get_logger().info("UR program finished. Stopping recorder.")
                return
            time.sleep(self.poll_interval_sec)

        self.get_logger().warn("Reached max_run_timeout_sec while waiting for program to finish.")

    def stop_and_close(self):
        self._stop_event.set()
        if self._log_thread.is_alive():
            self._log_thread.join(timeout=2.0)
        if self._gsv_thread.is_alive():
            self._gsv_thread.join(timeout=2.0)

        with self._gsv_lock:
            if self._gsv_dev is not None:
                try:
                    self._gsv_dev.stopCSVrecording()
                except Exception:
                    pass
                try:
                    if hasattr(self._gsv_dev, "StopTransmission"):
                        self._gsv_dev.StopTransmission()
                except Exception:
                    pass
                self._gsv_dev = None

        self.ee_pose_csv_file.flush()
        self.ee_pose_csv_file.close()

        self.gsv_csv_file.flush()
        self.gsv_csv_file.close()
        self.get_logger().info("Stopped EE pose and GSV recording and saved CSVs.")


def main():
    rclpy.init()
    node = RecordAndRunURP()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        node.start_recording()
        node.load_and_play()
        node.wait_until_program_finishes()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        node.get_logger().error(f"Error: {exc}")
        sys.exit(1)
    finally:
        node.stop_and_close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

    return node.timestamp




def data_process(timestamp: str = "0", base_dir: str | Path = ".") -> None:
    base_dir = Path(__file__).resolve().parent.parent
    out_dir = base_dir / "ROS2_UR10" / "output"
    gsv_path = out_dir / f"gsv_six_axis_{timestamp}.csv"
    ee_path = out_dir / f"ee_pose_{timestamp}.csv"
    gsv_out = out_dir / f"gsv_six_axis_processed_{timestamp}.csv"
    ee_out = out_dir / f"ee_pose_processed_{timestamp}.csv"

    print(f"Working dir: {Path.cwd()}")
    print(f"Reading:\n  {gsv_path.resolve()}\n  {ee_path.resolve()}")

    if not gsv_path.exists():
        raise FileNotFoundError(f"Missing GSV file: {gsv_path.resolve()}")
    if not ee_path.exists():
        raise FileNotFoundError(f"Missing EE pose file: {ee_path.resolve()}")

    df_gsv = pd.read_csv(gsv_path)
    df_ee = pd.read_csv(ee_path)

    if df_gsv.empty:
        raise ValueError(f"{gsv_path} is empty.")
    if df_ee.empty:
        raise ValueError(f"{ee_path} is empty.")

    # Ensure numeric types before math
    df_gsv["host_time_sec"] = pd.to_numeric(df_gsv["host_time_sec"], errors="raise")
    df_ee["stamp_sec"] = pd.to_numeric(df_ee["stamp_sec"], errors="raise")
    for col in ("x", "y", "z"):
        df_ee[col] = pd.to_numeric(df_ee[col], errors="raise") * 1000.0  # m -> mm

    # Shift starting time to 0 for both datasets
    df_gsv["host_time_sec"] = df_gsv["host_time_sec"] - df_gsv["host_time_sec"].iloc[0]
    df_ee["stamp_sec"] = df_ee["stamp_sec"] - df_ee["stamp_sec"].iloc[0]

    # Save processed DataFrames back to CSV without the pandas index
    df_gsv.to_csv(gsv_out, index=False)
    df_ee.to_csv(ee_out, index=False)
    print(f"Saved processed files to:\n  {gsv_out.resolve()}\n  {ee_out.resolve()}")


if __name__ == "__main__":
    timestamp = main()
    data_process(timestamp)
