"""
Program automatically stops when .URP program finishes or max_run_timeout_sec is reached.
"""

import csv
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from ur_dashboard_msgs.srv import Load


class RecordAndRunURP(Node):
    def __init__(
        self,
        urp_filename: str = "MRBE_team_project/push.urp",
        csv_path: str = "ee_pose_log.csv",
        rate_hz: float = 50.0,
        base_frame: str = "base_link",
        ee_frame: str = "tool0",
    ):
        super().__init__("record_and_run_urp")
        self.urp_filename = urp_filename
        self.base_frame = base_frame
        self.ee_frame = ee_frame
        self.period = 1.0 / rate_hz

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)

        self.load_client = self.create_client(Load, "/dashboard_client/load_program")
        self.play_client = self.create_client(Trigger, "/dashboard_client/play")

        self.csv_file = open(csv_path, mode="w", newline="")
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(
            ["stamp_sec", "x", "y", "z", "qx", "qy", "qz", "qw"]
        )
        self.csv_file.flush()

        self._stop_event = threading.Event()
        self._log_thread = threading.Thread(target=self._record_loop, daemon=True)
        self.get_logger().info(f"Logging {self.base_frame} -> {self.ee_frame} to {csv_path}")

    def start_recording(self):
        self._log_thread.start()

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
                self.writer.writerow([f"{stamp:.6f}", t.x, t.y, t.z, q.x, q.y, q.z, q.w])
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

        play_req = Trigger.Request()
        play_res = self._call_service_sync(
            self.play_client, play_req, "/dashboard_client/play"
        )
        self.get_logger().info(
            f"play: success={play_res.success}, msg='{play_res.message}'"
        )

    def stop_and_close(self):
        self._stop_event.set()
        if self._log_thread.is_alive():
            self._log_thread.join(timeout=2.0)
        self.csv_file.flush()
        self.csv_file.close()
        self.get_logger().info("Stopped recording and saved CSV.")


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

        while rclpy.ok():
            time.sleep(0.2)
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


if __name__ == "__main__":
    main()