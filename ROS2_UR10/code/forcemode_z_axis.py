#!/usr/bin/env python3
import sys
import time

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_geometry_msgs  # noqa # pylint: disable=unused-import

from builtin_interfaces.msg import Duration

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import (
    Point,
    PoseStamped,
    Twist,
    Vector3,
    Vector3Stamped,
    Wrench,
)
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker
from ur_msgs.srv import SetForceMode

from examples import Robot


class ForceModeZOnly(Node):
    def __init__(self):
        super().__init__("force_mode_z_only")

        self.robot = Robot(self)
        self.robot.service_interfaces.update(
            {
                "/force_mode_controller/start_force_mode": SetForceMode,
                "/force_mode_controller/stop_force_mode": Trigger,
                "/io_and_status_controller/zero_ftsensor": Trigger,
            }
        )
        self.robot.init_robot()

        self.marker_publisher = self.create_publisher(Marker, "direction", 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- TARGET CONFIGURATION (Base Z-heights in meters, Force in Newtons) ---
        # Note: In the 'base' frame, negative force_z pushes downward toward the table,
        # and positive force_z pulls upward. Adjust signs to match your target_z direction.
        self.waypoints = [
            {"target_z": 0.25, "force_z": -10.0},  # Target 1: push down to Z = 0.25 m with 10 N
            {"target_z": 0.18, "force_z": -15.0},  # Target 2: push down to Z = 0.18 m with 15 N
        ]
        self.current_target_idx = 0
        self.z_tolerance = 0.003        # 3 mm Z-axis stopping tolerance
        self.max_duration_sec = 20.0    # Safety timeout
        # -------------------------------------------------------------------------

        self.direction = Vector3(x=0.0, y=0.0, z=-1.0)
        self.marker_published = False
        self.force_mode_start_time = None

        self.startup()

        # Poll at 50 Hz
        self.timer_cb_group = MutuallyExclusiveCallbackGroup()
        self.timer = self.create_timer(0.02, self.on_timer, self.timer_cb_group)

    def startup(self):
        self.robot.call_service("/dashboard_client/play", Trigger.Request())
        time.sleep(1.5)

        # 1. Deactivate force_mode & passthrough; activate scaled_joint_trajectory_controller
        self.robot.call_service(
            "/controller_manager/switch_controller",
            SwitchController.Request(
                deactivate_controllers=[
                    "force_mode_controller",
                    "passthrough_trajectory_controller",
                ],
                activate_controllers=[
                    "scaled_joint_trajectory_controller",
                ],
                strictness=SwitchController.Request.BEST_EFFORT,
            ),
        )
        self.move_to_starting_pose()

        # 2. Swap from trajectory controller to force_mode_controller
        self.robot.call_service(
            "/controller_manager/switch_controller",
            SwitchController.Request(
                deactivate_controllers=[
                    "scaled_joint_trajectory_controller",
                ],
                activate_controllers=[
                    "force_mode_controller",
                ],
                strictness=SwitchController.Request.BEST_EFFORT,
            ),
        )

    # def startup(self):
    #         self.robot.call_service("/dashboard_client/play", Trigger.Request())
    #         time.sleep(1.5)  # Give External Control URCap time to connect

    #         # 1. Activate ONLY the trajectory controller first
    #         self.robot.call_service(
    #             "/controller_manager/switch_controller",
    #             SwitchController.Request(
    #                 deactivate_controllers=[
    #                     "scaled_joint_trajectory_controller",
    #                     "joint_trajectory_controller",
    #                     "forward_position_controller",
    #                     "force_mode_controller",
    #                 ],
    #                 activate_controllers=[
    #                     "passthrough_trajectory_controller",
    #                 ],
    #                 strictness=SwitchController.Request.STRICT,
    #             ),
    #         )
    #         self.move_to_starting_pose()

    #         # 2. Now switch from trajectory controller to force_mode_controller
    #         self.robot.call_service(
    #             "/controller_manager/switch_controller",
    #             SwitchController.Request(
    #                 deactivate_controllers=[
    #                     "passthrough_trajectory_controller",
    #                 ],
    #                 activate_controllers=[
    #                     "force_mode_controller",
    #                 ],
    #                 strictness=SwitchController.Request.STRICT,
    #             ),
    #         )

    # def startup(self):
    #     self.robot.call_service("/dashboard_client/play", Trigger.Request())
    #     time.sleep(0.5)

    #     self.robot.call_service(
    #         "/controller_manager/switch_controller",
    #         SwitchController.Request(
    #             deactivate_controllers=[
    #                 "joint_trajectory_controller",
    #                 "forward_position_controller",
    #             ],
    #             activate_controllers=[
    #                 "passthrough_trajectory_controller",
    #                 "force_mode_controller",
    #             ],
    #             strictness=SwitchController.Request.BEST_EFFORT,
    #         ),
    #     ) 
    #     self.move_to_starting_pose()

    def get_current_tcp_pose(self):
        """Returns current (x, y, z) of tool0_controller in the base frame."""
        try:
            t = self.tf_buffer.lookup_transform(
                "base",
                "tool0_controller",
                rclpy.time.Time(),
                timeout=rclpy.time.Duration(seconds=0.1),
            )
            pos = t.transform.translation
            return (pos.x, pos.y, pos.z)
        except TransformException as ex:
            self.get_logger().warn(f"TF lookup failed: {ex}")
            return None

    def on_timer(self):
        if not self.marker_published:
            self.publish_direction_marker()
            self.marker_published = True
            return

        # Start force mode for Target 1
        if self.force_mode_start_time is None:
            self.robot.call_service("/io_and_status_controller/zero_ftsensor", Trigger.Request())
            time.sleep(0.2)

            initial_xyz = self.get_current_tcp_pose()
            if initial_xyz is not None:
                self.get_logger().info(
                    f"Locking X={initial_xyz[0]:.4f}, Y={initial_xyz[1]:.4f}. Starting at Z={initial_xyz[2]:.4f}"
                )

            first_wp = self.waypoints[self.current_target_idx]
            self.apply_z_force_mode(first_wp["force_z"])
            self.force_mode_start_time = self.get_clock().now()
            self.get_logger().info(
                f"Started Target 1/{len(self.waypoints)}: target_z={first_wp['target_z']} m, force_z={first_wp['force_z']} N"
            )
            return

        # 1. Safety timeout check
        elapsed_sec = (self.get_clock().now() - self.force_mode_start_time).nanoseconds / 1e9
        if elapsed_sec > self.max_duration_sec:
            self.get_logger().warn("Safety timeout reached. Stopping force mode.")
            self.stop_and_exit()
            return

        # 2. Check Z-axis position only
        current_xyz = self.get_current_tcp_pose()
        if current_xyz is None:
            return

        current_z = current_xyz[2]
        target_z = self.waypoints[self.current_target_idx]["target_z"]
        z_error = abs(current_z - target_z)

        if z_error <= self.z_tolerance:
            self.get_logger().info(
                f"Reached Target {self.current_target_idx + 1}/{len(self.waypoints)} at Z={current_z:.4f} m "
                f"(X={current_xyz[0]:.4f}, Y={current_xyz[1]:.4f})."
            )
            self.current_target_idx += 1

            if self.current_target_idx >= len(self.waypoints):
                self.get_logger().info("All Z targets reached! Stopping force mode.")
                self.stop_and_exit()
            else:
                next_wp = self.waypoints[self.current_target_idx]
                self.apply_z_force_mode(next_wp["force_z"])
                self.get_logger().info(
                    f"Transitioning to Target {self.current_target_idx + 1}/{len(self.waypoints)}: "
                    f"target_z={next_wp['target_z']} m, force_z={next_wp['force_z']} N"
                )

    # def stop_and_exit(self):
    #     self.timer.cancel()
    #     self.robot.call_service("/force_mode_controller/stop_force_mode", Trigger.Request())
    #     sys.exit(0)

    def stop_and_exit(self):
        self.timer.cancel()
        self.robot.call_service("/force_mode_controller/stop_force_mode", Trigger.Request())
        self.robot.call_service(
            "/controller_manager/switch_controller",
            SwitchController.Request(
                deactivate_controllers=["force_mode_controller"],
                activate_controllers=["scaled_joint_trajectory_controller"],
                strictness=SwitchController.Request.BEST_EFFORT,
            ),
        )
        sys.exit(0)

    # def move_to_starting_pose(self):
    #     self.robot.send_trajectory(
    #         waypts=[[-1.6, -1.55, -1.7, -1.0, 2.05, 0.5]],
    #         time_vec=[Duration(sec=5, nanosec=0)],
    #     )

    # def move_to_starting_pose(self):
    #     self.robot.send_trajectory(
    #         waypts=[[-1.6, -1.55, -1.7, -1.0, 2.05, 0.5]],
    #         time_vec=[Duration(sec=5, nanosec=0)],
    #         action_client=self.robot.scaled_joint_trajectory_action_client,
    #     )

    def move_to_starting_pose(self):
        self.robot.send_trajectory(
            waypts=[[-1.6, -1.55, -1.7, -1.0, 2.05, 0.5]],
            time_vec=[Duration(sec=5, nanosec=0)],
            action_client=self.robot.passthrough_trajectory_action_client,
        )

    def apply_z_force_mode(self, force_z):
        """Applies force strictly along the base Z-axis while locking X, Y, and orientation."""
        frame_stamp = PoseStamped()
        frame_stamp.header.frame_id = "base"  # Use 'base' frame so Z is strictly vertical
        frame_stamp.pose.orientation.w = 1.0

        wrench_vec = Wrench(
            force=Vector3(x=0.0, y=0.0, z=float(force_z)),
            torque=Vector3(x=0.0, y=0.0, z=0.0),
        )

        req = SetForceMode.Request()
        req.task_frame = frame_stamp
        # Lock X, Y, and all rotations; only Z is compliant
        req.selection_vector_x = False
        req.selection_vector_y = False
        req.selection_vector_z = True
        req.selection_vector_rx = False
        req.selection_vector_ry = False
        req.selection_vector_rz = False
        req.wrench = wrench_vec
        req.type = SetForceMode.Request.NO_TRANSFORM

        speed_limits = Twist()
        speed_limits.linear = Vector3(x=0.0, y=0.0, z=0.1)  # Max 0.1 m/s along Z; 0 on X and Y
        req.speed_limits = speed_limits

        # Tight deviation limits on X, Y, and rotations; generous limit on Z
        req.deviation_limits = [0.005, 0.005, 0.30, 0.01, 0.01, 0.01]
        req.damping_factor = 0.1
        req.gain_scaling = 0.8

        self.robot.call_service("/force_mode_controller/start_force_mode", req)

    def publish_direction_marker(self):
        try:
            t = self.tf_buffer.lookup_transform(
                "base",
                "tool0_controller",
                rclpy.time.Time(),
                timeout=rclpy.time.Duration(seconds=10.0),
            )
        except TransformException as ex:
            self.get_logger().info(f"Could not transform: {ex}")
            return

        marker = Marker()
        marker.header.frame_id = "base"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = marker.ARROW
        marker.id = 0
        marker.action = marker.ADD
        marker.scale.x = 0.01
        marker.scale.y = 0.02
        marker.color.r = 1.0
        marker.color.a = 1.0
        marker.points.append(
            Point(
                x=t.transform.translation.x,
                y=t.transform.translation.y,
                z=t.transform.translation.z,
            )
        )
        marker.points.append(
            Point(
                x=t.transform.translation.x + self.direction.x,
                y=t.transform.translation.y + self.direction.y,
                z=t.transform.translation.z + self.direction.z,
            )
        )
        self.marker_publisher.publish(marker)


if __name__ == "__main__":
    rclpy.init()
    node = ForceModeZOnly()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        rclpy.spin(node, executor=executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.shutdown()
