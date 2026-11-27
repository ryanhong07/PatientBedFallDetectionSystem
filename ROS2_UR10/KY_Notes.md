# KY's Notes
robot ip: 172.16.15.9

## Commands

```
# starts the driver, a set of controllers and a couple of helper nodes for UR robots, to visualise UR10e current joints in RViz
# if headless mode enabled, UR external control not required 

ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur10e robot_ip:=172.16.15.9 kinematics_params_file:="${HOME}/my_robot_calibration.yaml" headless_mode:=true launch_rviz:=false

```
```
# test saved program on pendant
ros2 service call /dashboard_client/load_program ur_dashboard_msgs/srv/Load "filename: MRBE_team_project/push.urp" ``
ros2 service call /dashboard_client/play std_srvs/srv/Trigger {}

#stop services; for when program runs infinitely
ros2 service call /dashboard_client/stop std_srvs/srv/Trigger "{}"
```

```
# controllers under /config/ur_controller.yaml: adjust controller params there
ros2 control list_controllers

#deactivate and reactivate controllers
ros2 control switch_controllers --deactivate scaled_joint_trajectory_controller \
  --activate forward_position_controller
```

```
# modify goal position in /ur_robot_driver/config/test_goal_publishers_config.yaml
# launch controller
ros2 launch ur_robot_driver test_joint_trajectory_controller.launch.py
```

```
# home 
ros2 action send_goal /scaled_joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'], points: [{positions: [3.142, -2.356, 2.356, 0.000, 1.571, 1.571], time_from_start: {sec: 3}}], header: {stamp: {sec: 0, nanosec: 0}}}}"


```


```
# test joint torque controller
./home/ky/ros2_ws/src/Universal_Robots_ROS2_Driver/ur_robot_driver/examples/test_force_mode.py

```
## calibrate robot
```
ros2 launch ur_calibration calibration_correction.launch.py robot_ip:=172.16.15.9 target_filename:="${HOME}/my_robot_calibration.yaml"

# !DEPRECATED, DONT USE !
current home pose
home:
    positions: [3.1416 -2.3562 2.3562 0.0000 1.5708 1.5708]

joints:
    - shoulder_pan_joint: 3.1416
    - shoulder_lift_joint: -2.3562
    - elbow_joint: 2.3562
    - wrist_1_joint: 0.0000
    - wrist_2_joint: 1.5708
    - wrist_3_joint: 1.5708
# !DEPRECATED, DONT USE !
```

## read only broadcasters
- These broadcasters are read-only
- read states from the robot and publish them on a ROS topic.
- don’t claim any resources and can be combined freely.



## Important
```
!!!WARNING!!!
 sudo nano ~/workspace/ros_ur_driver/src/Universal_Robots_ROS2_Driver/ur_robot_driver/config/test_goal_publishers_config.yaml
#check_starting_point: false


colcon build --symlink-install
source /opt/ros/humble/setup.bash
ros2 launch ur_robot_driver test_scaled_joint_trajectory_controller.launch.py
```
After saving, re-run colcon build (or directly re-run the test script; if it's a binary installation, modify the corresponding file under the /opt/ros/humble path).


## WIP Torque Controllers
/home/ky/ros2_ws/src/Universal_Robots_ROS2_Driver/ur_robot_driver/examples/forcemode_z_axis.py