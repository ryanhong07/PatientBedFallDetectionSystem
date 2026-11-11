# KY's Notes
robot ip: 172.16.15.9

## Important
```
!!!WARNING!!!
 sudo nano ~/workspace/ros_ur_driver/src/Universal_Robots_ROS2_Driver/ur_robot_driver/config/test_goal_publishers_config.yaml
#check_starting_point: false

source /opt/ros/humble/setup.bash
ros2 launch ur_robot_driver test_scaled_joint_trajectory_controller.launch.py
```
After saving, re-run colcon build (or directly re-run the test script; if it's a binary installation, modify the corresponding file under the /opt/ros/humble path).

## Commands
```
# calibrate robot

ros2 launch ur_calibration calibration_correction.launch.py robot_ip:=172.16.15.9 target_filename:="${HOME}/my_robot_calibration.yaml"

```

```
# starts the driver, a set of controllers and a couple of helper nodes for UR robots, to visualise UR10e current joints in RViz

ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur10e robot_ip:=172.16.15.9 kinematics_params_file:="${HOME}/my_robot_calibration.yaml"

```
```
# test saved program on pendant
ros2 service call /dashboard_client/load_program ur_dashboard_msgs/srv/Load "filename: MRBE_team_project/my_robot_program.urp"``
ros2 service call /dashboard_client/play std_srvs/srv/Trigger {}
```

```
#stop services; for when program runs infinitely
ros2 service call /dashboard_client/stop std_srvs/srv/Trigger "{}"

```

# extra param 
--show-args 
headless_mode:=true
```


