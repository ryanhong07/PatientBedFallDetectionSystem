# Operating a UR10 Robot with ROS2
For synchronization of the Force Torque Sensor and then the Robot Arm, we record the force torque readings and pose of the end-effector on the same device. 

For installation, read through "installation.md" and for more commands "KY_Notes.md". Make sure to calibrate the robot before running!

## Workflow
Run the following in a tmux terminal

```
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur10e robot_ip:=172.16.15.9 kinematics_params_file:="${HOME}/my_robot_calibration.yaml" headless_mode:=true launch_rviz:=false
```

Connect the wire for the FT sensor into your PC. Then, split open another terminal and run the following code in the it in the respective directory

```
#enable ports first and source ROS2
cd $HOME/PatientBedFallDetectionSystem/ROS2_UR10
newgrp dialout
source /opt/ros/humble/setup.bash  
```


Lastly, execute execute and record data with:
```
python3 $HOME/PatientBedFallDetectionSystem/ROS2_UR10/main_exec_rec.py
```

recorded data will then be saved under `/ROS2_UR10/output`

## Links
[Foxglove](https://github.com/AD-EYE/foxglove-opensource)
or use Lichtblick instead:
[Lichtblick](https://github.com/lichtblick-suite/lichtblick)


[Usage of Robots](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_robot_driver/doc/usage/startup.html)

[URCap](https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCap)

[UR ROS2 Driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver)

[UR Client Library(Requirements for UR ROS2 Drivers)](https://github.com/UniversalRobots/Universal_Robots_Client_Library#requirements)


[UR Client Library polyscope compatibility table](https://github.com/UniversalRobots/Universal_Robots_Client_Library/blob/master/doc/polyscope_compatibility.rst)

[K6D40 Force Torque Sensor](https://www.me-systeme.de/en/k6d40-50n-5nm)

[GSV Multi Electronic](https://www.me-systeme.de/en/gsv-8ds-subd44hd)

[Force Torque Sensor API](https://github.com/me-systeme/gsv86lib)