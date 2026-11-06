# Operating a UR10 Robot with ROS 2 (moveJ Setup Guide)

To operate a UR10 using ROS 2 and achieve `moveJ`-style joint motion, the core solution is: **Install the Universal Robots official ROS 2 driver (`ur_robot_driver`) on the PC, install the External Control URCap on the robot's teach pendant and run the program, then start the driver on the PC and send joint trajectory commands via ROS 2**. The "moveJ" you mentioned in ROS 2 typically corresponds to sending joint target positions through `joint_trajectory_controller`, or using the `LINEAR_JOINT` primitive in `motion_primitives_controllers`.

---

## 1. Hardware and Network Preparation

- **Connection method**: Connect the UR10 and the PC directly with an Ethernet cable, or through a switch.
- **Network configuration**: Set the PC and robot to the same network segment. For example, if the robot IP is `192.168.1.10`, the PC can be set to `192.168.1.100`.
- **Verify connectivity**: On the PC, use `ping <robot IP>` to confirm communication is working.

---

## 2. Robot-Side Setup (Crucial Step)

The ROS 2 driver does not directly connect to the robot's underlying control; it requires the robot to be running the **External Control** program. Otherwise, no controller can move the robot.

 1. Install Polyscope [link](https://github.com/UniversalRobots/Universal_Robots_Client_Library#requirements)
 2. **Install URCap**: Download the `external-control-x.y.z.urcap` file corresponding to the robot's PolyScope version from Universal Robots' official GitHub, copy it to a USB drive, insert it into the teach pendant, and install it following the prompts.
3. **Create program**: On the teach pendant, create a new program, go to the **Installation** tab, find **External Control**, and set the **Host IP** to the PC's IP address.
4. **Add program node**: In the program tree, add the **External Control** program node (usually at the beginning of the program).
5. **Run program**: Switch the robot to **Remote Control** mode (recommended, convenient for ROS 2 to take over), or remain in local mode. Then **play** the External Control program you just created.

---

## 3. PC-Side Environment Setup

1. **Install ROS 2**: It is recommended to use **Ubuntu 22.04 + ROS 2 Humble** (a widely verified stable combination).
2. **Install driver**:
   ```bash
   sudo apt install ros-humble-ur-robot-driver


# to be continued
look into FoxGlove

https://github.com/UniversalRobots/Universal_Robots_ExternalControl_URCap
https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver
https://github.com/UniversalRobots/Universal_Robots_Client_Library#requirements
https://github.com/UniversalRobots/Universal_Robots_Client_Library/blob/master/doc/polyscope_compatibility.rst