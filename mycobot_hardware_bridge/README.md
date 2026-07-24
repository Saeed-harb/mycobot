# MyCobot 280 MoveIt 2 hardware bridge

This package exposes an existing Elephant Robotics pymycobot TCP server as:

- `/arm_controller/follow_joint_trajectory`
  (`control_msgs/action/FollowJointTrajectory`)
- `/joint_states` (`sensor_msgs/msg/JointState`), continuously publishing the
  latest successful `get_angles()` measurement

Build and launch from the workspace root:

```bash
colcon build --packages-select mycobot_description mycobot_moveit_config mycobot_hardware_bridge
source install/setup.bash
ros2 launch mycobot_hardware_bridge mycobot_280_hardware.launch.py \
  server_host:=192.168.10.10 server_port:=9000
```

Keep the robot clear and use its emergency stop during initial commissioning. The
defaults limit MoveIt requests to 10% velocity/acceleration scaling and pymycobot
speed 20. Confirm that positive motion and zero position of every physical joint
match RViz before executing multi-joint plans.

The bridge intentionally does not launch `ros2_control`; it is itself the action
server selected by MoveIt's simple controller manager.

The hardware launch selects the MyCobot 280 Jetson Nano kinematic base dimensions
and starts RViz by default. It uses an arm-only URDF/SRDF because no physical
gripper is expected. Pass `use_rviz:=false` for headless operation.

For a split setup, start the server launch with `use_rviz:=false`, then run only
RViz on a host in the same ROS domain:

```bash
ros2 launch mycobot_hardware_bridge mycobot_280_remote_rviz.launch.py
```
