# language-control-robot

`my_arm` is the ROS 2 Humble `ament_python` package for the Yahboom JetCobot.
The initial controller launches idle. Its serial I/O, ROS callbacks, control
loop, kinematics, and trajectory methods are TODOs that raise
`NotImplementedError`.

## Controller components

| Class | Responsibility |
| --- | --- |
| `ArmHardware` | Own the serial connection and wrap the legacy `pymycobot.mycobot.MyCobot` API. The default port is `/dev/ttyUSB0` at `1000000` baud. Joint commands take angles in degrees in joint ID order. The gripper has its own command. |
| `ArmController` | Receive ROS 2 joint targets and joystick input, validate commands, and use one periodic loop to command the hardware and publish measured joint states. |
| `Kinematics` | Relate six joint angles in radians to a base-frame end-effector pose in meters and radians. Provide the Jacobian for velocity calculations. |
| `TrajectoryPlanner` | Plan and validate joint-space waypoints and sample them by elapsed time. Each waypoint contains a time in seconds and six positions in radians. |

The intended data path is a `JointState` position target on `joint_commands`
or a `Joy` message on `joy` from a ROS joystick driver reading `/dev/input/js0`.
The controller callbacks will buffer the latest input. The control loop will
use it with hardware feedback, convert between radians and device degrees at
the hardware boundary, and publish the measured positions on `joint_states`.
`emergency_stop()` is the future software entry point for inhibiting commands
and calling `ArmHardware.stop()`.

Once planning is wired in, vision and task planning can supply a target pose,
kinematics can solve for joint targets, and the trajectory planner can supply
timed commands to the controller. `ArmHardware` will own the serial device.
An eventual call to `connect()` requires exclusive access, so Yahboom's default
service must release the port first.

## Run the idle node

Run from Bash on the Jetson with the package at `~/jetcobot_ws/src/my_arm`.

```bash
source /opt/ros/humble/setup.bash
cd ~/jetcobot_ws
colcon build --packages-select my_arm
source install/setup.bash
ros2 run my_arm arm_controller
```

The node spins idle until shutdown, with no serial connection or arm commands.
