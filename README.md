# language-control-robot

`my_arm` is the ROS 2 Humble `ament_python` package for the Yahboom JetCobot.
The arm controller supports joint-by-joint gamepad control. Joint-state
publishing, kinematics, and trajectory planning are still TODOs.

## Controller components

| Class | Responsibility |
| --- | --- |
| `ArmHardware` | Own the serial connection and wrap the legacy `pymycobot.mycobot.MyCobot` API. The default port is `/dev/ttyUSB0` at `1000000` baud. Joint commands take angles in degrees in joint ID order. The gripper has its own command. |
| `ArmController` | Receive joystick input and use one periodic loop to validate and command joint motion. |
| `Kinematics` | Relate six joint angles in radians to a base-frame end-effector pose in meters and radians. Provide the Jacobian for velocity calculations. |
| `TrajectoryPlanner` | Plan and validate joint-space waypoints and sample them by elapsed time. Each waypoint contains a time in seconds and six positions in radians. |

The joystick driver publishes `Joy` messages on `/joy`. The controller
combines the latest input with measured joint angles and sends targets in
degrees. It requests a stop when the controls return to neutral or joystick
input expires. Center the controls to start or resume after a fault.

The controller schedules the next tick 60 ms after each completed movement
write. It reads joint angles every other tick during a steady jog. With 35 ms
reads this gives about 13 commands and 6–7 reads per second. Target increments
use elapsed time capped at 100 ms. The controller also reads before the first
command, when reversing direction, or when releasing one joint while moving
another. Reads share the serial port with writes, so command spacing can vary.
A missed reply or feedback at least 150 ms old cancels the tick, requests a
stop for an active jog, and requires neutral input to resume.

Once planning is wired in, vision and task planning can supply a target pose,
kinematics can solve for joint targets, and the trajectory planner can supply
timed commands to the controller. `ArmHardware` owns the serial device.
Yahboom's default service must release the port before starting this controller.

The hardware wrapper targets `pymycobot==4.0.4` and JetCobot firmware that
doesn't acknowledge `send_angles()` or `stop()`. It sends each request once
and gives angle feedback one 120 ms reply window with a 10 ms serial byte
timeout. A successful write doesn't confirm that the arm moved or stopped.
The wrapper uses the SDK's private `_res` and `_read` hooks,
so recheck it before changing SDK versions. To test without opening a serial port,
run `python3 -m unittest discover -s test -p test_arm_hardware.py`.

## Run gamepad control

Run the joystick driver in one terminal on the Jetson. Autorepeat keeps a held
input fresh for the controller's 0.5-second timeout.

```bash
source /opt/ros/humble/setup.bash
ros2 run joy joy_node --ros-args -p autorepeat_rate:=20.0
```

In another Bash terminal, build and run the package from `~/jetcobot_ws`.

```bash
source /opt/ros/humble/setup.bash
cd ~/jetcobot_ws
colcon build --packages-select my_arm
source install/setup.bash
ros2 run my_arm arm_controller
```

To see joystick input, target angles, and per-call serial timings, add
`--ros-args --log-level arm_controller:=debug` to its run command.
During a steady jog, consecutive timing lines should alternate between
`send_angles` alone and `get_angles` followed by `send_angles`.
