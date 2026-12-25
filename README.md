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

During a steady jog the controller targets 20 commands per second and reads
joint angles after every second command (10 Hz). It also reads before the first
command, when reversing direction, or when releasing one joint while moving
another. All serial calls share one timer callback. A slow read can still delay
the next command or stop. Once the callback regains control, it rejects feedback
150 ms or older, requests a stop for an active jog, and waits for neutral.

Once planning is wired in, vision and task planning can supply a target pose,
kinematics can solve for joint targets, and the trajectory planner can supply
timed commands to the controller. `ArmHardware` owns the serial device.
Yahboom's default service must release the port before starting this controller.

The hardware wrapper targets `pymycobot==4.0.4` and JetCobot firmware that
doesn't acknowledge `send_angles()` or `stop()`. It sends each request once
and keeps the SDK's normal feedback reads. A successful write doesn't confirm
that the arm moved or stopped. The wrapper uses the SDK's private `_res` hook,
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
`send_angles` alone and `send_angles` followed by `get_angles`.
