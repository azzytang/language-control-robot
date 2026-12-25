from contextlib import contextmanager
from math import copysign
from math import isfinite
from threading import Event
from threading import Lock
from time import monotonic
from typing import Iterator, Sequence

from my_arm.arm_hardware import ArmHardware
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock
from rclpy.clock import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from sensor_msgs.msg import Joy


class ArmController(Node):
    CONTROL_PERIOD_SEC = 0.06
    MAX_JOG_STEP_SEC = 0.10
    FEEDBACK_EVERY_TICKS = 2
    MAX_FEEDBACK_AGE_SEC = 0.15
    JOY_TIMEOUT_SEC = 0.5
    MAX_TARGET_LEAD_DEG = 3.0
    MAX_JOG_SPEED_DEG_PER_SEC = 8.0
    MAX_JOG_ACCEL_DEG_PER_SEC_SQ = 24.0
    SPEED_REPEAT_SEC = 0.25
    JOINT_LIMITS_DEG = (
        (-168.0, 168.0),
        (-135.0, 135.0),
        (-150.0, 150.0),
        (-145.0, 145.0),
        (-165.0, 165.0),
        (-180.0, 180.0),
    )

    def __init__(self, hardware: ArmHardware | None = None) -> None:
        """Set up separate joystick and control callbacks for joint jogging."""
        print("initializing arm controller")
        super().__init__('arm_controller')
        self._hardware = hardware if hardware is not None else ArmHardware()
        self._joy_lock = Lock()
        self._latest_joy: tuple[Joy, float] | None = None
        self._joy_gap = False
        self._closing = Event()
        self._waiting_for_neutral = True
        self._stop_pending = False
        self._feedback: tuple[float, ...] | None = None
        self._feedback_at = 0.0
        self._ticks_since_feedback = 0
        self._target_joint_angles: list[float] | None = None
        self._active_joints: set[int] = set()
        self._jog_velocities = [0.0] * len(self.JOINT_LIMITS_DEG)
        self._last_command_at: float | None = None
        self._serial_timings: dict[str, float] = {}
        self._next_speed_change_at = 0.0
        self.speed = 20  # Device speed setting from 1 to 100.
        self.JOYSTICK_TRESH = 0.2

        self.publisher_ = self.create_publisher(JointState, 'joint_states', 10)
        self._joy_callbacks = MutuallyExclusiveCallbackGroup()
        self.controller_subscription = self.create_subscription(
            Joy, 'joy', self.joystick_callback, 1, callback_group=self._joy_callbacks
        )
        self.timer = self.create_timer(
            self.CONTROL_PERIOD_SEC, self.control_loop, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        print("initalization success")


    def joint_command_callback(self, msg: JointState) -> None:
        pass

    def joystick_callback(self, msg: Joy) -> None:
        # use subscriber, decide which button and axes correspond to what movement
        """
           ____[ L1 / L2 ]_____________[ R1 / R2 ]____
        .-'                                           '-.
      .'        +---+                                    '.
     /       +--+ ^ +--+   [SEL] [START]        (Y)        \
    /        | <  +  > |                     (X)   (B)      \
   |         +--+ v +--+                        (A)          |
   |            +---+                                        |
   |                 .-----.       .-----.                   |
   |                /       \     /       \                  |
   |               |   LS    |   |   RS    |                 |
   |                \       /     \       /                  |
   |                 '-----'       '-----'                   |
    \                  ________________                     /
     \              .-'                '-.                 /
      '.          .'                      '.             .'
        '-.____.-'                          '-._______.-'

        LS up/down       => joint 2 (shoulder)
        LS right/left    => joint 1 (base)
        RS up/down       => joint 3 (elbow)
        RS right/left    => joint 4 (wrist)
        D pad up/down    => joint 5 (wrist)
        D pad right/left => joint 6 (wrist)
        L1               => speed dec.
        L2               => speed inc.
        SEL              => return to home pos
        Y
        X
        A
        B
        
        joysticks vals -1 to 1 (left is pos)
        trigger left and trigger right might be flipped need to test w code
        triggers start at 1 and range to -1 depending on pressure
        axes might return 8 vals?
        x might be at index 3 and y at index 4
        dpads might be axes. x is idx 6, y is idx 7. -1 is right/down 1 is left/up
        select might be idx 10 start might be idx 11
        left shoulder might be idx 6, right idx 7

        msg.axes = [leftx, lefty, rightx, righty, triggerright, triggerleft, dpad_x, dpad_y]
        Button indices: A/B 0/1, X/Y 3/4, LB/RB 6/7, Select/Start 10/11.
        """
        received_at = monotonic()
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns:
            age = (self.get_clock().now().nanoseconds - stamp_ns) / 1_000_000_000
            received_at -= max(0.0, age)

        with self._joy_lock:
            if (
                self._latest_joy is not None
                and received_at - self._latest_joy[1] >= self.JOY_TIMEOUT_SEC
            ):
                self._joy_gap = True
            self._latest_joy = (msg, received_at)
        self.get_logger().debug(f'Joy axes={list(msg.axes)} buttons={list(msg.buttons)}')

    def _stick_velocity(self, axis_value: float) -> float:
        """Convert stick deflection past the deadzone to degrees per second."""
        magnitude = abs(axis_value)
        if not isfinite(magnitude) or magnitude <= self.JOYSTICK_TRESH:
            return 0.0

        active_range = 1.0 - self.JOYSTICK_TRESH
        deflection = (min(magnitude, 1.0) - self.JOYSTICK_TRESH) / active_range
        return copysign(deflection * self.MAX_JOG_SPEED_DEG_PER_SEC, axis_value)

    def _ramp_velocity(self, current: float, requested: float, elapsed: float) -> float:
        """Limit the change in commanded speed over one control tick."""
        max_change = self.MAX_JOG_ACCEL_DEG_PER_SEC_SQ * elapsed
        return current + min(max_change, max(-max_change, requested - current))

    def _advance_joint_target(self, target: float, measured: float, step: float) -> float:
        """Limit new motion in the requested direction when the joint lags behind."""
        if step > 0.0:
            remaining = measured + self.MAX_TARGET_LEAD_DEG - target
            return target + min(step, max(0.0, remaining))
        if step < 0.0:
            remaining = target - (measured - self.MAX_TARGET_LEAD_DEG)
            return target - min(-step, max(0.0, remaining))
        return target

    def _stop_jogging(self, *, force: bool = False) -> None:
        """Discard the targets and retry a stop if serial I/O fails."""
        self._stop_pending = self._stop_pending or bool(self._active_joints) or force
        self._feedback = None
        self._last_command_at = None
        self._target_joint_angles = None
        self._active_joints.clear()
        self._jog_velocities = [0.0] * len(self.JOINT_LIMITS_DEG)
        if not self._stop_pending:
            return

        try:
            with self._time_serial_call('stop'):
                self._hardware.stop()
        except OSError as error:
            self._waiting_for_neutral = True
            self.get_logger().error(f'Arm stop request failed: {error}', throttle_duration_sec=2.0)
        else:
            self._stop_pending = False

    def _motion_fault(self, reason: str, *, force_stop: bool = False) -> None:
        """Require a fresh neutral input before accepting another jog."""
        self._waiting_for_neutral = True
        self._stop_jogging(force=force_stop)
        self.get_logger().warning(reason, throttle_duration_sec=2.0)

    def _fresh_joy(self) -> Joy | None:
        """Read the latest compatible gamepad sample before it expires."""
        if self._closing.is_set():
            return None
        with self._joy_lock:
            sample = self._latest_joy
            timed_out = self._joy_gap or (
                sample is not None and monotonic() - sample[1] >= self.JOY_TIMEOUT_SEC
            )
            if timed_out:
                self._latest_joy = None
                self._joy_gap = False

        if sample is None or timed_out:
            if self._active_joints:
                self._motion_fault('Joystick input timed out. Center the controls to resume.')
            else:
                self._waiting_for_neutral = True
            return None

        msg, _ = sample
        if len(msg.axes) < 8 or len(msg.buttons) < 12 or not all(map(isfinite, msg.axes[:8])):
            self._motion_fault('Invalid joystick input. Expected eight axes and twelve buttons.')
            return None
        return msg

    def _requested_velocities(self, msg: Joy) -> list[float]:
        """Map the sticks and D-pad to signed joint speeds in degrees per second."""
        left_x, left_y, right_x, right_y = msg.axes[:4]
        dpad_x, dpad_y = msg.axes[6:8]
        velocities = [
            self._stick_velocity(left_x),
            self._stick_velocity(left_y),
            self._stick_velocity(right_y),
            self._stick_velocity(right_x),
            0.0,
            0.0,
        ]
        if dpad_y:
            velocities[4] = copysign(self.MAX_JOG_SPEED_DEG_PER_SEC, dpad_y)
        if dpad_x:
            velocities[5] = copysign(self.MAX_JOG_SPEED_DEG_PER_SEC, -dpad_x)
        return velocities

    def _update_speed(self, msg: Joy) -> None:
        """Adjust the device speed within the SDK's supported range."""
        increase = msg.axes[5] < 0
        decrease = bool(msg.buttons[6])
        if increase == decrease:
            self._next_speed_change_at = 0.0
            return

        now = monotonic()
        if now < self._next_speed_change_at:
            return
        self._next_speed_change_at = now + self.SPEED_REPEAT_SEC

        step = 1 if increase else -1
        speed = min(100, max(1, self.speed + step))
        if speed != self.speed:
            self.speed = speed
            self.get_logger().info(f'Arm speed {speed}')

    @contextmanager
    def _time_serial_call(self, name: str) -> Iterator[None]:
        """Measure one hardware call, including retries, even when it fails."""
        start = monotonic()
        try:
            yield
        finally:
            self._serial_timings[name] = monotonic() - start

    def control_loop(self) -> None:
        """Run a control tick and report when serial work overruns the timer."""
        started_at = monotonic()
        self._serial_timings.clear()
        try:
            self._run_control_tick()
        finally:
            elapsed = monotonic() - started_at
            timings = ', '.join(
                f'{name}={duration:.3f} s' for name, duration in self._serial_timings.items()
            )
            if elapsed > self.CONTROL_PERIOD_SEC:
                self.get_logger().warning(
                    f'Arm control tick took {elapsed:.3f} s ({timings or "no serial calls"})',
                    throttle_duration_sec=2.0,
                )
            elif timings:
                self.get_logger().debug(f'Arm serial timings: {timings}')

    def _refresh_feedback(self) -> None:
        """Cache a valid pose, counting serial wait time toward its age."""
        started_at = monotonic()
        try:
            with self._time_serial_call('get_angles'):
                angles = self._hardware.get_joint_angles()
        except OSError as error:
            context = 'initial read'
            if self._last_command_at is not None:
                gap = started_at - self._last_command_at
                context = f'read started {gap * 1000:.0f} ms after send_angles'
            self._motion_fault(f'Arm feedback failed: {error} ({context})')
            return
        if monotonic() - started_at >= self.MAX_FEEDBACK_AGE_SEC:
            self._motion_fault('Arm feedback took too long. Center the controls to resume.')
            return
        if not self.validate_joint_limits(angles):
            self._motion_fault(f'Measured angles outside the configured limits: {angles!r}')
            return
        self._feedback = angles
        self._feedback_at = started_at
        self._ticks_since_feedback = 0

    def _run_control_tick(self) -> None:
        """Space jog commands from the previous write and read every other command."""
        if self._closing.is_set():
            return
        if self._stop_pending:
            self._stop_jogging()
            return

        msg = self._fresh_joy()
        if msg is None:
            return
        requested_velocities = self._requested_velocities(msg)
        if not any(requested_velocities):
            self._waiting_for_neutral = False
            self._update_speed(msg)
            self._stop_jogging()
            return
        if self._waiting_for_neutral:
            return

        if self._feedback is not None and monotonic() - self._feedback_at >= self.MAX_FEEDBACK_AGE_SEC:
            self._motion_fault('Arm feedback expired. Center the controls to resume.')
            return

        # Releasing one joint or reversing it anchors its target to the actual pose.
        reanchor = any(
            self._jog_velocities[i] * requested_velocities[i] <= 0
            for i in self._active_joints
        )
        if self._feedback is None or reanchor:
            self._refresh_feedback()
            if self._feedback is None:
                return
            # The stick may have moved while the serial read was in progress.
            msg = self._fresh_joy()
            if msg is None:
                return
            requested_velocities = self._requested_velocities(msg)

        joint_angles = self._feedback
        self._update_speed(msg)
        active_joints = {index for index, velocity in enumerate(requested_velocities) if velocity}
        if not active_joints:
            self._stop_jogging()
            return

        # Integrate the time between commands, including the variable feedback wait.
        # Cap it so an overrun never produces a large catch-up step.
        elapsed = self.CONTROL_PERIOD_SEC
        if self._last_command_at is not None:
            elapsed = min(self.MAX_JOG_STEP_SEC, monotonic() - self._last_command_at)
        previous_targets = self._target_joint_angles or joint_angles
        target_joint_angles = list(previous_targets)
        jog_velocities = [0.0] * len(self.JOINT_LIMITS_DEG)
        for index, requested in enumerate(requested_velocities):
            measured = joint_angles[index]
            if not requested:
                if index in self._active_joints:
                    target_joint_angles[index] = measured
                continue

            current = self._jog_velocities[index]
            target = previous_targets[index]
            if current * requested < 0.0:
                # Discard the old lead before ramping in the opposite direction.
                current = 0.0
                target = measured
            velocity = self._ramp_velocity(current, requested, elapsed)
            jog_velocities[index] = velocity
            target_joint_angles[index] = self._advance_joint_target(
                target, measured, velocity * elapsed
            )

        target_joint_angles = [
            min(upper, max(lower, target))
            for target, (lower, upper) in zip(target_joint_angles, self.JOINT_LIMITS_DEG)
        ]

        self.get_logger().debug(
            f'Measured {joint_angles} -> target {target_joint_angles} at speed {self.speed}'
        )
        try:
            with self._time_serial_call('send_angles'):
                self._hardware.set_joint_angles(target_joint_angles, self.speed)
        except (OSError, ValueError) as error:
            self._motion_fault(f'Arm command failed: {error}', force_stop=True)
            return
        self._last_command_at = monotonic()
        self._target_joint_angles = target_joint_angles
        self._active_joints = active_joints
        self._jog_velocities = jog_velocities
        self._ticks_since_feedback += 1
        if (
            self._ticks_since_feedback >= self.FEEDBACK_EVERY_TICKS
            or self._serial_timings.get('get_angles', 0.0) >= self.CONTROL_PERIOD_SEC
        ):
            self._feedback = None
        # A 40 ms read must not consume the gap before the next serial request.
        self.timer.reset()


    def publish_joint_states(self, joint_angles_rad: Sequence[float]) -> None:
        """Publish the six measured positions in radians on ``joint_states``."""
        # TODO: Publish a timestamped JointState with matching joint names and positions.
        
        raise NotImplementedError

    def validate_joint_limits(self, joint_angles_deg: Sequence[float]) -> bool:
        """Check six positions in degrees against the configured JetCobot limits."""
        return len(joint_angles_deg) == len(self.JOINT_LIMITS_DEG) and all(
            lower <= angle <= upper
            for angle, (lower, upper) in zip(joint_angles_deg, self.JOINT_LIMITS_DEG)
        )

    def emergency_stop(self) -> None:
        """Latch a software stop and request a stop from the hardware interface."""
        # TODO: Inhibit further motion, discard pending inputs, and call ArmHardware.stop().
        raise NotImplementedError

    def begin_shutdown(self) -> None:
        """Inhibit further jog commands while the executor drains its callbacks."""
        self._closing.set()


def main(args: list[str] | None = None) -> None:
    """Run teleoperation and request a clean stop before closing the serial port."""
    rclpy.init(args=args)
    hardware = ArmHardware()
    controller = None
    executor = None
    try:
        print("Connecting arm hardware")
        hardware.connect()
        print("Connection successful")
        controller = ArmController(hardware)
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(controller)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if controller is not None:
                controller.begin_shutdown()
            if executor is not None:
                executor.shutdown()
            if controller is not None:
                controller._stop_jogging()
                controller.destroy_node()
        finally:
            try:
                hardware.disconnect()
            finally:
                rclpy.try_shutdown()


if __name__ == '__main__':
    main()
