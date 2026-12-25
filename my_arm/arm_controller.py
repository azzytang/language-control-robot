from math import copysign
from math import isfinite
from typing import Sequence

from my_arm.arm_hardware import ArmHardware
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from sensor_msgs.msg import Joy


class ArmController(Node):

    def __init__(self, hardware: ArmHardware | None = None) -> None:
        print("initializing arm controller")
        super().__init__('arm_controller')
        self._hardware = hardware if hardware is not None else ArmHardware()
        self.publisher_ = self.create_publisher(JointState, 'joint_states', 10)
        self.controller_subscription = self.create_subscription(Joy , 'joy', self.joystick_callback, 10)
        timer_period = 0.25
        self.timer = self.create_timer(timer_period, self.control_loop)
        self.controller_axes = None
        self.controller_buttons = None
        self._target_joint_angles: list[float] | None = None
        self.speed = 20 # speed of arm from 0 to 100 (mm/s)

        self.JOYSTICK_TRESH = 0.2 # basically joystick sensitivity, higher -> less sensitive, lower -> more
        self.ANGLE_INCREMENT = 1.0  # Degrees per tick at full stick deflection or on the D-pad.
        self.MAX_TARGET_LEAD_DEG = 2.0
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
        self.controller_buttons = msg.buttons
        self.controller_axes = msg.axes
        print("joystick callback")
        print(self.controller_buttons)
        print(self.controller_axes)

    def _stick_increment(self, axis_value: float) -> float:
        magnitude = abs(axis_value)
        if not isfinite(magnitude) or magnitude <= self.JOYSTICK_TRESH:
            return 0.0

        active_range = 1.0 - self.JOYSTICK_TRESH
        deflection = (min(magnitude, 1.0) - self.JOYSTICK_TRESH) / active_range
        return copysign(deflection * self.ANGLE_INCREMENT, axis_value)

    def _advance_joint_target(self, target: float, measured: float, step: float) -> float:
        """Limit new motion in the requested direction when the joint lags behind."""
        if step > 0.0:
            remaining = measured + self.MAX_TARGET_LEAD_DEG - target
            return target + min(step, max(0.0, remaining))
        if step < 0.0:
            remaining = target - (measured - self.MAX_TARGET_LEAD_DEG)
            return target - min(-step, max(0.0, remaining))
        return target

    def control_loop(self) -> None:
        print("control loop running")
        if self.controller_axes and self.controller_buttons:
            if len(self.controller_axes) < 8 or len(self.controller_buttons) < 12:
                print(
                    f"Skipping joystick input with {len(self.controller_axes)} axes and "
                    f"{len(self.controller_buttons)} buttons. Expected at least 8 and 12."
                )
                return

            left_x, left_y, right_x, right_y = self.controller_axes[:4]
            trigger_r, trigger_l = self.controller_axes[4:6]
            dpad_x, dpad_y = self.controller_axes[6:8]
            a, b = self.controller_buttons[:2]
            x, y = self.controller_buttons[3:5]
            shoulder_l, shoulder_r = self.controller_buttons[6:8]
            select, start = self.controller_buttons[10:12]


            joint_steps = [
                self._stick_increment(left_x),
                self._stick_increment(left_y),
                self._stick_increment(right_y),
                self._stick_increment(right_x),
                0.0,
                0.0,
            ]

            # joint 5
            if dpad_y > 0:
                joint_steps[4] = self.ANGLE_INCREMENT
            elif dpad_y < 0:
                joint_steps[4] = -self.ANGLE_INCREMENT

            # joint 6
            if dpad_x > 0:
                joint_steps[5] = -self.ANGLE_INCREMENT
            elif dpad_x < 0:
                joint_steps[5] = self.ANGLE_INCREMENT

            # update speed
            if trigger_l < 0:
                if self.speed < 100:
                    self.speed += 1
                    print(f"SPEED INC: {self.speed}")
                else:
                    print("UNABLE TO INC SPEED, SPEED IS 100")
            if shoulder_l:
                if self.speed > 0:
                    self.speed -= 1
                    print(f"SPEED DEC: {self.speed}")
                else:
                    print("UNABLE TO DEC SPEED, SPEED IS 0")

            if self._target_joint_angles is None and not any(joint_steps):
                return

            joint_angles = self._hardware.get_joint_angles()
            if (
                not isinstance(joint_angles, (list, tuple))
                or len(joint_angles) != 6
                or any(not isinstance(angle, (int, float)) or not isfinite(angle)
                       for angle in joint_angles)
            ):
                print(f"Skipping command after invalid joint feedback {joint_angles!r}")
                return

            previous_targets = self._target_joint_angles
            if previous_targets is None:
                previous_targets = list(joint_angles)

            target_joint_angles = [
                self._advance_joint_target(target, measured, step)
                for target, measured, step in zip(previous_targets, joint_angles, joint_steps)
            ]
            print(f"Measured {joint_angles} -> target {target_joint_angles} at speed {self.speed}")
            self._hardware.set_joint_angles(target_joint_angles, self.speed)
            self._target_joint_angles = target_joint_angles


    def publish_joint_states(self, joint_angles_rad: Sequence[float]) -> None:
        """Publish the six measured positions in radians on ``joint_states``."""
        # TODO: Publish a timestamped JointState with matching joint names and positions.
        
        raise NotImplementedError

    def validate_joint_limits(self, joint_angles_rad: Sequence[float]) -> bool:
        """Return whether all six positions are finite and within configured limits."""
        # TODO: Check each position in radians against its configured joint bounds.
        raise NotImplementedError

    def emergency_stop(self) -> None:
        """Latch a software stop and request a stop from the hardware interface."""
        # TODO: Inhibit further motion, discard pending inputs, and call ArmHardware.stop().
        raise NotImplementedError


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    controller = None
    try:
        print("Initalizing arm hardware")
        hardware = ArmHardware()
        print("Connecting arm hardware")
        hardware.connect()
        print("Connection successful")
        controller = ArmController(hardware)
        rclpy.spin(controller)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if controller is not None:
            controller.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
