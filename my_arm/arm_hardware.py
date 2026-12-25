"""Define the serial hardware interface independently of ROS 2."""

from math import isfinite
from typing import Sequence

from pymycobot.error import MyCobotDataException
from pymycobot.mycobot import MyCobot


class ArmHardware:
    def __init__(self, port: str = '/dev/ttyUSB0', baud_rate: int = 1_000_000) -> None:
        self._port = port
        self._baud_rate = baud_rate
        self.mc = None
        # might want to save joint angle min and maxes

    def connect(self) -> None:
        self.mc = MyCobot(self._port, self._baud_rate)

    def disconnect(self) -> None:
        if self.mc is None: return

        self.mc.close()
        self.mc = None

    def get_joint_angles(self) -> tuple[float, ...]:
        """Read six finite joint angles in degrees."""
        if self.mc is None:
            raise ConnectionError('Arm hardware is disconnected')

        angles = self.mc.get_angles()
        if not isinstance(angles, (list, tuple)) or len(angles) != 6:
            raise OSError(f'Expected six measured joint angles, got {angles!r}')
        if any(not isinstance(angle, (int, float)) or not isfinite(angle) for angle in angles):
            raise OSError(f'Invalid joint angle feedback {angles!r}')
        return tuple(float(angle) for angle in angles)

    def get_end_effector_pose(self) -> tuple[float, float, float, float, float, float]:
        """Read the base-frame pose as x, y, z in mm and rx, ry, rz in degrees."""
        # TODO: Read get_coords() and handle missing or malformed feedback.
        end_effector_post = self.mc.get_coords()
        return end_effector_post

    def set_joint_angle(self, joint_id: int, angle_deg: float, speed: int) -> None:
        self.mc.send_angle(joint_id, angle_deg, speed)


    def set_joint_angles(self, angles_deg: Sequence[float], speed: int) -> None:
        """Send a six-joint target in degrees and report SDK validation errors."""
        if self.mc is None:
            raise ConnectionError('Arm hardware is disconnected')

        try:
            self.mc.send_angles(list(angles_deg), speed)
        except MyCobotDataException as error:
            raise ValueError(f'MyCobot rejected the joint command: {error}') from error

    def set_gripper(self, value: int, speed: int) -> None:
        """Request a gripper position and speed in the device's native units."""
        # TODO: Validate the device range and call set_gripper_value() separately.
        raise NotImplementedError

    def get_error_status(self) -> int:
        error_code = self.mc.get_error_information()
        if error_code == 0:
            print("No error information.")
        elif error_code >= 1 and error_code <= 6:
            print(f"Joint {error_code} exceeds the limit.")
        elif error_code >= 16 and error_code <= 19:
            print("Collision protection.")
        elif error_code == 32: 
            print("There is no solution for the inverse kinematics.")
        elif error_code == 33 or error_code == 34: 
            print("There is no adjacent solution for linear motion.")
        else:
            print(f"Error code {error_code} not recognized")
        return self.mc.get_error_information()

    def stop(self) -> None:
        self.mc.stop()
