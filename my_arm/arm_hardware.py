"""Define the serial hardware interface independently of ROS 2."""

from math import isfinite
from typing import Any, Sequence

from pymycobot.common import ProtocolCode
from pymycobot.error import MyCobotDataException
from pymycobot.mycobot import MyCobot as LegacyMyCobot


class MyCobot(LegacyMyCobot):
    """Keep the exact class name used by pymycobot 4.0.4 for joint validation."""

    ANGLE_REPLY_TIMEOUT_SEC = 0.12

    def _read(self, genre: int) -> bytes:
        """Fail a missing angle reply before the SDK can retry for 1.5 seconds."""
        if genre != ProtocolCode.GET_ANGLES:
            return super()._read(genre)
        reply = super()._read(genre, timeout=self.ANGLE_REPLY_TIMEOUT_SEC)
        if not reply:
            raise TimeoutError(f'No joint angle reply within {self.ANGLE_REPLY_TIMEOUT_SEC} s')
        return reply

    def _res(self, real_command: list[int], has_reply: bool, genre: int) -> Any:
        """Skip reply retries only for the JetCobot's unacknowledged jog and stop."""
        if genre == ProtocolCode.GET_ANGLES:
            # Discard any late reply from a previous request before querying again.
            self._serial_port.reset_input_buffer()
        if genre not in (ProtocolCode.SEND_ANGLES, ProtocolCode.STOP):
            return super()._res(real_command, has_reply, genre)

        # The SDK has validated and encoded the packet and holds the serial lock.
        # Write directly so serial errors reach the controller's stop/retry logic.
        packet = bytes(real_command)
        if self._serial_port.write(packet) != len(packet):
            raise OSError('Incomplete JetCobot serial write')
        return None


class ArmHardware:
    def __init__(self, port: str = '/dev/ttyUSB0', baud_rate: int = 1_000_000) -> None:
        self._port = port
        self._baud_rate = baud_rate
        self.mc = None
        # might want to save joint angle min and maxes

    def connect(self) -> None:
        # Bound each byte read so the SDK can check the full reply deadline.
        self.mc = MyCobot(self._port, self._baud_rate, timeout=0.01)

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
