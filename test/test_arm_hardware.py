"""Exercise the legacy SDK with a simulated JetCobot serial port."""

from unittest import TestCase
from unittest.mock import call, patch

from my_arm.arm_hardware import ArmHardware


class TestArmHardware(TestCase):
    """Check the serial behavior of the commands used by gamepad control."""

    def setUp(self) -> None:
        """Replace the serial device before constructing the SDK client."""
        self.arm = ArmHardware()
        with patch('serial.Serial') as serial, patch('time.sleep'):
            self.port = serial.return_value
            self.port.write.side_effect = len
            self.port.read.side_effect = AssertionError('Unexpected serial read')
            self.arm.connect()
        self.addCleanup(self.arm.disconnect)
        self.port.write.assert_not_called()

    def test_jog_and_stop_write_once_without_reading(self) -> None:
        self.arm.set_joint_angles([1, -2, 3, -4, 5, -6], 20)
        self.arm.stop()
        self.assertEqual(self.port.write.call_args_list, [
            call(bytes.fromhex('FE FE 0F 22 00 64 FF 38 01 2C FE 70 01 F4 FD A8 14 FA')),
            call(bytes.fromhex('FE FE 02 29 FA')),
        ])
        self.port.read.assert_not_called()

    def test_feedback_still_reads_and_decodes_response(self) -> None:
        reply = bytes.fromhex('FE FE 0E 20 00 64 FF 38 01 2C FE 70 01 F4 FD A8 FA')
        self.port.read.side_effect = [bytes([byte]) for byte in reply]
        self.assertEqual(self.arm.get_joint_angles(), (1, -2, 3, -4, 5, -6))

    def test_missing_feedback_fails_after_one_short_attempt(self) -> None:
        self.port.read.side_effect = None
        self.port.read.return_value = b''
        self.assertLessEqual(self.port.timeout, 0.01)
        with patch('pymycobot.common.time.time', side_effect=[0.0, 0.0, 0.13]):
            with self.assertRaises(TimeoutError):
                self.arm.get_joint_angles()
        self.port.write.assert_called_once()
        self.port.reset_input_buffer.assert_called_once()
        self.arm.stop()
        self.assertEqual(self.port.write.call_args, call(bytes.fromhex('FE FE 02 29 FA')))

    def test_valid_reply_at_95_ms_is_accepted(self) -> None:
        reply = bytes.fromhex('FE FE 0E 20 00 64 FF 38 01 2C FE 70 01 F4 FD A8 FA')
        self.port.read.side_effect = [b''] + [bytes([byte]) for byte in reply]
        times = [0.0, 0.0] + [0.095] * len(reply)
        with patch('pymycobot.common.time.time', side_effect=times):
            self.assertEqual(self.arm.get_joint_angles(), (1, -2, 3, -4, 5, -6))
        self.port.write.assert_called_once()

    def test_invalid_targets_never_reach_serial_port(self) -> None:
        for angles, speed in [([0] * 5, 20), ([200] * 6, 20), ([0] * 6, 101)]:
            with self.assertRaises(ValueError):
                self.arm.set_joint_angles(angles, speed)
        self.port.write.assert_not_called()

    def test_write_failures_reach_controller(self) -> None:
        self.port.write.side_effect = [OSError('Disconnected'), 1]
        with self.assertRaises(OSError):
            self.arm.set_joint_angles([0] * 6, 20)
        with self.assertRaises(OSError):
            self.arm.stop()
