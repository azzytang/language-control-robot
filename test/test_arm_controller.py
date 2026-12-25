"""Exercise jog timing with a fake arm and manual timer ticks."""

from unittest import TestCase
from unittest.mock import Mock, patch

import rclpy
from sensor_msgs.msg import Joy

from my_arm.arm_controller import ArmController
from my_arm.arm_hardware import ArmHardware


class TestJogTiming(TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.now = 0.0
        clock = patch('my_arm.arm_controller.monotonic', side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.arm = Mock(spec=ArmHardware)
        self.arm.get_joint_angles.return_value = (0.0,) * 6
        self.node = ArmController(self.arm)
        self.addCleanup(self.node.destroy_node)
        self.tick(0, 0.0)
        self.arm.get_joint_angles.assert_not_called()
        self.arm.set_joint_angles.assert_not_called()

    def tick(self, index, x=1.0, y=0.0):
        self.now = index * self.node.CONTROL_PERIOD_SEC
        self.node.joystick_callback(Joy(axes=[x, y] + [0.0] * 6, buttons=[0] * 12))
        self.node.control_loop()

    def test_steady_jog_spaces_queries_after_writes_and_limits_lead(self):
        writes = []
        delays = iter([0.029, 0.035, 0.041, 0.035, 0.035] * 2)

        def read():
            if writes:
                self.assertAlmostEqual(self.now - writes[-1], 0.06)
            self.now += next(delays)
            return (0.0,) * 6

        def send(angles, speed):
            if writes:
                self.assertGreaterEqual(self.now - writes[-1], 0.05999)
            self.now += 0.001
            writes.append(self.now)

        self.arm.get_joint_angles.side_effect = read
        self.arm.set_joint_angles.side_effect = send
        with patch.object(self.node.timer, 'reset') as reset:
            for _ in range(20):
                self.now += self.node.CONTROL_PERIOD_SEC
                self.node.joystick_callback(Joy(axes=[1.0] + [0.0] * 7, buttons=[0] * 12))
                self.node.control_loop()
                reset.assert_called_once()
                reset.reset_mock()
        self.assertEqual(len(writes), 20)
        self.assertEqual(self.arm.get_joint_angles.call_count, 10)
        self.assertEqual(self.arm.set_joint_angles.call_args.args[0][0], 3.0)

    def test_release_and_restart_gets_new_pose(self):
        self.tick(1)
        self.tick(2, 0.0)
        self.arm.stop.assert_called_once()
        self.arm.get_joint_angles.assert_called_once()
        self.arm.get_joint_angles.return_value = (10.0,) * 6
        self.tick(3)
        self.assertAlmostEqual(self.arm.set_joint_angles.call_args.args[0][0], 10.0864)

    def test_95_ms_read_skips_catch_up_and_forces_fresh_feedback(self):
        def read():
            self.now += 0.095
            return (0.0,) * 6

        self.arm.get_joint_angles.side_effect = read
        with patch.object(self.node.timer, 'reset') as reset:
            self.tick(1)
            reset.assert_called_once()
        self.arm.set_joint_angles.assert_called_once()
        self.arm.stop.assert_not_called()
        self.assertIsNone(self.node._feedback)

    def test_reversal_and_partial_release_use_fresh_pose(self):
        self.tick(1, 1.0, 1.0)
        self.arm.get_joint_angles.return_value = (2.0,) * 6
        self.tick(2, -1.0, 0.0)
        angles = self.arm.set_joint_angles.call_args.args[0]
        self.assertAlmostEqual(angles[0], 1.9136)
        self.assertEqual(angles[1], 2.0)

    def test_stale_cache_stops_until_neutral(self):
        self.tick(1)
        self.tick(5)
        self.tick(6)
        self.arm.stop.assert_called_once()
        self.arm.set_joint_angles.assert_called_once()
        self.tick(7, 0.0)
        self.tick(8)
        self.assertEqual(self.arm.set_joint_angles.call_count, 2)

    def test_release_during_periodic_read_stops_in_same_tick(self):
        def read():
            self.node.joystick_callback(Joy(axes=[0.0] * 8, buttons=[0] * 12))
            return (0.0,) * 6

        self.tick(1)
        self.tick(2)
        self.arm.get_joint_angles.side_effect = read
        self.tick(3)
        self.arm.stop.assert_called_once()
        self.tick(4, 0.0)
        self.assertEqual(self.arm.set_joint_angles.call_count, 2)
        self.arm.stop.assert_called_once()

    def test_failed_read_invalidates_cached_angles(self):
        self.tick(1)
        self.tick(2)
        self.arm.get_joint_angles.side_effect = OSError('No response')
        self.tick(3)
        self.tick(4)
        self.arm.stop.assert_called_once()
        self.assertEqual(self.arm.set_joint_angles.call_count, 2)
        self.assertIsNone(self.node._feedback)

    def test_cached_tick_still_checks_joystick_timeout(self):
        self.tick(1)
        self.now += self.node.JOY_TIMEOUT_SEC
        self.node.control_loop()
        self.arm.stop.assert_called_once()
        self.arm.set_joint_angles.assert_called_once()
        self.arm.get_joint_angles.assert_called_once()

    def test_slow_feedback_stops_even_with_fresh_input(self):
        def delayed_read():
            self.now += 0.52
            self.node.joystick_callback(Joy(axes=[1.0] + [0.0] * 7, buttons=[0] * 12))
            return (0.0,) * 6

        self.tick(1)
        self.tick(2)
        self.arm.get_joint_angles.side_effect = delayed_read
        self.tick(3)
        self.arm.stop.assert_called_once()
        self.tick(14)
        self.assertEqual(self.arm.set_joint_angles.call_count, 2)
