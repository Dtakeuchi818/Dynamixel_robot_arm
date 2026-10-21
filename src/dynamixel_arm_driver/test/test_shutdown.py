"""終了シグナルがSDK通信を中断せず、Torque OFFと切断を行うことを確認する。"""

import signal
import unittest
from unittest.mock import MagicMock, patch
from types import SimpleNamespace

from dynamixel_arm_driver import motor_io_node
from dynamixel_arm_core.exceptions import CommunicationError, SafetyViolationError


class ShutdownTest(unittest.TestCase):
    def test_startup_clears_watchdog_before_setting_current_pose(self):
        node = MagicMock(spec=motor_io_node.MotorIoNode)
        node._teaching = 'off'
        node.bus = MagicMock()
        node.config = SimpleNamespace(read_only=False, torque_on_activate=True, gripper=None, joints=[
            SimpleNamespace(name='joint_2', lower_limit=-1.0, upper_limit=1.0)
        ])
        node.bus.read_snapshot.return_value = SimpleNamespace(
            joints={"joint_2": SimpleNamespace(position=0.25)}
        )
        motor_io_node.MotorIoNode._connect_safely(node)
        self.assertEqual(
            [call[0] for call in node.bus.method_calls],
            ['connect', 'set_torque', 'clear_watchdog', 'ensure_position_control', 'read_snapshot',
             'write_positions', 'configure_watchdog', 'set_torque'],
        )
        self.assertEqual(node.bus.method_calls[1].args, (False,))
        node.bus.write_positions.assert_called_once_with({'joint_2': 0.25})
        self.assertEqual(node.bus.method_calls[-1].args, (True,))

    def test_out_of_range_startup_does_not_command_clamped_pose(self):
        node = MagicMock(spec=motor_io_node.MotorIoNode)
        node._teaching = 'off'
        node.bus = MagicMock()
        node.config = SimpleNamespace(read_only=False, torque_on_activate=True, gripper=None, joints=[
            SimpleNamespace(name='gripper_joint', lower_limit=-0.5, upper_limit=0.87)
        ])
        node.bus.read_snapshot.return_value = SimpleNamespace(
            joints={'gripper_joint': SimpleNamespace(position=1.1)}
        )
        with self.assertRaises(SafetyViolationError):
            motor_io_node.MotorIoNode._connect_safely(node)
        node.bus.write_positions.assert_not_called()
        node.bus.set_torque.assert_called_once_with(False)

    def test_failed_watchdog_clear_never_enables_torque(self):
        node = MagicMock(spec=motor_io_node.MotorIoNode)
        node._teaching = 'off'
        node.bus = MagicMock()
        node.config = SimpleNamespace(read_only=False, torque_on_activate=True)
        node.bus.clear_watchdog.side_effect = CommunicationError('clear failed')
        with self.assertRaises(CommunicationError):
            motor_io_node.MotorIoNode._connect_safely(node)
        node.bus.set_torque.assert_called_once_with(False)
        node.bus.write_positions.assert_not_called()

    def test_signal_during_io_finishes_before_cleanup(self):
        events = []
        node = MagicMock(spec=motor_io_node.MotorIoNode)
        node.destroy_node.side_effect = lambda: events.append('destroy')

        def spin_once(*args, **kwargs):
            events.append('read_start')
            signal.raise_signal(signal.SIGINT)
            signal.raise_signal(signal.SIGTERM)
            events.append('read_finished')

        with patch.object(motor_io_node, 'MotorIoNode', return_value=node), \
                patch.object(motor_io_node.rclpy, 'init'), \
                patch.object(motor_io_node.rclpy, 'ok', return_value=True), \
                patch.object(motor_io_node.rclpy, 'spin_once', side_effect=spin_once), \
                patch.object(motor_io_node.rclpy, 'try_shutdown'):
            motor_io_node.main()
        self.assertEqual(events, ['read_start', 'read_finished', 'destroy'])

    def test_torque_failure_still_disconnects(self):
        node = MagicMock(spec=motor_io_node.MotorIoNode)
        node._teaching = 'off'
        node.bus = MagicMock()
        node._lock = MagicMock()
        node._timer = MagicMock()
        node._diagnostic_timer = MagicMock()
        node.bus.connected = True
        node.bus.set_torque.side_effect = CommunicationError('write failed')
        node.get_parameter.return_value.value = True
        with patch.object(motor_io_node.Node, 'destroy_node', return_value=True):
            motor_io_node.MotorIoNode.destroy_node(node)
        node.bus.disconnect.assert_called_once()
        node._stop_position_recording.assert_called_once()
        node._timer.cancel.assert_called_once()

    def test_torque_off_precedes_disconnect(self):
        node = MagicMock(spec=motor_io_node.MotorIoNode)
        node._teaching = 'off'
        node.bus = MagicMock()
        node._lock = MagicMock()
        node._timer = MagicMock()
        node._diagnostic_timer = MagicMock()
        node.bus.connected = True
        node.get_parameter.return_value.value = True
        with patch.object(motor_io_node.Node, 'destroy_node', return_value=True):
            motor_io_node.MotorIoNode.destroy_node(node)
        self.assertEqual(node.bus.method_calls[0][0], 'set_torque')
        self.assertEqual(node.bus.method_calls[0].args, (False,))
        self.assertEqual(node.bus.method_calls[1][0], 'disconnect')
        node._stop_position_recording.assert_called_once()
