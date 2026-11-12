"""Enterは受信した実測状態を反転し、未受信なら指令しない。"""
from unittest.mock import MagicMock, patch

import pytest
from std_msgs.msg import Bool
from dynamixel_arm_tools import gripper_keyboard as keyboard


@pytest.mark.parametrize('state,key,expected', [
    (True, '\n', False), (False, '\n', True),
    (True, '\r', False), (False, '\r', True),
    (None, '\n', None), (None, 'o', False), (None, 'c', True),
    (None, 'f', None), (None, 'h', None),
])
def test_key_uses_measured_state(state, key, expected):
    node = MagicMock()
    stream = MagicMock()
    stream.read.side_effect = [key, 'q']

    def subscribe(message_type, topic, callback, depth):
        if topic == 'control_mode':
            return
        assert topic == 'gripper/is_closed'
        if state is not None:
            callback(Bool(data=state))

    node.create_subscription.side_effect = subscribe
    with patch.object(keyboard, 'Node', return_value=node), \
         patch.object(keyboard.sys, 'argv', ['gripper_keyboard']), \
         patch.object(keyboard.sys, 'stdin', stream), \
         patch.object(keyboard, 'rclpy') as ros, \
         patch.object(keyboard, 'termios'), \
         patch.object(keyboard, 'tty'), \
         patch.object(keyboard.select, 'select', return_value=([stream], [], [])):
        ros.ok.return_value = True
        keyboard.main()
    if key in ('f', 'h'):
        client = node.create_client.return_value
        client.call_async.assert_called_once()
        assert client.call_async.call_args.args[0].data is (key == 'h')
    publisher = node.create_publisher.return_value
    if expected is None:
        publisher.publish.assert_not_called()
    else:
        publisher.publish.assert_called_once()
        assert publisher.publish.call_args.args[0].data is expected
