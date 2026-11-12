"""SDKが成功と報告した短い応答でも通信エラーとして扱う。"""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from dynamixel_arm_core.exceptions import CommunicationError
from dynamixel_arm_core.transport.dynamixel_sdk import DynamixelSdkTransport


@pytest.mark.parametrize('length', [1, 2, 4])
@pytest.mark.parametrize('truncated', [False, True])
def test_sync_read_validates_payload_and_cleans_up(length, truncated):
    payload = bytes(range(length - int(truncated)))
    group = Mock()
    group.data_dict = {7: list(payload)}
    group.txRxPacket.return_value = 0
    group.getData.return_value = int.from_bytes(payload, 'little')
    transport = DynamixelSdkTransport.__new__(DynamixelSdkTransport)
    transport._sdk = SimpleNamespace(COMM_SUCCESS=0, GroupSyncRead=Mock(return_value=group))
    transport._port = Mock()
    transport._packet = Mock()
    if truncated:
        with pytest.raises(CommunicationError, match=f'ID 7.*address=116, expected={length}, received={len(payload)}'):
            transport.sync_read([7], 116, length)
        group.getData.assert_not_called()
    else:
        assert transport.sync_read([7], 116, length) == {7: payload}
    group.clearParam.assert_called_once()


def test_sync_read_cleans_up_on_packet_error():
    group = Mock()
    group.txRxPacket.return_value = -1
    transport = DynamixelSdkTransport.__new__(DynamixelSdkTransport)
    transport._sdk = SimpleNamespace(COMM_SUCCESS=0, GroupSyncRead=Mock(return_value=group))
    transport._port = Mock()
    transport._packet = Mock()
    transport._packet.getTxRxResult.return_value = 'Incorrect status packet!'
    with pytest.raises(CommunicationError, match=r'Incorrect status packet.*ids=\[7\], address=116, length=4'):
        transport.sync_read([7], 116, 4)
    group.getData.assert_not_called()
    group.clearParam.assert_called_once()
