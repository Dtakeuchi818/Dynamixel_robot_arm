"""手動状態は制御権取得と競合せず、同じキーの再要求は無操作。"""
import asyncio
from types import SimpleNamespace
from unittest.mock import MagicMock
from dynamixel_arm_control.mode_manager import ModeManager


def node(mode='HOLD'):
    n = MagicMock(spec=ModeManager)
    n._mode = mode
    n._token = ''
    n._manual_pending = False
    n._manual_client = MagicMock()
    n._manual_client.service_is_ready.return_value = True
    return n


def test_manual_transition_and_idempotence():
    n = node()
    loop = asyncio.new_event_loop()
    try:
        result = loop.create_future()
        result.set_result(SimpleNamespace(success=True, message='free'))
        n._manual_client.call_async.return_value = result
        for _ in range(2):
            response = SimpleNamespace(success=False, message='')
            loop.run_until_complete(ModeManager._manual_hold(n, SimpleNamespace(data=False), response))
            assert response.success
            assert n._mode == 'MANUAL_FREE'
        n._manual_client.call_async.assert_called_once()
    finally:
        loop.close()


def test_manual_rejects_acquire_and_busy_rejects_hold():
    n = node('MANUAL_FREE')
    response = SimpleNamespace(accepted=False, message='')
    ModeManager._acquire(n, SimpleNamespace(), response)
    assert not response.accepted
    n._mode = 'TRAJECTORY'
    response = SimpleNamespace(success=False, message='')
    asyncio.run(ModeManager._manual_hold(n, SimpleNamespace(data=True), response))
    assert not response.success
    n._manual_client.call_async.assert_not_called()


def test_failed_hold_faults_and_does_not_enable_acquire():
    n = node('MANUAL_FREE')
    loop = asyncio.new_event_loop()
    try:
        result = loop.create_future()
        result.set_result(SimpleNamespace(success=False, message='現在角が可動域外'))
        n._manual_client.call_async.return_value = result
        response = SimpleNamespace(success=False, message='')
        loop.run_until_complete(ModeManager._manual_hold(n, SimpleNamespace(data=True), response))
        assert not response.success
        assert n._mode == 'FAULT'
        assert not n._manual_pending
        assert n._fault_message == response.message
    finally:
        loop.close()


def test_switching_blocks_new_requests():
    n = node('TORQUE_SWITCHING')
    n._manual_pending = True
    response = SimpleNamespace(success=False, message='')
    asyncio.run(ModeManager._manual_hold(n, SimpleNamespace(data=True), response))
    assert not response.success
    n._manual_client.call_async.assert_not_called()
    response = SimpleNamespace(accepted=False, message='')
    ModeManager._acquire(n, SimpleNamespace(), response)
    assert not response.accepted


def test_free_revokes_active_owner_and_old_token_cannot_restore_motion():
    n = node('TRAJECTORY')
    n._owner = 'trajectory_executor'
    n._token = 'old-token'
    loop = asyncio.new_event_loop()
    try:
        result = loop.create_future()
        result.set_result(SimpleNamespace(success=True, message='free'))
        n._manual_client.call_async.return_value = result
        response = SimpleNamespace(success=False, message='')
        loop.run_until_complete(ModeManager._manual_hold(n, SimpleNamespace(data=False), response))
        assert response.success
        assert n._mode == 'MANUAL_FREE'
        assert n._token == n._owner == ''
        response = SimpleNamespace(success=False, message='')
        ModeManager._release(n, SimpleNamespace(token='old-token'), response)
        assert not response.success
        ModeManager._set_mode(n, SimpleNamespace(token='old-token', mode='TRAJECTORY'), response)
        assert not response.success
        assert n._mode == 'MANUAL_FREE'
    finally:
        loop.close()
