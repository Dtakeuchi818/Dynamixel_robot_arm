"""同時に1つの指令元だけへ制御権を与えるモード管理ノード。"""

from __future__ import annotations

from time import monotonic
import math
from uuid import uuid4

import rclpy
from dynamixel_arm_interfaces.msg import ArmStatus
from dynamixel_arm_interfaces.srv import AcquireControl, Recover, ReleaseControl, SetControlMode, Stop
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import SetBool
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


MODES = {"DISABLED", "HOLD", "TRAJECTORY", "FAULT", "MANUAL_FREE", "TORQUE_SWITCHING"}


class ModeManager(Node):
    """モード、制御権所有者、期限切れを一元管理する。"""

    def __init__(self) -> None:
        super().__init__("mode_manager")
        self.declare_parameter("initial_mode", "HOLD")
        self.declare_parameter("default_lease_timeout_sec", 1.0)
        self._mode = str(self.get_parameter("initial_mode").value)
        if self._mode not in {"HOLD", "TRAJECTORY", "DISABLED", "FAULT"}:
            raise RuntimeError(f"不明なinitial_modeです: {self._mode}")
        self._manual_pending = False
        self._manual_client = self.create_client(SetBool, "hardware/manual_hold")
        self.create_service(SetBool, "manual_hold", self._manual_hold,
                            callback_group=ReentrantCallbackGroup())
        self._owner = ""
        self._token = ""
        self._lease_timeout = float(self.get_parameter("default_lease_timeout_sec").value)
        self._last_heartbeat = monotonic()
        self._fault_message = ""

        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._mode_pub = self.create_publisher(String, "control_mode", latched_qos)
        self._status_pub = self.create_publisher(ArmStatus, "arm_status", latched_qos)
        self.create_subscription(String, "control_heartbeat", self._on_heartbeat, 10)
        self.create_service(AcquireControl, "acquire_control", self._acquire)
        self.create_service(ReleaseControl, "release_control", self._release)
        self.create_service(SetControlMode, "set_control_mode", self._set_mode)
        self.create_service(Stop, "stop", self._stop)
        self.create_service(Recover, "recover", self._recover)
        self.create_timer(0.1, self._check_lease)
        self._publish_state()

    def _publish_state(self) -> None:
        mode = String()
        mode.data = self._mode
        self._mode_pub.publish(mode)
        status = ArmStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.mode = self._mode
        status.control_owner = self._owner
        status.ready = self._mode in {"HOLD", "TRAJECTORY"}
        status.faulted = self._mode == "FAULT"
        status.message = self._fault_message or "正常"
        self._status_pub.publish(status)

    async def _manual_hold(self, request, response):
        target = 'HOLD' if request.data else 'MANUAL_FREE'
        allowed = {'HOLD', 'MANUAL_FREE'} if request.data else {'HOLD', 'MANUAL_FREE', 'TRAJECTORY', 'DISABLED', 'FAULT'}
        if self._manual_pending or self._mode not in allowed or (request.data and self._token):
            response.message = '切替中または姿勢保持へ移行できない状態です'
            return response
        if self._mode == target:
            response.success = True
            response.message = f'状態: {target}'
            return response
        if not self._manual_client.service_is_ready():
            response.message = '実機の手動調整サービスが利用できません（simulatorは非対応）'
            return response
        # 解放要求を優先し、旧クライアントのrelease/mode変更/heartbeatを無効化する。
        self._owner = ''
        self._token = ''
        self._manual_was_used = True
        self._manual_pending = True
        self._mode = 'TORQUE_SWITCHING'
        self._publish_state()
        try:
            result = await self._manual_client.call_async(request)
            response.success = result.success
            response.message = result.message
            # stopが割り込んだ場合にFAULTを上書きしない。
            if self._mode == 'TORQUE_SWITCHING':
                self._mode = target if result.success else 'FAULT'
                if not result.success:
                    self._fault_message = result.message
        except Exception as exc:
            self._mode = 'FAULT'
            self._fault_message = str(exc)
            response.message = str(exc)
        finally:
            self._manual_pending = False
            self._publish_state()
        return response

    def _acquire(self, request, response):
        if self._manual_pending or self._mode in {'MANUAL_FREE', 'TORQUE_SWITCHING'}:
            response.message = '手動調整中です。hで姿勢を保持してから実行してください'
            return response
        if not request.owner.strip() or not math.isfinite(request.timeout_sec) or request.timeout_sec <= 0:
            response.message = "ownerと正の有限なtimeout_secが必要です"
            return response
        if request.mode not in {"HOLD", "TRAJECTORY"}:
            response.message = f"取得できないモードです: {request.mode}"
            return response
        lease_alive = self._token and monotonic() - self._last_heartbeat <= self._lease_timeout
        if lease_alive:
            response.message = f"{self._owner} が制御中です"
            return response
        if self._mode == "FAULT":
            response.message = "FAULTをrecoverしてから制御権を取得してください"
            return response
        self._owner = request.owner
        self._token = uuid4().hex
        self._lease_timeout = max(float(request.timeout_sec), 0.1)
        self._last_heartbeat = monotonic()
        self._mode = request.mode
        response.accepted = True
        response.token = self._token
        response.message = "制御権を取得しました"
        self._publish_state()
        return response

    def _release(self, request, response):
        if request.token != self._token or not self._token:
            response.message = "制御トークンが一致しません"
            return response
        self._owner = ""
        self._token = ""
        self._mode = "HOLD"
        response.success = True
        response.message = "制御権を解放し、HOLDへ移行しました"
        self._publish_state()
        return response

    def _set_mode(self, request, response):
        if request.token != self._token or not self._token:
            response.message = "制御トークンが一致しません"
            return response
        if request.mode not in {"HOLD", "TRAJECTORY", "DISABLED"}:
            response.message = f"不明または禁止されたモードです: {request.mode}"
            return response
        self._mode = request.mode
        response.success = True
        response.message = f"{request.mode}へ移行しました"
        self._publish_state()
        return response

    def _stop(self, request, response):
        self._fault_message = request.reason or "ソフトウェア停止要求"
        self._mode = "FAULT"
        self._owner = ""
        self._token = ""
        response.success = True
        response.message = "FAULTへ移行しました"
        self._publish_state()
        return response

    def _recover(self, request, response):
        if self._manual_pending:
            response.message = "トルク切替完了を待ってください"
            return response
        if self._mode != "FAULT":
            response.message = "現在FAULTではありません"
            return response
        self._fault_message = ""
        self._mode = "MANUAL_FREE" if getattr(self, "_manual_was_used", False) else "HOLD"
        response.success = True
        response.message = f"{request.requester}の要求により{self._mode}へ復旧しました"
        self._publish_state()
        return response

    def _on_heartbeat(self, message: String) -> None:
        if message.data == self._token and self._token:
            self._last_heartbeat = monotonic()

    def _check_lease(self) -> None:
        if self._token and monotonic() - self._last_heartbeat > self._lease_timeout:
            self.get_logger().warning(f"{self._owner}の制御権が期限切れになりました")
            self._owner = ""
            self._token = ""
            self._mode = "HOLD"
            self._publish_state()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ModeManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

