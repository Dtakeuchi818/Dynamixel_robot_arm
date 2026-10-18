"""LeRobotや収録プログラムから使用する同期型クライアント。"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from copy import deepcopy
from threading import Lock, Thread
from time import monotonic, sleep

import rclpy
from dynamixel_arm_interfaces.msg import ArmStatus
from dynamixel_arm_interfaces.srv import AcquireControl, Recover, ReleaseControl, Stop
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .types import ArmObservation, ArmRuntimeStatus


class ArmClient:
    """ROS 2通信を隠蔽し、観測と位置指令を単純なPython APIで提供する。

    このクラスは内部Executorを別スレッドで動かすため、LeRobot側はROSのspinを
    管理しなくてよい。1プロセスにつき原則1インスタンスを使用すること。
    """

    def __init__(
        self,
        namespace: str = "/follower",
        owner: str = "lerobot",
        joint_names: Sequence[str] | None = None,
        state_topic: str = "joint_states",
    ) -> None:
        self._owns_rclpy = not rclpy.ok()
        if self._owns_rclpy:
            rclpy.init()
        self._node = Node("external_arm_client", namespace=namespace)
        self._owner = owner
        self._joint_names = list(joint_names or [
            "joint_1", "joint_2", "joint_3", "joint_4",
            "joint_5", "joint_6", "gripper_joint",
        ])
        self._lock = Lock()
        self._latest_joint_state: JointState | None = None
        self._observation_received_at: float | None = None
        self._latest_status: ArmStatus | None = None
        self._token = ""
        self._closed = False

        self._command_pub = self._node.create_publisher(JointState, "commands/lerobot", 10)
        self._heartbeat_pub = self._node.create_publisher(String, "control_heartbeat", 10)
        self._node.create_subscription(JointState, state_topic, self._on_joint_state, 10)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._node.create_subscription(ArmStatus, "arm_status", self._on_status, status_qos)
        self._acquire_client = self._node.create_client(AcquireControl, "acquire_control")
        self._release_client = self._node.create_client(ReleaseControl, "release_control")
        self._stop_client = self._node.create_client(Stop, "stop")
        self._recover_client = self._node.create_client(Recover, "recover")
        self._node.create_timer(0.2, self._publish_heartbeat)

        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self._node)
        self._spin_thread = Thread(target=self._executor.spin, name="arm-client-ros", daemon=True)
        self._spin_thread.start()

    def _on_joint_state(self, message: JointState) -> None:
        with self._lock:
            self._latest_joint_state = deepcopy(message)
            self._observation_received_at = monotonic()

    def _on_status(self, message: ArmStatus) -> None:
        with self._lock:
            self._latest_status = deepcopy(message)

    def _publish_heartbeat(self) -> None:
        if not self._token:
            return
        message = String()
        message.data = self._token
        self._heartbeat_pub.publish(message)

    @staticmethod
    def _wait_for_future(future, timeout_sec: float):
        """内部Executorが完了させるFutureを上限時間付きで待つ。"""

        deadline = monotonic() + timeout_sec
        while not future.done() and monotonic() < deadline:
            sleep(0.01)
        if not future.done():
            raise TimeoutError("ROSサービスの応答が時間内に返りませんでした")
        exception = future.exception()
        if exception is not None:
            raise RuntimeError("ROSサービス呼び出しに失敗しました") from exception
        return future.result()

    def _call(self, client, request, timeout_sec: float = 3.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            raise TimeoutError(f"サービスが見つかりません: {client.srv_name}")
        return self._wait_for_future(client.call_async(request), timeout_sec)

    def wait_until_ready(self, timeout_sec: float = 5.0) -> None:
        """関節状態と運用状態の最初の受信を待つ。"""

        deadline = monotonic() + timeout_sec
        while monotonic() < deadline:
            with self._lock:
                if self._latest_joint_state is not None and self._latest_status is not None:
                    return
            sleep(0.02)
        raise TimeoutError("アームの状態を受信できませんでした")

    def acquire_control(self, timeout_sec: float = 1.0) -> None:
        """LEROBOTモードの排他的制御権を取得する。"""

        request = AcquireControl.Request()
        request.owner = self._owner
        request.mode = "LEROBOT"
        request.timeout_sec = float(timeout_sec)
        response = self._call(self._acquire_client, request)
        if not response.accepted:
            raise RuntimeError(response.message)
        self._token = response.token
        self._publish_heartbeat()

    def release_control(self) -> None:
        """制御権を解放し、アームを現在位置保持へ移行させる。"""

        if not self._token:
            return
        request = ReleaseControl.Request()
        request.token = self._token
        response = self._call(self._release_client, request)
        if not response.success:
            raise RuntimeError(response.message)
        self._token = ""

    def observation(self, max_age_sec: float | None = None) -> ArmObservation:
        """最新観測をROS非依存の辞書形式で返す。"""

        with self._lock:
            message = deepcopy(self._latest_joint_state)
            received_at = self._observation_received_at
        if message is None:
            raise RuntimeError("まだ関節状態を受信していません")
        if max_age_sec is not None and (received_at is None or monotonic() - received_at > max_age_sec):
            raise TimeoutError("関節状態の受信が途絶しています")
        positions = dict(zip(message.name, message.position, strict=False))
        velocities = dict(zip(message.name, message.velocity, strict=False))
        efforts = dict(zip(message.name, message.effort, strict=False))
        timestamp = float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9
        return ArmObservation(timestamp, positions, velocities, efforts)

    def status(self) -> ArmRuntimeStatus:
        """最新の制御モード・故障状態を返す。"""

        with self._lock:
            message = deepcopy(self._latest_status)
        if message is None:
            raise RuntimeError("まだアーム状態を受信していません")
        return ArmRuntimeStatus(
            message.mode, message.control_owner, message.ready, message.faulted, message.message
        )

    def send_joint_positions(self, positions: Mapping[str, float]) -> None:
        """関節位置[rad]を送信する。制御権未取得時は送信を拒否する。"""

        if not self._token:
            raise RuntimeError("先にacquire_control()を呼んでください")
        unknown = set(positions) - set(self._joint_names)
        if unknown:
            raise ValueError(f"未定義の関節名です: {sorted(unknown)}")
        message = JointState()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.name = list(positions)
        message.position = [float(positions[name]) for name in message.name]
        self._command_pub.publish(message)

    def stop(self, reason: str = "外部クライアントからの停止要求") -> None:
        """ソフトウェア停止を要求し、FAULTへ遷移させる。"""

        request = Stop.Request()
        request.reason = reason
        response = self._call(self._stop_client, request)
        self._token = ""
        if not response.success:
            raise RuntimeError(response.message)

    def recover(self) -> None:
        """原因除去後にFAULTからHOLDへの復旧を要求する。"""

        request = Recover.Request()
        request.requester = self._owner
        response = self._call(self._recover_client, request)
        if not response.success:
            raise RuntimeError(response.message)

    def close(self) -> None:
        """可能なら制御権を返却し、通信スレッドを終了する。"""

        if self._closed:
            return
        try:
            self.release_control()
        finally:
            self._closed = True
            self._executor.shutdown(timeout_sec=1.0)
            self._spin_thread.join(timeout=1.0)
            self._node.destroy_node()
            if self._owns_rclpy and rclpy.ok():
                rclpy.shutdown()

    def __enter__(self) -> "ArmClient":
        return self

    def __exit__(self, _exc_type, _exc_value, _traceback) -> None:
        self.close()
