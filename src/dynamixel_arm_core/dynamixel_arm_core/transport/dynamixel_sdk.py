"""公式Dynamixel SDKを使用するTransport実装。"""

from typing import Any

from ..exceptions import CommunicationError
from .base import Transport


class DynamixelSdkTransport(Transport):
    """PortHandlerとPacketHandlerを隠蔽し、bytes単位のAPIを提供する。"""

    def __init__(self, port: str, baudrate: int, protocol_version: float = 2.0) -> None:
        try:
            import dynamixel_sdk  # 実機環境でのみ必要なため遅延importする。
        except ImportError as exc:
            raise CommunicationError("dynamixel_sdkがインストールされていません") from exc
        self._sdk: Any = dynamixel_sdk
        self._port_name = port
        self._baudrate = baudrate
        self._port = dynamixel_sdk.PortHandler(port)
        self._packet = dynamixel_sdk.PacketHandler(protocol_version)
        self._opened = False

    def open(self) -> None:
        if not self._port.openPort():
            raise CommunicationError(f"シリアルポートを開けません: {self._port_name}")
        if not self._port.setBaudRate(self._baudrate):
            self._port.closePort()
            raise CommunicationError(f"ボーレートを設定できません: {self._baudrate}")
        self._opened = True

    def close(self) -> None:
        if self._opened:
            self._port.closePort()
        self._opened = False

    def _check(self, communication_result: int, device_error: int = 0) -> None:
        if communication_result != self._sdk.COMM_SUCCESS:
            message = self._packet.getTxRxResult(communication_result)
            raise CommunicationError(f"Dynamixel通信エラー: {message}")
        if device_error:
            message = self._packet.getRxPacketError(device_error)
            raise CommunicationError(f"Dynamixelデバイスエラー: {message}")

    def read(self, motor_id: int, address: int, length: int) -> bytes:
        readers = {
            1: self._packet.read1ByteTxRx,
            2: self._packet.read2ByteTxRx,
            4: self._packet.read4ByteTxRx,
        }
        if length not in readers:
            # 任意長読出しはGroupSyncReadを1台だけ使用して共通化する。
            return self.sync_read([motor_id], address, length)[motor_id]
        value, result, device_error = readers[length](self._port, motor_id, address)
        self._check(result, device_error)
        return int(value).to_bytes(length, byteorder="little", signed=False)

    def write(self, motor_id: int, address: int, data: bytes) -> None:
        writers = {
            1: self._packet.write1ByteTxRx,
            2: self._packet.write2ByteTxRx,
            4: self._packet.write4ByteTxRx,
        }
        if len(data) not in writers:
            self.sync_write({motor_id: data}, address, len(data))
            return
        value = int.from_bytes(data, byteorder="little", signed=False)
        result, device_error = writers[len(data)](self._port, motor_id, address, value)
        self._check(result, device_error)

    def sync_read(self, motor_ids: list[int], address: int, length: int) -> dict[int, bytes]:
        group = self._sdk.GroupSyncRead(self._port, self._packet, address, length)
        try:
            for motor_id in motor_ids:
                if not group.addParam(motor_id):
                    raise CommunicationError(f"Sync ReadへID {motor_id}を追加できません")
            result = group.txRxPacket()
            try:
                self._check(result)
            except CommunicationError as exc:
                raise CommunicationError(
                    f"{exc} (Sync Read: ids={motor_ids}, address={address}, length={length})"
                ) from exc
            values: dict[int, bytes] = {}
            for motor_id in motor_ids:
                if not group.isAvailable(motor_id, address, length):
                    raise CommunicationError(f"ID {motor_id}のSync Read結果がありません")
                # SDKのisAvailableは受信バッファの実長を検証しない。
                received = len(group.data_dict[motor_id])
                if received != length:
                    raise CommunicationError(
                        f"ID {motor_id}のSync Read受信長が不正: "
                        f"address={address}, expected={length}, received={received}"
                    )
                value = group.getData(motor_id, address, length)
                values[motor_id] = int(value).to_bytes(length, "little", signed=False)
            return values
        finally:
            group.clearParam()

    def sync_write(self, values: dict[int, bytes], address: int, length: int) -> None:
        group = self._sdk.GroupSyncWrite(self._port, self._packet, address, length)
        for motor_id, data in values.items():
            if len(data) != length:
                raise CommunicationError("Sync Writeのデータ長が一致しません")
            if not group.addParam(motor_id, list(data)):
                raise CommunicationError(f"Sync WriteへID {motor_id}を追加できません")
        result = group.txPacket()
        self._check(result)
        group.clearParam()

