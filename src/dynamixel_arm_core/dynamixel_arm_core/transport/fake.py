"""実機なしで上位ロジックを動かすためのメモリ内Transport。"""

from .base import Transport


class FakeTransport(Transport):
    """Control Tableをbytearrayで模擬する簡易Transport。"""

    def __init__(self, motor_ids: list[int] | None = None) -> None:
        self._memory = {motor_id: bytearray(256) for motor_id in (motor_ids or [])}
        self._opened = False

    def open(self) -> None:
        self._opened = True

    def close(self) -> None:
        self._opened = False

    def read(self, motor_id: int, address: int, length: int) -> bytes:
        return bytes(self._memory[motor_id][address:address + length])

    def write(self, motor_id: int, address: int, data: bytes) -> None:
        self._memory[motor_id][address:address + len(data)] = data

    def sync_read(self, motor_ids: list[int], address: int, length: int) -> dict[int, bytes]:
        return {motor_id: self.read(motor_id, address, length) for motor_id in motor_ids}

    def sync_write(self, values: dict[int, bytes], address: int, length: int) -> None:
        for motor_id, data in values.items():
            if len(data) != length:
                raise ValueError("同期書き込みのデータ長が一致しません")
            self.write(motor_id, address, data)

