"""Dynamixel通信方式を交換可能にする抽象インターフェース。"""

from abc import ABC, abstractmethod


class Transport(ABC):
    """Dynamixel SDKへの依存を上位ロジックから隔離する。"""

    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...

    @abstractmethod
    def read(self, motor_id: int, address: int, length: int) -> bytes: ...

    @abstractmethod
    def write(self, motor_id: int, address: int, data: bytes) -> None: ...

    @abstractmethod
    def sync_read(self, motor_ids: list[int], address: int, length: int) -> dict[int, bytes]: ...

    @abstractmethod
    def sync_write(self, values: dict[int, bytes], address: int, length: int) -> None: ...

