"""基礎通信層で使用する例外。"""


class DynamixelArmError(RuntimeError):
    """Dynamixelアームで発生する例外の基底クラス。"""


class ConfigurationError(DynamixelArmError):
    """設定ファイルが不正な場合に送出する。"""


class CommunicationError(DynamixelArmError):
    """Dynamixelとの送受信に失敗した場合に送出する。"""


class DeviceMismatchError(DynamixelArmError):
    """期待したID・モデルと接続機器が一致しない場合に送出する。"""


class SafetyViolationError(DynamixelArmError):
    """危険な指令または状態を検出した場合に送出する。"""

