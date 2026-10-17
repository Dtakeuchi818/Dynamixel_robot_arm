# 1. `dynamixel_arm_core`詳解

`dynamixel_arm_core`は、ROS 2を使わずにDynamixelアームを扱う最下層ライブラリです。YAMLを型付き設定へ変換し、関節角とDynamixel生値を相互変換し、実機またはFake通信を通じて7個のモータをまとめて読み書きします。

上位層から見ると、中心となるAPIは次の4つです。

```python
config = load_arm_config(config_file)
transport = DynamixelSdkTransport(config.bus.port, config.bus.baudrate)
bus = DynamixelBus(config, transport)
bus.connect()
snapshot = bus.read_snapshot()
bus.write_positions({"joint_1": 0.2})
```

## `types.py`と`exceptions.py`: 公開データ型と例外

### `JointState`

```python
@dataclass(frozen=True)
class JointState:
    name: str
    position: float
    velocity: float
    effort: float
    motor_current: float
    temperature: float
    voltage: float
    hardware_error: int = 0
```

1関節を1時点で観測した結果です。`frozen=True`なので生成後に値を書き換えられません。通信結果を別スレッドへ渡しても、途中で内容が変わりにくいスナップショット型として設計されています。

- `position`: 関節側の角度[rad]
- `velocity`: 関節側の角速度[rad/s]
- `effort`: モータ電流に`effort_per_ampere`を掛けた推定値
- `motor_current`: Present CurrentをAへ変換した値
- `temperature`: Present Temperature[℃]
- `voltage`: Present Input Voltage[V]
- `hardware_error`: Hardware Error Statusのビット列を整数のまま保持

`effort`はトルクセンサの測定値ではありません。XM430／XM540の電流と機構の換算係数から得る推定値です。

### `JointCommand`

```python
@dataclass(frozen=True)
class JointCommand:
    name: str
    position: float
```

1関節の位置指令を表す小さな値型です。現在の主経路は辞書を`DynamixelBus.write_positions()`へ渡しているため、拡張時にキューやログへ型付き指令を格納するための準備的な型です。

### `ArmSnapshot`

```python
@dataclass(frozen=True)
class ArmSnapshot:
    joints: dict[str, JointState]
    monotonic_time: float = field(default_factory=monotonic)
    communication_ok: bool = True
```

全関節の同一読出し周期における状態です。`monotonic_time`はPCの単調増加時計で、壁時計の変更を受けません。現在の`read_snapshot()`は通信失敗時に例外を送出するため、正常に返る値の`communication_ok`は常に`True`です。将来、欠測を含む観測を返す設計へ拡張する余地があります。

### 例外階層

```text
DynamixelArmError
├─ ConfigurationError
├─ CommunicationError
├─ DeviceMismatchError
└─ SafetyViolationError
```

- `ConfigurationError`: YAMLの欠落、重複、矛盾
- `CommunicationError`: ポート、SDK、送受信、Dynamixel側エラー
- `DeviceMismatchError`: 設定したモデル番号と実機が異なる
- `SafetyViolationError`: 読取専用アームへの書込み、未知関節への指令など

すべて`DynamixelArmError`を継承するため、ドライバは一括して捕捉できます。一方、設定エラーだけを個別処理したい呼出側は派生型を捕捉できます。

## `control_table.py`: Control Table定義

### レジスタを表す型

```python
@dataclass(frozen=True)
class Register:
    address: int
    length: int
```

アドレスとバイト長を常に組にすることで、`address=132, length=4`のような対応ミスを減らします。

このファイルで定義する主なレジスタは次のとおりです。

| 定数 | address | length | 用途 |
|---|---:|---:|---|
| `MODEL_NUMBER` | 0 | 2 | 起動時の機種照合 |
| `OPERATING_MODE` | 11 | 1 | 運転モード。現コードでは未書込み |
| `TORQUE_ENABLE` | 64 | 1 | Torque ON/OFF |
| `HARDWARE_ERROR_STATUS` | 70 | 1 | モータ内部異常 |
| `BUS_WATCHDOG` | 98 | 1 | 通信途絶監視 |
| `GOAL_CURRENT` | 102 | 2 | 電流指令。現コードでは未使用 |
| `GOAL_POSITION` | 116 | 4 | 位置指令 |
| `PRESENT_CURRENT` | 126 | 2 | 現在電流 |
| `PRESENT_VELOCITY` | 128 | 4 | 現在速度 |
| `PRESENT_POSITION` | 132 | 4 | 現在位置 |
| `PRESENT_INPUT_VOLTAGE` | 144 | 2 | 入力電圧 |
| `PRESENT_TEMPERATURE` | 146 | 1 | 温度 |

XM430／XM540のProtocol 2.0系Control Tableを前提にしています。他シリーズを追加する場合、モデルごとのControl Table差をこの層で吸収する必要があります。

単位定数は次の意味です。

```python
PRESENT_CURRENT_UNIT_AMPERE = 0.00269
PRESENT_VELOCITY_UNIT_RPM = 0.229
PRESENT_INPUT_VOLTAGE_UNIT_VOLT = 0.1
ENCODER_TICKS_PER_REVOLUTION = 4096
```

### little endian変換

`pack_little_endian(value, length)`は、Python整数をDynamixelへ送るバイト列に変換します。負数も`length`で表せるビット幅にマスクするため、2の補数表現として送れます。

`unpack_little_endian(data, signed=False)`は逆変換です。現在電流、速度、位置は負値を取り得るため`read_snapshot()`が`signed=True`を指定し、電圧などは符号なしで読みます。

## `configuration.py`: 設定ファイルの型付けと検証

### 3つの設定型

`BusConfig`は1本のシリアルバス、`JointConfig`は1個の関節、`ArmConfig`はアーム全体を表します。

```text
ArmConfig
├─ name, role, read_only, torque_on_activate, bus_watchdog_ms
├─ BusConfig
│  └─ port, baudrate, protocol_version, read_timeout_ms
└─ tuple[JointConfig, ...]
   └─ name, motor_id, model, expected_model_number,
      direction, zero_position_raw, gear_ratio,
      lower_limit, upper_limit, velocity_limit,
      max_command_step, effort_per_ampere
```

すべて`frozen=True`で、ロード後に安全設定が不用意に変更されないようにしています。`ArmConfig.joint_names`はYAMLに書いた順序を維持して関節名を返します。この順序はROSの`JointState`を安定して生成するために使います。

### `_required()`

```python
def _required(mapping, key, context):
    if key not in mapping:
        raise ConfigurationError(...)
    return mapping[key]
```

単純なキー取得ですが、`root`や`joints[3]`という文脈をエラーメッセージへ含めます。YAMLのどのブロックを直すべきか分かるようにする役割です。

### `_parse_joint()`

1件のYAML辞書を`JointConfig`へ変換します。処理順は次のとおりです。

1. `direction`を整数化し、`-1`または`1`以外を拒否する。
2. `lower_limit_deg`と`upper_limit_deg`をradへ変換する。従来の`lower_limit`と`upper_limit`も受け付けるが、両形式の混在を拒否する。
3. 変換後の下限が上限以上なら拒否する。
4. `gear_ratio`を読み、0以下なら拒否する。
5. 必須値と既定値をまとめて`JointConfig`へ渡す。

既定値は`gear_ratio=1.0`、`zero_position_raw=2048`、`max_command_step=0.05`、`effort_per_ampere=1.0`です。既定値が実機に正しいとは限らないため、校正値を明示することが推奨されます。

### `load_arm_config()`

この関数はUTF-8のYAMLを読み、次の順で全体を検証します。

```python
raw = yaml.safe_load(stream) or {}
arm = _required(raw, "arm", "root")
bus_raw = _required(raw, "bus", "root")
joint_list = _required(raw, "joints", "root")
```

`safe_load`を使うため、YAML内の任意Pythonオブジェクト生成は行いません。空ファイルは空辞書として扱われ、必須項目エラーになります。

その後、関節リストが空でないこと、関節名が重複しないこと、同じバス上でモータIDが重複しないことを検査します。

```python
role = str(arm.get("role", "follower"))
read_only = bool(arm.get("read_only", role == "leader"))
torque_on_activate = bool(arm.get("torque_on_activate", False))
```

`role`は`leader`、`follower`、`mock`のみです。`leader`では`read_only`の既定値が`True`になります。さらに`read_only=True`と`torque_on_activate=True`の組合せは、手で動かすリーダーが意図せずTorque ONになる危険な矛盾なのでロード時点で拒否します。

`read_timeout_ms`は設定型に保持されますが、現状のSDK Transportには明示的なタイムアウト設定として渡されていません。将来PortHandlerの待ち時間を調整する場合の拡張項目です。

## `joint_converter.py`: 生値と関節単位の変換

`JointConverter`は1つの`JointConfig`を保持し、その関節専用の変換を行います。

### 位置: raw → rad

計算は次の式です。

```text
motor_rad = (raw - zero_position_raw) × 2π / 4096
joint_rad = direction × motor_rad / gear_ratio
```

`zero_position_raw`により機械原点を合わせ、`direction`で正方向を統一し、`gear_ratio`でモータ軸角から関節軸角へ変換します。

### 位置: rad → raw

上式を逆にたどります。

```text
motor_rad = joint_rad × gear_ratio × direction
raw = round(zero_position_raw + motor_rad × 4096 / 2π)
```

`direction`は±1なので、逆変換でも同じ値を掛ければ向きが戻ります。最後に`round()`して整数エンコーダ値へ変換します。

### 速度: raw → rad/s

```text
motor_rpm = raw × 0.229
motor_rad_s = motor_rpm × 2π / 60
joint_rad_s = direction × motor_rad_s / gear_ratio
```

### `clamp_position()`

入力値を`lower_limit <= position <= upper_limit`に収めます。この制限は最下層の書込み直前にも適用されるため、MoveItを通らないLeRobotやリーダー追従にも有効です。

## `transport/base.py`: 通信インターフェース

抽象基底クラス`Transport`は、上位層がDynamixel SDKへ直接依存しないための境界です。

```python
class Transport(ABC):
    open()
    close()
    read(motor_id, address, length) -> bytes
    write(motor_id, address, data) -> None
    sync_read(motor_ids, address, length) -> dict[int, bytes]
    sync_write(values, address, length) -> None
```

データ型を`bytes`へ統一していることが重要です。SDK固有の戻り値形式は実装クラス内で終わり、`DynamixelBus`は実機とFakeのどちらにも同じコードを使えます。将来、別のシリアル実装、ネットワーク中継、記録再生Transportを追加しても、バス層は変更不要です。

## `transport/dynamixel_sdk.py`: 実機通信

### コンストラクタ

`dynamixel_sdk`はコンストラクタ内で遅延importします。これにより、FakeTransportだけを使うPCではSDKがなくても他モジュールをimportできます。SDKがなければ`CommunicationError`へ変換します。

その後、SDKの`PortHandler(port)`と`PacketHandler(protocol_version)`を生成します。このクラスの公開面にはSDKオブジェクトを出しません。

### `open()`と`close()`

`open()`はポートを開いてからボーレートを設定します。ボーレート設定に失敗した場合は、開いたポートを閉じてから例外にします。`close()`は`_opened`時だけポートを閉じ、何度呼んでも最終状態が閉になるようにしています。

### `_check()`

SDKは通信成否とモータ側エラーを戻り値で返します。`_check()`は次の2段階を共通処理します。

1. `communication_result != COMM_SUCCESS`なら送受信エラー。
2. `device_error != 0`ならDynamixelが返したパケットエラー。

どちらも説明文字列をSDKから取得し、`CommunicationError`として送出します。

### 単体`read()`／`write()`

1、2、4 byteはSDKの専用関数を選びます。

```python
readers = {1: read1ByteTxRx, 2: read2ByteTxRx, 4: read4ByteTxRx}
writers = {1: write1ByteTxRx, 2: write2ByteTxRx, 4: write4ByteTxRx}
```

それ以外の長さは、IDが1個だけのSync Read／Sync Writeへ委譲します。戻り値は必ずlittle endianの`bytes`へそろえます。

### `sync_read()`

1. `GroupSyncRead`を対象アドレスと長さで生成する。
2. 各IDを`addParam()`し、失敗なら例外にする。
3. `txRxPacket()`を1回実行する。
4. 各IDについて結果が利用可能か確認する。
5. 整数を指定長の`bytes`へ変換する。
6. `clearParam()`でSDK内部の登録を消す。

全モータへ同じレジスタを問い合わせるため、7回の個別通信より更新周期を揃えやすくなります。

### `sync_write()`

辞書のキーをモータID、値をバイト列として`GroupSyncWrite`へ登録します。各データ長が引数`length`と一致するかを先に検査し、`txPacket()`を1回だけ送信します。位置指令、Torque切替、Watchdog設定に使われます。

## `transport/fake.py`: メモリ上の代替通信

`FakeTransport`は、モータIDごとに256 byteの`bytearray`を持ちます。

```text
ID 1 → bytearray(256)
ID 2 → bytearray(256)
...
```

`read()`と`write()`は指定アドレスのスライスを取得・更新し、`sync_read()`と`sync_write()`はそれを複数IDに対して繰り返します。データ長不一致や未知IDは通信エラーとして扱います。

これはノード接続やルーティングを確認するための簡易Fakeです。Goal Positionを書いてもPresent Positionが自動追従する物理シミュレータではなく、モデル番号なども初期値は0です。実機ダイナミクスやMoveIt軌道追従性能の評価には使えません。

## `bus.py`: 7個のモータを1台のアームとして扱う

`DynamixelBus`はこのパッケージの中心です。Transportのバイト列と、上位層のSI単位付きデータを結びます。

### 初期化

```python
self._joint_by_id = {joint.motor_id: joint for joint in config.joints}
self._joint_by_name = {joint.name: joint for joint in config.joints}
self._converters = {joint.name: JointConverter(joint) for joint in config.joints}
```

IDから設定を引く辞書、名前から設定を引く辞書、関節ごとの変換器を最初に構築します。以後の周期処理でリスト探索や変換器の再生成を避けます。

### `connect()`

1. Transportのポートを開く。
2. YAMLに書かれた各IDのModel Numberを読む。
3. `expected_model_number`が指定されていれば実機値と比較する。
4. 全件成功後に`_connected=True`とする。

途中で何らかの例外が起きた場合は、ポートを閉じてから再送出します。ID配線ミスや機種取り違えの状態でTorque操作へ進まないための起動時検査です。

### `disconnect()`

リーダーのような`read_only`アームでは、接続中なら明示的に全モータをTorque OFFにしてからポートを閉じます。フォロワーのTorque OFF方針は呼出側の終了処理に任せています。`MotorIoNode.destroy_node()`が通常その役割を持ちます。

### `set_torque()`

`enabled=True`かつ`read_only=True`なら、通信する前に`SafetyViolationError`を送出します。許可された場合は全関節IDに同じ1 byteを書き、Torqueを一括切替します。

### `configure_watchdog()`

読取専用、または`bus_watchdog_ms <= 0`なら何もしません。XシリーズのBus Watchdogは20 ms単位なので、設定時間を次のように変換します。

```python
raw = max(1, min(127, (bus_watchdog_ms + 19) // 20))
```

`+19`して整数除算することで切り上げ、指定より短くなり過ぎないようにします。Control Tableに書ける1～127へ制限し、全モータへSync Writeします。

### `read_snapshot()`

周期ごとの状態読出しは、現在電流、速度、位置、電圧、温度、Hardware ErrorをそれぞれSync Readします。連続領域を一括で読むのではなく、Python SDKの`getData()`が安定して扱える1／2／4 byte単位を優先しています。

各モータについて以下を実行します。

```python
current_raw = unpack_little_endian(..., signed=True)
velocity_raw = unpack_little_endian(..., signed=True)
position_raw = unpack_little_endian(..., signed=True)
current = current_raw * 0.00269
```

位置と速度は`JointConverter`で関節側のrad、rad/sに直します。電流から`effort_per_ampere`を掛けて`effort`を算出し、全値を`JointState`へ詰めます。最後に関節名をキーとする`ArmSnapshot`を返します。

ここで6種類のSync Readを行うため、`MotorIoNode`の更新レートを上げる際は通信帯域と応答時間を確認する必要があります。

### `write_positions()`

この関数は最終的な実機位置書込みです。

1. `read_only`なら無条件で拒否する。
2. 指令辞書に設定外の関節名があれば拒否する。
3. 各指令値を関節の上下限へclampする。
4. radからDynamixel rawへ変換する。
5. 4 byte little endianへpackする。
6. 指定された関節だけをGoal PositionへSync Writeする。
7. 実際に適用したclamp後の値を辞書で返す。

部分指令が可能なので、例えばグリッパだけを次のように動かせます。

```python
applied = bus.write_positions({"gripper_joint": 0.5})
```

ただし、部分指令で指定しなかった関節を保持する処理は`DynamixelBus`ではなく`MotorIoNode`が担当します。バス層は渡された関節だけを書きます。

## パッケージ公開面

`dynamixel_arm_core/__init__.py`は、上位コードで次のような短いimportができるよう、主要要素を再exportします。

```python
from dynamixel_arm_core import DynamixelBus, load_arm_config
```

Transport実装は`dynamixel_arm_core.transport`から同様に公開されます。内部モジュールを直接参照する箇所を減らすことで、将来ファイル分割を変えても上位パッケージへの影響を抑えます。
