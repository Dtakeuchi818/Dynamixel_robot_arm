# 2. ROS 2インターフェースと実機ドライバ詳解

この章では、アーム固有のメッセージ／サービスを定義する`dynamixel_arm_interfaces`と、`dynamixel_arm_core`をROS 2へ接続する`dynamixel_arm_driver`を説明します。

## `dynamixel_arm_interfaces`

関節状態と位置指令には標準の`sensor_msgs/JointState`を使い、標準型で表せない制御モードと制御権だけを独自定義しています。独自インターフェースを小さく保つことで、MoveIt、ros2_control、LeRobot用アダプタなどから扱いやすくしています。

## `ArmStatus.msg`

```text
std_msgs/Header header
string mode
string control_owner
bool ready
bool faulted
string message
```

- `header`: 状態を生成したROS時刻
- `mode`: `HOLD`、`LEROBOT`、`MOVEIT_SERVO`など現在の制御モード
- `control_owner`: 排他的制御権を持つクライアント名。所有者なしなら空文字
- `ready`: `DISABLED`と`FAULT`以外なら`true`
- `faulted`: モードが`FAULT`なら`true`
- `message`: 正常表示または故障理由

実関節値をこのメッセージへ重複して持たせず、`JointState`と役割を分けています。

## サービス定義

ROS 2の`.srv`は`---`より上がrequest、下がresponseです。

### `AcquireControl.srv`

```text
string owner
string mode
float32 timeout_sec
---
bool accepted
string token
string message
```

指令元が排他的制御権を取得します。成功時だけ`accepted=true`とランダムな`token`が返ります。以後、このtokenをheartbeat、モード変更、解放に使います。`timeout_sec`はheartbeatが途絶えてから自動解放するまでのリース時間です。

### `ReleaseControl.srv`

```text
string token
---
bool success
string message
```

正しいtokenを持つ所有者が制御権を返します。成功するとモードは`HOLD`へ移ります。

### `SetControlMode.srv`

```text
string token
string mode
---
bool success
string message
```

制御権取得後に、同じtokenでモードを変更するためのサービスです。`FAULT`への遷移には使わず、停止専用サービスを使います。

### `Stop.srv`

```text
string reason
---
bool success
string message
```

tokenなしで呼べるソフトウェア停止です。任意の監視ノードが停止を要求できるようにし、`ModeManager`を`FAULT`へ遷移させます。物理非常停止や電源遮断を行うサービスではありません。

### `Recover.srv`

```text
string requester
---
bool success
string message
```

原因を取り除いた後、`FAULT`から`HOLD`へ戻します。`requester`は誰が復旧したかを状態メッセージに残すための名前です。

## インターフェース生成ブロック

`CMakeLists.txt`の中心は次のブロックです。

```cmake
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmStatus.msg"
  "srv/SetControlMode.srv"
  "srv/AcquireControl.srv"
  "srv/ReleaseControl.srv"
  "srv/Stop.srv"
  "srv/Recover.srv"
  DEPENDENCIES std_msgs
)
```

ビルド時に各言語向け型を生成します。Pythonでは、たとえば`from dynamixel_arm_interfaces.srv import AcquireControl`で利用できるようになります。`package.xml`の`member_of_group=rosidl_interface_packages`は、このパッケージがROSインターフェース定義であることを示します。

## `motor_io_node.py`

`MotorIoNode`は、Dynamixel実機とROS 2グラフの境界です。1ノードが1本のシリアルバス、つまりリーダーまたはフォロワーのどちらか1台を所有します。

### importとクラス宣言

```python
from dynamixel_arm_core import DynamixelBus, load_arm_config
from dynamixel_arm_core.transport import DynamixelSdkTransport, FakeTransport

class MotorIoNode(Node):
    ...
```

ROSメッセージ型はドライバ内でのみ使用し、`DynamixelBus`には渡しません。これがROS非依存なcoreとの境界です。

`threading.RLock`はコマンド購読コールバックと周期読出しコールバックがバスへ同時アクセスしないようにします。通常の`Lock`ではなく再入可能な`RLock`なので、将来ロック中の補助関数から同じロックを取る場合にも対応できます。

### パラメータ宣言

```python
self.declare_parameter("config_file", "")
self.declare_parameter("update_rate_hz", 50.0)
self.declare_parameter("command_topic", "hardware/joint_commands")
self.declare_parameter("state_topic", "hardware/joint_states")
self.declare_parameter("applied_command_topic", "applied_joint_command")
self.declare_parameter("command_timeout_sec", 0.25)
self.declare_parameter("use_fake_transport", False)
self.declare_parameter("torque_off_on_shutdown", True)
```

- `config_file`: アームYAML。空なら起動を拒否
- `update_rate_hz`: 状態取得周期。正値必須
- `command_topic`: 実機へ適用する最終位置指令の購読先
- `state_topic`: 生のハードウェア状態の発行先
- `applied_command_topic`: 制限後に実際に書いた目標値
- `command_timeout_sec`: 指令途絶を判断する秒数
- `use_fake_transport`: SDKの代わりにメモリFakeを使用
- `torque_off_on_shutdown`: 通常終了時にTorque OFFするか

相対トピック名はノードのnamespace下へ入ります。`/follower`で起動した場合、`hardware/joint_states`は`/follower/hardware/joint_states`になります。

### 設定とTransportの生成

```python
self.config = load_arm_config(config_file)
if use_fake:
    transport = FakeTransport([...])
else:
    transport = DynamixelSdkTransport(port, baudrate, protocol_version)
self.bus = DynamixelBus(self.config, transport)
```

Fakeと実機の選択はここだけです。以後の起動、読出し、書込み処理は共通になります。

### 内部状態

```python
self._last_command_time = monotonic()
self._last_applied = {}
self._last_snapshot = None
self._fault_message = ""
self._torque_enabled = False
self._timed_out = False
```

- `_last_command_time`: 指令途絶判定用。PC時刻変更の影響を避けるため`monotonic()`
- `_last_applied`: 各関節へ最後に適用した目標。部分指令の補完にも使用
- `_last_snapshot`: 診断情報に温度などを載せるための最新観測
- `_fault_message`: 最新の通信／安全エラー。空なら正常扱い
- `_torque_enabled`: このノードが起動時にTorque ONしたか
- `_timed_out`: 1回の途絶に対してhold指令を繰り返さないためのフラグ

### PublisherとSubscriber

状態、適用済み指令、診断の3 Publisherを作ります。

```python
JointState → state_topic
JointState → applied_command_topic
DiagnosticArray → diagnostics
```

`read_only=False`の場合だけコマンドSubscriberを作ります。リーダーにはそもそも指令購読口が存在しないため、誤配信だけで書込みコールバックが動くことはありません。これに加えてcore層にもread-only検査があります。

### `_connect_safely()`: 安全な起動順序

起動時は次の順番を守ります。

```text
1. ポートを開き、全ID／モデルを検証
2a. リーダー: Torque OFFを書き、処理終了
2b. フォロワー: 現在位置を読む
3. 現在位置を最初のGoal Positionへコピー
4. Bus Watchdogを設定
5. 設定で許可されていればTorque ON
```

フォロワーで現在位置を先にGoal Positionへ入れるのは、Torque ON直後に古い目標値へ急移動することを避けるためです。`torque_on_activate=False`なら警告だけを出し、Torque OFFのままROS通信を開始します。

### `_on_command()`: 指令の検査と変化量制限

最初に`name`と`position`の要素数が一致するか調べます。次に`dict(zip(..., strict=True))`で関節名から位置値への辞書を作り、空指令、NaN、正負の無限大を拒否します。

ロック取得後、設定上の全関節を順に処理します。

```python
if joint.name not in requested:
    if joint.name in self._last_applied:
        limited[joint.name] = self._last_applied[joint.name]
    continue
```

部分指令に含まれない関節は、最後の目標を入れて保持します。これにより、グリッパだけの指令で腕6軸のGoal Positionが不定になりません。

指令された関節には、1回に動かせる量を次の小さい方に制限します。

```python
step = min(
    joint.max_command_step,
    joint.velocity_limit / max(update_rate_hz, 1.0),
)
limited = min(max(requested, previous - step), previous + step)
```

`max_command_step`は絶対的な1指令差、`velocity_limit / update_rate_hz`は周期から計算した速度相当の差です。ここでは加速度プロファイルは生成せず、単純なslew-rate limitとして働きます。

その後`bus.write_positions()`を呼びます。バス層でさらに関節上下限へclampされ、適用値が返ります。成功すると時刻、timeoutフラグ、faultを更新し、`applied_joint_command`へ制限後の値を発行します。`DynamixelArmError`ならプロセスを即終了せず、故障文字列とログを更新します。

### `_update()`: 周期状態取得と指令途絶処理

`1 / update_rate_hz`秒ごとに呼ばれます。ロック内で`bus.read_snapshot()`を実行し、最新状態を保存してROSの`JointState`へ変換します。

リーダーは読出しだけで終了します。フォロワーでは、最後の正常指令から`command_timeout_sec`を超えたかを確認します。初めてtimeoutになった周期だけ、観測した現在位置をGoal Positionへ書きます。

```python
hold = {name: state.position for name, state in snapshot.joints.items()}
self._last_applied = self.bus.write_positions(hold)
self._timed_out = True
```

これは指令が途絶えた際に、古い軌道の先へ進まず、その時点の現在姿勢を保持する処理です。新しい正常指令が来ると`_timed_out=False`になり、次回の途絶を再び検出できます。

通信例外は`_fault_message`へ保存されます。ただしこのドライバ自身は`ModeManager`の`FAULT`サービスを自動呼出ししません。診断監視からStopを呼ぶ連携は将来拡張点です。

### `_publish_state()`

`ArmConfig.joint_names`の順で状態を詰めます。

```python
message.name.append(name)
message.position.append(state.position)
message.velocity.append(state.velocity)
message.effort.append(state.effort)
```

時刻は発行時のROS clockです。Dynamixelの6回のSync Readが厳密に同時ではないため、これは全読出し完了後の代表時刻です。

### `_publish_applied()`

適用した関節名とclamp後の位置だけを`JointState`にして発行します。速度とeffortは空です。このトピックを収録すれば、モデルが要求した値ではなく、ドライバが実際に受理した目標値を記録できます。

### `_publish_diagnostics()`

1秒周期で`DiagnosticArray`を発行します。fault文字列があれば`ERROR`、なければ`OK`です。共通項目にはrole、read-only、Torque状態、timeout状態を入れます。

最新snapshotがあれば、各関節について次のKeyValueを追加します。

```text
<joint>.temperature_c
<joint>.voltage_v
<joint>.current_a
<joint>.hardware_error
```

現状は温度・電圧の閾値判定を行わず、数値を公開するところまでです。diagnostic_aggregatorや安全監視ノードが閾値を判定する構成へ拡張できます。

### `destroy_node()`

ノード終了時、接続中かつ`torque_off_on_shutdown=True`なら全モータをTorque OFFし、その後バスを切断します。終了処理の通信失敗もログに残しますが、基底`Node.destroy_node()`は必ず呼びます。

リーダーの場合、`bus.disconnect()`内でもTorque OFFするため二重に要求され得ますが、OFF値の再書込みであり、安全側の冗長動作です。

### `main()`

```python
rclpy.init(args=args)
node = MotorIoNode()
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    rclpy.shutdown()
```

ROS 2を初期化し、コールバックをspinし、例外やCtrl+Cで抜けても`finally`で終了処理を呼びます。`setup.py`のconsole script定義により、`ros2 run dynamixel_arm_driver motor_io_node`がこの関数を実行します。

## ドライバを読む際の重要な境界

`MotorIoNode`は次の処理を担当します。

- ROSパラメータ、topic、時刻
- 周期実行と排他ロック
- ROSメッセージの構築
- 指令の時間的な変化量制限とtimeout

一方、次はcore側の責務です。

- YAMLの構造と安全矛盾
- 生値の符号、単位、原点、方向、減速比
- Control TableとSDK呼出し
- read-only書込み防止と関節範囲clamp

この境界により、ROS 2ノードを使わない校正ツールや将来の別middlewareでもcoreを再利用できます。

## `joint_command_simulator.py`

`JointCommandSimulator`は、`MotorIoNode`と同じcommand／state topicへ接続する実機非接続ノードです。Dynamixelレジスタを模擬する`FakeTransport`とは異なり、最終位置指令へ現在角を追従させ、RobotModelとTFを実際に動かすことを目的とします。

### パラメータと設定読込み

`config_file`、`update_rate_hz`、`speed_scale`、`max_time_step_sec`と、command／state／applied commandの3 topicを宣言します。アームYAMLは実機portへ接続するためではなく、関節名、上下限、速度上限を取得するために読みます。

更新周波数、速度倍率、最大時間刻みはすべて正値でなければ起動を拒否します。関節設定は名前をキーとする辞書へ変換し、周期処理で高速に参照できるようにします。

### 初期状態

標準7関節では、全軸0 radの特異姿勢を避けるため`[0.0, -0.5, 0.8, 0.0, -0.3, 0.0, 0.0]` radを`initial_positions`の既定値にします。別の関節構成では全軸0 radです。配列長がYAMLの関節数と異なる場合や非有限値を含む場合は起動を拒否し、各初期値を関節上下限へclampします。現在位置と目標位置を同じ値で初期化し、速度は0にします。

### `_on_command()`

`JointState.name`と`position`の長さ、空指令、重複関節名、未知関節、NaN／無限大を検査します。正常な指令だけを関節上下限へclampして`_target`へ保存します。

部分関節指令では、指定されなかった関節の目標を変更しません。受理後は全7関節の目標を`applied_joint_command`へ発行するため、RVizの数値表示や収録側は現在の目標全体を確認できます。

### `_update()`

timerの実経過時間を`monotonic()`で求め、`max_time_step_sec`以下へ制限します。PCが一時停止した後に、非常に大きな1ステップで目標へ飛ぶことを避けるためです。

各関節の1周期移動量は次の式です。

```text
max_step = velocity_limit × speed_scale × elapsed_time
step = clamp(target - current, -max_step, +max_step)
current = current + step
velocity = step / elapsed_time
```

更新後の全関節について位置、速度、effort=0を`hardware/joint_states`へ発行します。加速度、トルク、重力、摩擦などは計算しません。

### 実機ドライバとの排他起動

`follower.launch.py`の`use_simulator`条件により、`motor_io_node`とこのノードは同時に起動しません。両方が同じhardware stateを発行したり、同じ指令を取り合ったりすることを防ぎます。
