# 3. `dynamixel_arm_control`詳解

このパッケージは、実機ドライバより1段上で「誰がアームを動かしてよいか」と「どの指令を実機へ通すか」を管理します。また、Torque OFFのリーダーアーム角度をフォロワー用の位置指令へ変換します。

3ノードの役割は明確に分かれています。

```text
ModeManager          制御権と現在モードを決める
CommandRouter        現在モードに対応する指令だけを通す
LeaderFollowerMapper リーダー角をフォロワー目標角へ変換する
```

## `mode_manager.py`

### モード一覧

```python
MODES = {
    "DISABLED", "HOLD", "LEADER_FOLLOWER", "MOVEIT_SERVO",
    "MOVEIT_PLAN", "LEROBOT", "REPLAY", "CALIBRATION", "FAULT",
}
```

各モードの意味は次のとおりです。

| モード | 意味 |
|---|---|
| `DISABLED` | 指令受付停止。readyもfalse |
| `HOLD` | 外部指令を通さず現在姿勢を保持 |
| `LEADER_FOLLOWER` | リーダー写像指令だけを許可 |
| `MOVEIT_SERVO` | MoveIt Servoからros2_controlを通る指令を許可 |
| `MOVEIT_PLAN` | MoveItの計画軌道を許可 |
| `LEROBOT` | LeRobot用APIの位置指令を許可 |
| `REPLAY` | 記録済み動作の再生指令を許可 |
| `CALIBRATION` | 校正専用指令を許可 |
| `FAULT` | ソフトウェア停止。全通常指令を遮断 |

### 初期化と内部状態

```python
self.declare_parameter("initial_mode", "HOLD")
self.declare_parameter("default_lease_timeout_sec", 1.0)
self._mode = ...
self._owner = ""
self._token = ""
self._lease_timeout = ...
self._last_heartbeat = monotonic()
self._fault_message = ""
```

`initial_mode`が既知の集合にない場合は起動を拒否します。所有者がいない初期状態ではownerとtokenは空です。リースの経過判定には、PCの時計合わせに影響されない`monotonic()`を使います。

### TRANSIENT_LOCALな状態Publisher

```python
latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
self._mode_pub = self.create_publisher(String, "control_mode", latched_qos)
self._status_pub = self.create_publisher(ArmStatus, "arm_status", latched_qos)
```

ROS 1のlatched topicに相当し、最後の1件をPublisher側に保持します。`CommandRouter`や`ArmClient`がModeManagerより後に起動しても、次の状態変更を待たず現在値を受信できます。

購読とサービスは次の構成です。

```text
subscribe: control_heartbeat
services : acquire_control, release_control, set_control_mode, stop, recover
timer    : 0.1秒ごとのlease確認
```

### `_publish_state()`

`control_mode`にはモード文字列だけを、`arm_status`には所有者と正常／故障情報を含む構造化状態を発行します。

```python
status.ready = self._mode not in {"DISABLED", "FAULT"}
status.faulted = self._mode == "FAULT"
status.message = self._fault_message or "正常"
```

この`ready`は制御ソフト上の状態です。Dynamixel通信正常、Torque ON、カメラ正常などを統合したready判定ではありません。

### `_acquire()`: 制御権取得

処理は次の順番です。

1. 要求モードが存在し、かつ`FAULT`／`DISABLED`でないことを確認する。
2. 既存tokenがリース時間内なら、別ownerからの取得を拒否する。
3. 現在`FAULT`なら、先にrecoverするよう拒否する。
4. ownerを保存し、`uuid4().hex`で推測しにくいtokenを生成する。
5. timeoutを最低0.1秒に制限し、heartbeat時刻を初期化する。
6. 要求モードへ移り、tokenをresponseへ入れる。
7. 新状態を発行する。

同じowner名からの再取得は、生きたleaseがあっても拒否されません。その場合は新tokenへ置き換わるため、古いクライアントのheartbeatは無効になります。

### `_release()`: 制御権解放

空tokenまたは不一致tokenを拒否します。正しければownerとtokenを消し、モードを`HOLD`へ変更して状態を発行します。これによりクライアント終了後に、直前モードの別指令が流れ続けることを防ぎます。

### `_set_mode()`: 所有中のモード変更

正しいtokenを要求します。`FAULT`を除く既知モードへ変更できます。`FAULT`は一般のモード変更ではなく`Stop`経由にすることで、故障理由を必ず残します。

現実の運用では、`DISABLED`への変更もこの関数で許可されます。ただし`AcquireControl`では`DISABLED`を直接要求できません。

### `_stop()`: ソフトウェア停止

Stopだけは制御tokenを要求しません。安全監視、UI、オペレータなど、どのノードからも停止できる設計です。

```python
self._fault_message = request.reason or "ソフトウェア停止要求"
self._mode = "FAULT"
self._owner = ""
self._token = ""
```

制御権を直ちに無効化し、以後の古いheartbeatやreleaseが通らない状態にします。これは`CommandRouter`の入力遮断であり、Dynamixelへ直接Torque OFFを書きません。

### `_recover()`: FAULT解除

現在`FAULT`でないと拒否します。FAULT理由を空にし、`HOLD`へ移ります。自動復旧ではなく明示サービスにして、異常原因が残ったまま再開することを避けています。

### heartbeatとリース切れ

`_on_heartbeat()`は、受信文字列が現在tokenと完全一致した場合だけ最終時刻を更新します。

0.1秒周期の`_check_lease()`は次を判定します。

```python
if token and monotonic() - last_heartbeat > lease_timeout:
    owner = ""
    token = ""
    mode = "HOLD"
```

クライアントがクラッシュしてreleaseできなくても、heartbeatが止まれば制御権を自動解放します。

### `main()`

標準的な`rclpy.init()`、ノード生成、`spin()`、`finally`終了処理です。console script名は`mode_manager`です。

## `command_router.py`

`CommandRouter`は、モードに応じて許可された指令topicだけを`hardware/joint_commands`へ転送します。

### 指令元とモードの対応

```python
SOURCE_MODES = {
    "commands/leader": "LEADER_FOLLOWER",
    "commands/lerobot": "LEROBOT",
    "commands/replay": "REPLAY",
    "commands/ros2_control": {"MOVEIT_SERVO", "MOVEIT_PLAN"},
    "commands/calibration": "CALIBRATION",
}
```

ros2_controlはMoveIt Servoと計画実行の両方で共有するため、許可モードが集合です。他は1対1です。

`config/control_modes.yaml`にも同じ対応表がありますが、現コードが実際に読み込むのは上記定数です。YAMLは運用資料としての対応表です。モードを追加するときはPython定数とYAMLを同時更新する必要があります。

### 初期化

初期モードは安全側の`DISABLED`です。ModeManagerのTRANSIENT_LOCAL topicを受信して初めて実際のモードになります。

```python
self._latest_state: JointState | None = None
self._output = create_publisher(JointState, output_topic, 10)
```

`state_topic`から現在関節状態を保存し、HOLD遷移時に使います。

各入力topicのSubscriberはループで作成します。

```python
lambda message, source=topic: self._on_command(source, message)
```

`source=topic`という既定引数が重要です。これがないとPythonのクロージャが最後のループ値を共有し、すべてのSubscriberが同じ入力元として判定されてしまいます。

Subscriberオブジェクトは`self._subscriptions`へ保持します。参照を失ってガベージコレクションされることを避けるためです。

### `_on_mode()`: HOLDへの遷移

モード文字列を更新し、別モードから`HOLD`へ入った瞬間に最新の現在位置を出力します。

```python
if new_mode == "HOLD" and previous != "HOLD" and latest_state is not None:
    publish(current_positions)
```

これにより、制御権解放やlease切れの際、最後に予約されていた軌道目標ではなく現在姿勢をドライバへ送ります。状態をまだ一度も受信していない場合は何も送らず、推測値で動かしません。

### `_on_state()`

最新の`JointState`への参照を保存するだけです。HOLD時の1回限りの位置指令に使用します。

### `_on_command()`

受信元topicに対応する許可モードを取得し、現在モードと一致する場合だけ出力します。集合なら`in`、文字列なら`==`で判定します。

不許可の指令はログを大量発生させず静かに破棄します。許可指令はheaderのstampをルータ通過時刻へ更新してから発行します。メッセージ本体の`name`と`position`は変更しません。

このルータは認証tokenを各指令メッセージに付けません。ModeManagerが決めたグローバルモードとtopic分離を信頼境界としています。同一ROSドメイン内の悪意あるノード対策ではなく、通常ソフトウェアの誤競合防止です。

## `leader_follower_mapper.py`

このノードはリーダーアームの角度を、フォロワーの`commands/leader`へ変換します。MoveItを経由せず、関節空間で直接追従します。

### パラメータ

```python
mapping_file = ""
leader_state_topic = "/leader/joint_states"
follower_state_topic = "/follower/joint_states"
output_topic = "/follower/commands/leader"
deadman_topic = "/leader/deadman"
require_deadman = True
smoothing_alpha = 0.35
```

topicが絶対名なので、ノード自身にnamespaceがなくてもleaderとfollowerを明示的につなぎます。

### 写像YAMLの読込み

UTF-8で`mapping_file`を読み、ルートの`joints`辞書を取り出します。空なら起動を拒否します。

```yaml
joints:
  joint_2:
    leader: joint_2
    direction: -1
    scale: 1.0
    offset: 0.12
```

辞書のキーがフォロワー関節名、`leader`が入力側関節名です。

### 内部状態

- `_follower_position`: 最新のフォロワー実角度
- `_leader_position`: 最新のリーダー実角度
- `_clutch_offset`: デッドマンを押した瞬間の姿勢差
- `_last_output`: 平滑化した直前出力
- `_deadman`: 現在クラッチが有効か
- `_previous_deadman`: 押下立上りを見つけるための直前値

`require_deadman=False`なら初期値から有効になります。これは机上確認用で、通常運用では意図しない追従開始を避けるため`True`を使います。

### `_on_follower()`

`name`と`position`を辞書化して保存します。`strict=False`なので、長さが異なる異常メッセージでは短い側までを採用します。ドライバは通常同じ長さを発行します。

### `_on_deadman()`

押されていない状態から押された状態への立上りで`_capture_clutch_offset()`を呼びます。離した時点でoffsetを消し、次回押下時に姿勢差を取り直します。

### `_base_map()`

基本写像は次の式です。

```text
follower_base = direction × scale × leader_position + offset
```

- `direction`: 回転正方向が逆の機構を補正
- `scale`: リーダーとフォロワーの可動量比を補正
- `offset`: 組付け原点差を補正

項目を省略した場合、leader名はフォロワー名と同じ、directionとscaleは1、offsetは0です。

### `_capture_clutch_offset()`: 押下時の跳び防止

リーダーとフォロワーの最新姿勢がそろっていなければ何もしません。そろっていれば各関節で次を保存します。

```text
clutch_offset = 現在のfollower実角度 - 現在のbase_map値
```

したがって押下直後の目標は次のようになります。

```text
target = base_map + clutch_offset
       = 押下時のfollower実角度
```

リーダーとフォロワーが異なる姿勢であっても、デッドマンを押した瞬間にフォロワーがリーダーの絶対角へ急移動しません。押した後のリーダーの相対変化だけがフォロワーへ反映されます。

### `_on_leader()`: 追従指令生成

最初にリーダー姿勢を保存します。デッドマンが無効、またはフォロワー状態がまだない場合は発行しません。offsetが未取得なら、その場で取得を試みます。

`smoothing_alpha`は0～1へclampされます。各関節の目標は次の式です。

```text
target = base_map(leader) + clutch_offset
output = alpha × target + (1 - alpha) × previous
```

- `alpha=1`: 平滑化なし。リーダー変化をそのまま追う
- `alpha`が小さい: 滑らかだが遅れが大きい
- `alpha=0`: 出力が直前値から変わらない

初回の`previous`は、フォロワー実角度、それもなければtargetです。写像で指定されたリーダー関節が受信メッセージにない場合、そのフォロワー関節は`KeyError`を捕捉して出力から除外します。

最後に出力辞書を`JointState.name`と`position`へ詰め、`commands/leader`へ発行します。この後CommandRouterが`LEADER_FOLLOWER`モードの場合だけ実機側へ通します。

### `main()`

標準的な単一ノードspinです。console script名は`leader_follower_mapper`です。

## 設定ファイル

### `control_modes.yaml`

```yaml
modes:
  HOLD: null
  LEADER_FOLLOWER: commands/leader
  MOVEIT_SERVO: commands/ros2_control
  MOVEIT_PLAN: commands/ros2_control
  LEROBOT: commands/lerobot
  REPLAY: commands/replay
  CALIBRATION: commands/calibration
```

モードと指令topicの設計表です。前述のとおり、現行`CommandRouter`はこのYAMLを動的には読みません。`HOLD: null`は外部指令元を一つも許可しない意味です。

### `leader_to_follower.example.yaml`

7関節それぞれにleader名、方向、倍率、固定offsetを指定します。現在は同名、同方向、等倍、offset 0の例です。

実機校正時には、リーダーとフォロワーを既知の姿勢へ合わせて`direction`と`offset`を決めます。ここでのoffsetは常設の機構校正値、実行中の`_clutch_offset`はデッドマンを押すたびに計算する一時的な姿勢差で、役割が異なります。

## 代表的な状態遷移

### LeRobot開始から終了

```text
HOLD
  → AcquireControl(owner=lerobot, mode=LEROBOT)
LEROBOT + token発行
  → heartbeatを0.2秒周期で受信
LEROBOTを維持
  → ReleaseControl(token)
HOLD + CommandRouterが現在姿勢を1回出力
```

### クライアント異常終了

```text
LEROBOT
  → heartbeat停止
  → lease timeout
HOLD + owner/token消去
```

### ソフトウェア停止と復旧

```text
任意モード
  → Stop(reason)
FAULT + owner/token消去 + 全入力遮断
  → 原因除去
  → Recover(requester)
HOLD
```

ModeManagerはDynamixel電源やTorqueを操作しない点に注意してください。重大異常時に電力を遮断する仕組みは、別途ハードウェア非常停止と安全回路で構成します。
