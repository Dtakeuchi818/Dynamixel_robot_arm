# 5. 手動操作、外部API、ツール詳解

この章では、人の入力をMoveIt Servoへ渡す`dynamixel_arm_teleop`、LeRobotなどから使う`dynamixel_arm_api`、初期設定用の`dynamixel_arm_tools`を説明します。

## `keyboard_servo.py`

このノードはキー入力を直接Dynamixel角度へ変換せず、MoveIt Servoが受け取る`TwistStamped`または`JointJog`へ変換します。したがってCartesian操作ではMoveItの逆運動学、関節制限、衝突監視、特異点処理を利用できます。

### `HELP`

起動時に操作一覧を標準出力へ表示する複数行文字列です。

```text
W/S: X    A/D: Y    R/F: Z
U/O: Roll I/K: Pitch J/L: Yaw
M: Cartesian/Joint切替
Space: 停止  Q: 終了
1～6: Jointモードの関節選択  +/-: 正逆方向
```

現状、Jointモードの数字選択は1～6だけで、グリッパは選択できません。

### `KeyboardReader`

OS差を吸収する小クラスです。

#### 初期化

Windows以外でstdinが端末なら、`termios`で現在設定を保存し、`tty.setcbreak()`を呼びます。これによりEnterを待たず1文字ずつ受け取れます。

Windowsでは初期化時の端末設定変更はせず、読出し時に`msvcrt`を使います。

#### `read()`

- Windows: `msvcrt.kbhit()`で入力有無を調べ、あれば`getwch()`
- POSIX: `select.select(..., timeout=0)`で非ブロッキング確認し、1文字読む

どちらも入力がなければ`None`を返し、ROS timer callbackを止めません。

#### `close()`

POSIXで保存した端末設定を`tcsetattr()`で復元します。これを忘れると、ノード終了後も端末入力がcbreakのままになる場合があります。

### `KeyboardServo.__init__()`

パラメータはplanning frame、並進／回転／関節速度、入力timeout、Twist／JointJog topicです。2つのPublisherを作ります。

```text
TwistStamped → /servo_node/delta_twist_cmds
JointJog     → /servo_node/delta_joint_cmds
```

初期モードはCartesian、選択関節はjoint 1です。20 ms周期のtimerでキーボードをpollします。

`_sent_stop=True`は、入力がない起動直後にゼロ指令を繰り返さないための状態です。

### `_poll()`

キーがあれば小文字化して`_handle_key()`へ渡し、最終入力時刻を更新します。入力後に`command_timeout_sec`を超えた場合、一度だけゼロTwistを発行します。

キー押下をOSのkey repeatに依存して短い速度指令として扱う設計です。押し続けている間は繰返し入力が届き、離してtimeoutすると停止します。

### `_handle_key()`

キーの優先順位は次のとおりです。

1. `q`: ゼロ指令を送り、`rclpy.shutdown()`
2. `m`: Cartesian／Jointを切替
3. Space: ゼロ指令
4. `1`～`6`: 選択関節を変更
5. Jointモードなら`+`、`=`、`-`だけを速度へ変換
6. CartesianモードならTwistキー表を参照

`=`も正方向にしているのは、`+`入力にShiftが必要なキーボードで操作しやすくするためです。

### `_publish_twist()`

キーから6成分`(vx, vy, vz, wx, wy, wz)`への辞書を持ちます。並進には`linear_speed`、回転には`angular_speed`を使います。

headerのframe_idを`planning_frame`に設定します。つまりWの+Xがどの方向かは`base_link`座標系で解釈されます。

辞書にないキーは何も発行しません。

### `_publish_joint()`

選択した`joint_N`を1件だけ`JointJog.joint_names`へ入れ、`±joint_speed`を`velocities`へ入れます。MoveIt Servoが全関節指令へ展開します。

### `_publish_zero()`

全成分が既定値0の`TwistStamped`を送ります。JointJogのゼロは送りませんが、Servo側の入力timeoutとhalt設定も停止に働きます。

### 終了処理

`destroy_node()`でKeyboardReaderを閉じ、端末を復元します。`main()`はshutdown済みかを確認してから終了処理を行います。

現コードでは`q`処理が先に`rclpy.shutdown()`を呼び、`finally`側は`rclpy.ok()`がfalseだと`destroy_node()`を呼びません。その経路ではPOSIX端末設定が復元されない可能性があります。通常のCtrl+C終了との両方で確実に`KeyboardReader.close()`を呼ぶよう、終了処理を将来修正する余地があります。

## `gamepad_servo.py`

JoyメッセージをMoveIt Servo指令へ変換します。DualShock 4向けの既定mappingですが、button／axis番号をすべてパラメータ化しています。

### defaults辞書とパラメータ宣言

`defaults`にはtopic、frame、4ボタン、6軸、deadzone、3速度係数があります。ループで全項目をdeclareするため、追加項目を1か所へまとめています。

PublisherはTwist、JointJog、Boolの3つです。Boolのdeadman topicは、同じL1操作を`LeaderFollowerMapper`のクラッチにも使えるようにしています。

内部状態は次のとおりです。

- `_cartesian_mode=True`: 初期は手先速度操作
- `_selected_joint=0`: joint 1を選択
- `_previous_buttons=[]`: button立上り検出用
- `_deadman_was_pressed=False`: 離した瞬間の停止指令用

### `_button()`

パラメータからbutton indexを得て、配列範囲内か確認してからbool化します。Joy deviceのbutton数が想定より少なくてもIndexErrorになりません。

### `_rising_edge()`

現在押下かつ前回非押下ならtrueです。モード切替や関節選択を、ボタンを押し続けた間に何度も繰り返さないために使います。

### `_axis()`

範囲外indexなら0、範囲内ならaxes値をfloat化します。絶対値が`deadzone`未満なら0へ丸め、スティック中心の微小ノイズを除去します。

### `_on_joy()`

1件のJoy入力に対する中心処理です。

1. mode buttonの立上りでCartesian／Jointを切り替える。
2. next／previousの立上りで7関節を循環選択する。
3. deadman button状態を`/leader/deadman`へ常に発行する。
4. deadman押下中だけ、現在モードの速度指令を発行する。
5. 前回押下・今回非押下ならゼロ指令を1回発行する。
6. 現在button配列を次回比較用に保存する。

キーボードと違い、ゲームパッドのJointモードはグリッパも選択できます。

### `_publish_twist()`

各axis値へlinearまたはangular speedを掛け、`TwistStamped`の6成分に入れます。axisの正負はOS／ドライバ／DS4接続方式で異なる場合があるため、`dualshock4.yaml`で番号と必要な場合は上流設定を調整します。

### `_publish_joint()`

```python
joint_names = ["joint_1", ..., "joint_6", "gripper_joint"]
```

選択indexから関節名を得て、`axis_x × joint_speed`を関節速度として送ります。

### `_publish_zero()`

ゼロTwistと、`joint_1`に速度0のJointJogの両方を送ります。どちらの操作モードでdeadmanを離しても、対応入力経路へ停止値が届くようにしています。

## teleop設定YAML

### `keyboard.yaml`

ノード名`keyboard_servo`の`ros__parameters`として、frame、3速度、timeout、2 topicを設定します。MoveIt Servo側のtopic名と合わせる必要があります。

### `dualshock4.yaml`

Linux `joy_node`で一般的なDS4番号を例示しています。L1をdeadman、Triangleをモード切替、R1／Squareを次／前関節にしています。

axesの実配置は次のコマンド等で`/joy`を表示し、実機ごとに確認します。

```bash
ros2 topic echo /joy
```

## `dynamixel_arm_api/types.py`

LeRobot側へROSメッセージ型を漏らさないため、2つのimmutable dataclassを公開します。

### `ArmObservation`

```python
@dataclass(frozen=True)
class ArmObservation:
    timestamp_sec: float
    position: dict[str, float]
    velocity: dict[str, float]
    effort: dict[str, float]
```

辞書キーは共通関節名、単位はSIです。LeRobot adapterはこの型をNumPy配列やdataset featureへ変換できます。

### `ArmRuntimeStatus`

```python
@dataclass(frozen=True)
class ArmRuntimeStatus:
    mode: str
    control_owner: str
    ready: bool
    faulted: bool
    message: str
```

`ArmStatus.msg`と同等の内容からROS headerを除いた公開型です。

## `dynamixel_arm_api/client.py`

`ArmClient`は、外部PythonプログラムがROS 2のNode、Executor、Publisher、Service Futureを直接管理せず、同期メソッドとしてアームを扱うためのFacadeです。

### コンストラクタ引数

```python
ArmClient(
    namespace="/follower",
    owner="lerobot",
    joint_names=None,
)
```

- `namespace`: 接続するアームのROS namespace
- `owner`: 制御権一覧やログに出るクライアント名
- `joint_names`: 送信を許可する関節名。省略時は標準7関節

### rclpyの所有判定

```python
self._owns_rclpy = not rclpy.ok()
if self._owns_rclpy:
    rclpy.init()
```

呼出元がまだrclpyを初期化していなければArmClientが初期化し、close時にもshutdownします。既存ROSアプリ内で作った場合は、外側が所有するrclpy全体を勝手にshutdownしません。

原則1プロセス1インスタンスを想定します。複数instanceが同じ既定Node名を使い、それぞれExecutor threadを持つ構成は避けます。

### ROS entityの構築

namespace内で次を使います。

```text
publish   commands/lerobot
publish   control_heartbeat
subscribe joint_states
subscribe arm_status（TRANSIENT_LOCAL）
client    acquire_control, release_control, stop, recover
timer     0.2秒 heartbeat
```

最新JointStateとArmStatusは別threadから更新されるため`Lock`で保護します。コールバックでは受信messageを`deepcopy()`し、middleware側オブジェクトの再利用や呼出側変更の影響を避けます。

### 内部Executor thread

```python
self._executor = MultiThreadedExecutor(num_threads=2)
self._executor.add_node(self._node)
self._spin_thread = Thread(..., daemon=True)
self._spin_thread.start()
```

ROS callbackをbackgroundで処理するため、LeRobot側は`rclpy.spin()`を呼ぶ必要がありません。2 threadのExecutorにより、timerやsubscriptionとservice responseを処理できます。

### `_on_joint_state()`と`_on_status()`

Lock内で最新messageをdeepcopyして保存するだけです。履歴は持たず、`observation()`は呼出時点の最新値を返します。時系列datasetのsampling周期はLeRobot側が管理します。

### `_publish_heartbeat()`

tokenが空なら何もせず、取得済みならtoken文字列を発行します。0.2秒timerなので、既定の1秒lease timeoutより十分短い周期です。

### `_wait_for_future()`

非同期service Futureを同期APIへ変換します。

```python
deadline = monotonic() + timeout_sec
while not future.done() and monotonic() < deadline:
    sleep(0.01)
```

Futureを完了させるROS Executorは別threadにあるため、このthreadは10 msごとに完了を確認できます。timeoutなら`TimeoutError`、Future内部例外なら原因を連結した`RuntimeError`、成功ならresponseを返します。

### `_call()`

まずserviceが見つかるまで上限時間付きで待ち、その後`call_async()`したFutureを上記関数で待ちます。service不在とservice応答なしをどちらもtimeoutとして明確に扱います。

### `wait_until_ready()`

最初のJointStateとArmStatusが両方そろうまで20 msごとに確認します。ここでのreadyは「2 topicを受信できた」という意味で、`ArmRuntimeStatus.ready`がtrueになるまで待つ関数ではありません。

### `acquire_control()`

owner、固定モード`LEROBOT`、timeoutを`AcquireControl.Request`へ入れます。拒否responseならmessageを使って例外にし、成功ならtokenを保存して直ちにheartbeatを1回送ります。

### `release_control()`

tokenがなければ何もしないidempotentな処理です。tokenがあればReleaseControlを呼び、成功後にローカルtokenを空にします。失敗時はtokenを保持するため、原因処理後の再試行余地があります。

### `observation()`

最新JointStateをLock内でコピーし、未受信なら例外にします。nameとposition／velocity／effortをそれぞれ辞書化します。

```python
timestamp = sec + nanosec * 1e-9
return ArmObservation(timestamp, positions, velocities, efforts)
```

配列長が一致しない場合は`strict=False`なので短い側までです。標準ドライバは3配列を全関節分発行します。

### `status()`

最新ArmStatusをコピーし、ROS非依存な`ArmRuntimeStatus`へ移します。未受信なら例外です。

### `send_joint_positions()`

tokenがなければ、topicを発行する前に拒否します。指定キーが許可関節名以外なら`ValueError`です。辞書の順序でJointStateを作り、位置をfloatへ変換して`commands/lerobot`へ発行します。

部分辞書も許可されます。その後CommandRouterとMotorIoNodeを経て、未指定関節は前回目標保持になります。

### `stop()`と`recover()`

`stop()`はreason付きStop serviceを呼び、ローカルtokenを無効化します。`recover()`はowner名をrequesterとしてRecover serviceを呼びます。どちらもresponseが失敗なら例外にします。

### `close()`

二度呼ばれても最初の1回だけ処理します。可能なら制御権を返し、必ず次を実行します。

1. Executorを最大1秒でshutdown
2. 内部Nodeをdestroy
3. spin threadを最大1秒join
4. 自分がrclpyを初期化した場合だけrclpy.shutdown

`release_control()`が例外でも`finally`以下は実行されます。

### context manager

`__enter__()`はselfを返し、`__exit__()`はcloseします。推奨使用形は次です。

```python
with ArmClient() as arm:
    arm.wait_until_ready()
    arm.acquire_control()
    observation = arm.observation()
    arm.send_joint_positions({"joint_1": 0.1})
```

例外が起きてもcloseされ、可能な範囲で制御権を返せます。

### package公開面

`dynamixel_arm_api/__init__.py`は`ArmClient`、`ArmObservation`、`ArmRuntimeStatus`を再exportします。LeRobot側は内部ファイルではなく次の形でimportできます。

```python
from dynamixel_arm_api import ArmClient
```

## `dynamixel_arm_tools`

### `inspect_config.py`

実機へ接続せずYAMLだけを検査するCLIです。

1. `argparse`で位置引数`config_file`を受け取る。
2. coreの`load_arm_config()`を呼ぶ。
3. 成功ならアーム名、role、read-only、port、baudrateを表示する。
4. 全関節の名前、ID、model、可動範囲を表示する。

設定矛盾はcoreの`ConfigurationError`がそのまま表示されます。`setup.py`により`ros2 run dynamixel_arm_tools inspect_config <file>`として実行できます。

### `scan_bus.py`

Torqueレジスタへ触れず、指定ID範囲のModel Numberを読む探索CLIです。

引数はport必須、baudrate既定3 Mbps、min ID既定0、max ID既定20です。IDは0～252の昇順だけを許可します。

Transportを開いた後、範囲内の各IDについて`MODEL_NUMBER`を個別readします。`CommunicationError`のIDは未検出として次へ進み、成功したIDとmodel numberを表示します。`finally`で必ずportを閉じ、最後に検出数を表示します。

未接続IDのtimeoutを順に待つため、広い範囲を指定すると時間が掛かります。複数USB変換器を同時に同じportへ接続するツールではなく、1本のバスを調べます。

## `simulation_visualizer.py`

`SimulationVisualizer`は、簡易シミュレータの状態とキーボードのCartesian指令を`visualization_msgs/MarkerArray`へ変換します。

### 入力と内部状態

`/follower/applied_joint_command`から全関節の目標を、`/servo_node/delta_twist_cmds`から最新Twistを受信します。`tf2_ros.Buffer`と`TransformListener`を持ち、`base_link`から`tool0`への最新TFを取得します。

目標値は関節名辞書へマージします。Twistは受信したPC単調時計時刻とともに保存し、`command_timeout_sec`を超えた古い矢印を消せるようにします。

### Marker生成

- `current_tool`: tool0位置に緑色の球
- `tool_path`: 3 mm以上動いた点を最大500点保持する青いLINE_STRIP
- `command_values`: 7関節のrad／degを表示する白いTEXT_VIEW_FACING
- `linear_command`: Twist並進成分を示す赤いARROW
- `angular_command`: Twist角速度ベクトルを示す紫のARROW

Twistの`header.frame_id`とtool0の位置が異なる座標系にならないよう、矢印の始点はそのframeからtool0へのTFを別途取得します。ゼロ指令またはtimeout時は同じnamespace／IDへ`Marker.DELETE`を送り、古い矢印をRViz上に残しません。

20 Hzのtimerは文字、指令矢印、手先球、軌跡を1つのMarkerArrayとして`/follower/simulator/markers`へ発行します。TFがまだ生成されていない起動直後は、数値表示だけを発行しながらTFを待ちます。

## LeRobot adapterを追加する際の境界

このリポジトリ側は`ArmClient`までを安定APIとし、別ディレクトリのLeRobotプロジェクト側で次を実装する想定です。

```text
LeRobot Robot interface
├─ connect()    → ArmClient生成、wait、acquire
├─ get_observation() → ArmObservationをtensor/ndarrayへ変換
├─ send_action()     → action配列を関節名辞書へ変換
└─ disconnect() → ArmClient.close()
```

カメラ画像、dataset schema、VLA policy、学習ループはLeRobot側へ置きます。基礎制御側にはLeRobot本体を依存させず、ROS 2を隠蔽した小さなPython APIだけを公開することで、両プロジェクトを独立して更新できます。
