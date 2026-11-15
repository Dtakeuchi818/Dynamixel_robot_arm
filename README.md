# Dynamixel 6関節アーム：軌道実行・teach & repeat

XM430/XM540系Dynamixelアームを、**時刻付き6関節角度軌道**で動作させるROS 2 Jazzyワークスペースです。手で動かした実測関節角度を記録し、同じ実行窓口から再生できます。LeRobot／VLAも、関節角度と時間列へ変換すれば同じAPIを利用できます。

MoveIt、Servo、キーボード／ゲームパッド操作、独立したPTP実行系は削除しました。ros2_controlのJointTrajectoryController（JTC）、通信・保護機能、URDF、RViz、簡易シミュレータは使用します。

> 実機への新しい軌道実行機能は未検証です。設定例のID・機種・原点・方向・可動域、URDFの形状・慣性を実機に合わせて確認してください。RViz表示は衝突検出ではありません。ソフトウェア停止は電源遮断の代替ではなく、通信断では保持も保証できません。教示時のトルクOFFでは自重落下を防ぐ支持が必要です。

## 1. 構成と外部契約

```text
手動教示 → 実測記録(JSON) ──┐
                           ├→ execute_trajectory action
LeRobot / VLA → [N,6]+時刻 ─┘      │ 検査・排他・監視
                                   ▼
                         JointTrajectoryController
                                   ▼
                    command_router（実行許可・保持）
                                   ▼
                    motor_io / joint_command_simulator
                                   ▼
                          実測状態 → TF / RViz
```

- 関節順：`joint_1, joint_2, joint_3, joint_4, joint_5, joint_6`。角度rad、時間秒、絶対関節角です。
- 初期点は時刻0秒。2点以上、時刻は厳密な昇順、間隔1 ms以上、全長3600秒以下です。
- 既存の6関節軌道ではグリッパ目標を変更しません。グリッパ付きversion 2軌道と開閉APIは[グリッパ教示手順](docs/gripper_teaching.md)を参照してください。
- サーバが速度を生成し、JTCが3次Hermite補間します。開始・終了・反転点では速度0です。手の振動や計測ノイズまで無条件に実行するものではなく、制約違反を拒否します。
- 成功は、JTCの結果に加え、実測終点が許容誤差内であることを確認した場合に返します。

詳細：[アーキテクチャ](docs/architecture.md)、[インターフェース](docs/interfaces.md)、[ソースコード解説](docs/source_code_guide/README.md)。

## 2. 必要環境とビルド

Ubuntu 24.04、ROS 2 Jazzy、システムPython 3.12を想定します。以下はリポジトリのルートで実行します。端末ごとにROS環境と本ワークスペースを読み込んでください。

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep python3-pytest python3-venv python3-yaml python3-numpy ros-jazzy-dynamixel-sdk
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

`topic_based_ros2_control`は`src/`内の既存ソースをビルドします。この作業開始前からあった、実測初期角を使う修正は維持しています。

### 以前のMoveIt版から移行する場合

古い`build/`には削除した設定へのシンボリックリンクが残り、古い`install/`には廃止したlaunchやコマンドが残ることがあります。新しい端末でROS本体のみを読み込み、別の生成先にクリーンビルドしてください。古いワークスペースのsetupは重ねて読み込まないでください。

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base log_trajectory build --build-base build_trajectory --install-base install_trajectory --symlink-install
source install_trajectory/setup.bash
```

以降の`source install/setup.bash`は、この場合`source install_trajectory/setup.bash`へ読み替えます。

## 3. 最初にシミュレータで実行する

端末A：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch dynamixel_arm_bringup follower.launch.py use_simulator:=true
```

画面がない環境では`use_rviz:=false`を追加します。実機のシリアルポートは開きません。模擬状態は50 Hzで更新されます。重力・衝突・摩擦は再現しません。

端末B：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 control list_controllers --controller-manager /follower/controller_manager
ros2 run dynamixel_arm_tools teach_repeat validate examples/trajectory.json --config src/dynamixel_arm_bringup/config/follower.example.yaml
ros2 run dynamixel_arm_tools teach_repeat prepare examples/trajectory.json --config src/dynamixel_arm_bringup/config/follower.example.yaml --seconds 5
ros2 run dynamixel_arm_tools teach_repeat repeat examples/trajectory.json --config src/dynamixel_arm_bringup/config/follower.example.yaml
```

`joint_state_broadcaster`と`arm_controller`がactiveであることを確認します。`prepare`は実際に動作して先頭姿勢へ移動します。`repeat`は先頭姿勢との差が0.05 radを超えると実行しません。再生は1回です。連続再生は終点と始点を接続した軌道を明示して作成してください。

プレビューだけを表示するには、`follower.launch.py`を起動した状態で、別端末で次を実行します。現在状態のモデルに加え、青い半透明の`PreviewRobot`が保存軌道の角度を記録時刻に合わせて再生します（補間なし、点間は直前の角度を保持、`--speed`対応）。約5 ms周期で再生位置を確認するため、それより密な保存点は最新点に進みます。1回再生後は終点を保持し、再実行すると先頭から再生します。Ctrl-Cで配信終了します（モデルは最後の姿勢が残る場合があります。RVizの`PreviewRobot`で非表示にできます）。モータへの指令は送信しません。

```bash
ros2 run dynamixel_arm_tools teach_repeat preview examples/trajectory.json --config src/dynamixel_arm_bringup/config/follower.example.yaml
```

## 4. 実機設定と再生用起動

`runtime_configs/follower.yaml`、`leader.yaml`、`teaching.yaml`は編集の出発点です。コメントにある通り校正済みであるとは限りません。

確認する項目：

| 設定 | 内容 |
|---|---|
| `bus.port` | `/dev/serial/by-id/...`など、対象アームを固定できるパスを推奨 |
| `bus.baudrate` | 全モータと一致させる |
| `joints[].id / model / expected_model_number` | 実機のID・対応機種・モデル番号 |
| `zero_position_raw / direction / gear_ratio` | 関節角radへの変換 |
| `lower_limit_deg / upper_limit_deg` | ROS関節原点を基準とする可動域 |
| `velocity_limit` | rad/s |
| `max_command_step` | 1通信更新あたりの最大変化量rad |
| `arm.read_only` | 再生false、手動教示true |
| `arm.torque_on_activate` | 実機再生true、手動教示false |

URDFの関節軸・リンク原点・寸法も合わせてください。外部制約の検査は`config_file`の可動域を使い、表示はURDFを使います。

校正・小振幅確認は[初期実機確認](docs/first_hardware_check.md)を参照してください。実機へ接続する前に配置と停止手段を確認し、次を起動します。

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py config_file:="$PWD/runtime_configs/follower.yaml"
```

起動時にはTorque OFF → Watchdog解除 → 現在角の読出しと範囲確認 → 現在角を目標に設定 → Watchdog設定 → Torque ONの順に処理します。起動時角度が範囲外なら起動を拒否します。

同じシリアルポートに対し、教示launch、再生launch、`check_motor`、バス走査を同時に起動しないでください。

## 5. teach：手で動かして記録する

### リーダーアームを記録する

端末Aで教示専用起動を行います。このlaunchは`read_only=true`を必須とし、誤って再生用設定を渡した場合は接続前に拒否します。

```bash
ros2 launch dynamixel_arm_bringup teach.launch.py config_file:="$PWD/runtime_configs/leader.yaml" namespace:=leader
```

端末Bで記録を開始し、手でアームを動かし、Ctrl-Cで終了・保存します。

```bash
mkdir -p datasets
ros2 run dynamixel_arm_tools teach_repeat record datasets/teach_001.json --topic /leader/joint_states --source-config runtime_configs/leader.yaml --mapping runtime_configs/leader_to_follower.yaml
```

時間を決めて記録する場合は`--duration 10`を追加します。最初の状態受信から10秒を記録します。初回受信は最大5秒待ち、`--wait-timeout`で変更できます。保存先が既に存在する場合は記録開始前に上書きを確認します。`y`・`yes`・`OK`で承認すると、記録が正常に終了した時点で上書きします。Enter・拒否・入力終了では記録をキャンセルし、既存ファイルを保持します。記録開始後の受信間隔・送信時刻の間隔が既定0.5秒を超える、時刻逆転、重複、非有限角度、関節不足があればエラーとし保存しません。開始前にpublisherを起動してください。必要な場合だけ`--max-gap 1.0`等で変更します。

リーダーからフォロワーへの変換は次の式です。`offset`はradです。記録時に変換し、保存後のファイルはフォロワーの関節座標系になります。

```text
q_follower = direction × scale × q_leader + offset
```

`runtime_configs/leader_to_follower.yaml`の6関節分を校正してください。自動クラッチや実機フォロワーの同時追従は本版にはありません。

### フォロワー自身を手で動かして記録する

再生launchを終了し、アームを支持してから教示専用起動に切り替えます。

```bash
ros2 launch dynamixel_arm_bringup teach.launch.py config_file:="$PWD/runtime_configs/teaching.yaml" namespace:=follower
```

別端末：

```bash
ros2 run dynamixel_arm_tools teach_repeat record datasets/teach_002.json --topic /follower/joint_states --source-config runtime_configs/teaching.yaml
```

直接教示では、教示用と再生用の原点・方向・減速比を一致させます。`--mapping`は不要です。

記録終了後、**教示launchを終了してから**再生用の`follower.launch.py`を起動します。教示と再生は起動単位で切り替えます。通常followerでは動作中でも、[キーボードによる手動姿勢調整](docs/manual_pose_adjustment.md)も利用できます。

## 6. repeat：検査・確認・移動・再生する

### teach・LeRobot共通の補間ファイル

記録時に`--interpolate --resample-dt 0.02`を追加すると、元のJSONに加えて、同じディレクトリへ`teach_001_interpolated.json`のような補間済みファイルを保存します。記録時は生データと補間済みファイルの既存保存先をまとめて提示し、上書きを確認します。後処理の`resample`コマンドとLeRobot保存例は引き続き上書き禁止です。生データを先に保存し、追加ファイルの生成に失敗しても生データは保持します。ここでの生データはマッピング適用後の関節角radです。

```bash
ros2 run dynamixel_arm_tools teach_repeat record datasets/teach_001.json --topic /leader/joint_states --source-config runtime_configs/leader.yaml --mapping runtime_configs/leader_to_follower.yaml --interpolate --resample-dt 0.02
```

既存のteachまたはLeRobotの共通軌道JSONからも生成できます。この後処理自体はROS・実機への接続を必要としません。

```bash
ros2 run dynamixel_arm_tools teach_repeat resample datasets/teach_001.json datasets/teach_001_interpolated.json --resample-dt 0.02
# ROSなしでは、dynamixel_arm_coreとdynamixel_arm_toolsがimportできるPython環境で実行
python3 -m dynamixel_arm_tools.teach_repeat resample datasets/teach_001.json datasets/teach_001_interpolated.json --resample-dt 0.02
```

既存再生と同じ単調3次Hermite曲線を指定周期で評価します。開始・終了姿勢と全長を保持し、周期は1 ms以上、格子点数は100万点までです。終点とグリッパ開閉切替時刻を優先し、1 ms未満の間隔が生じる近傍格子点を除くため、一部の間隔は指定周期と異なります。グリッパ実測角は線形補間、二値目標は直前値保持です。

この処理は補間であり、手ぶれ・予測ノイズを除去する平滑化は行いません。処理条件、元ファイル名とSHA-256を`metadata.processing`へ記録します。保存形式は従来どおり位置と時刻で、再生時には速度を再計算するため、元の補間曲線の厳密な再現は保証しません。生成だけでは実機制約の検査は行わず、以下の`validate / preview / prepare / repeat`へ補間済みファイルを指定して確認します。補間だけで速度・加速度超過が解消するとは限りません。

### 保存した軌道の再生

再生launchを起動した上で、以下を順に実行します。`--config`にはlaunchの`config_file`と同じファイルを指定してください。例は元の20%の速度です。

```bash
ros2 run dynamixel_arm_tools teach_repeat validate datasets/teach_001.json --config runtime_configs/follower.yaml --speed 0.2
ros2 run dynamixel_arm_tools teach_repeat preview datasets/teach_001.json --config runtime_configs/follower.yaml --speed 0.2
```

プレビューを確認してCtrl-Cで終了します。その後：

```bash
ros2 run dynamixel_arm_tools teach_repeat prepare datasets/teach_001.json --config runtime_configs/follower.yaml --seconds 10
ros2 run dynamixel_arm_tools teach_repeat repeat datasets/teach_001.json --config runtime_configs/follower.yaml --speed 0.2
```

- `speed=0.2`は時間を5倍にします。元の記録ファイルは変更しません。
- 教示ノイズで加速度制限を超える場合は速度を下げます。位置が範囲外なら速度を下げても通りません。校正または教示姿勢を修正してください。
- `prepare`の速度・加速度が大きすぎる場合は`--seconds`を増やします。
- CLIの`--acceleration-limit`はローカル検査用です。サーバ側の上限を緩和しません。
- Ctrl-C、またはPython APIの`cancel()`は進行中actionをキャンセルします。サーバは出力許可を閉じて現在位置保持へ移行します。
- 実行中の異常はFAULTになります。原因を除去した後に復旧し、必要に応じて先頭姿勢へ再移動します。`recover`はモードの復旧要求で、Watchdogやモータ異常の解除ではありません。通信・モータ保護からの復帰には原因除去後の再起動が必要な場合があります。

```bash
ros2 service call /follower/stop dynamixel_arm_interfaces/srv/Stop "{reason: 'operator stop'}"
ros2 service call /follower/recover dynamixel_arm_interfaces/srv/Recover "{requester: 'operator'}"
```

## 7. RVizの見方

CADから実形状のRVizモデルを作る手順：[CADからRViz表示モデルを作成する](docs/cad_to_rviz.md)。

`follower.launch.py`はRVizと表示ノードを起動します。

| 表示 | 意味 |
|---|---|
| RobotModelと緑の線 | 実測の現在姿勢 |
| オレンジの線 | ドライバに適用された関節指令姿勢 |
| 青の線・半透明の線 | 予定手先軌道と代表姿勢 |
| 水色の線 | 実測手先軌跡（最大3000点） |
| テキスト | 制御モード、経過／全体時間、適用指令と実測角の最大誤差 |

Fixed Frameは`base_link`、RobotModelは`/follower/robot_description`、MarkerArrayは`/follower/trajectory_markers`です。予定軌道は補間曲線をサンプリングした表示です。長い軌道は表示用に間引きますが、実行データは間引きません。手先位置はURDFから計算するため、モデル寸法が不正なら実機と一致しません。新しいプレビューを受けると実測軌跡を消去します。

教示時のモデル表示には、教示launch起動後に別途次を使えます。follower再生launchと同時には起動しないでください。

```bash
ros2 launch dynamixel_arm_description display.launch.py joint_states_topic:=/leader/joint_states
```

## 8. LeRobot／VLAからの接続

本リポジトリはLeRobot自体やモデルを起動しません。外部プログラムが出力を**絶対関節角rad、6関節順、時刻列**へ変換します。正規化値・度・エンコーダ生値・相対角・手先姿勢をそのまま送らないでください。逆正規化やIKは外部側の責務です。

### 同一マシンのPythonプログラム

端末Aで実機またはシミュレータの再生launchを起動します。端末BではROSとワークスペースを読み込んでから外部プログラムを起動します。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 examples/lerobot_trajectory.py
```

コードの要点：

```python
from dynamixel_arm_api.trajectory_client import TrajectoryClient
from dynamixel_arm_core.trajectory import Trajectory, JOINTS

with TrajectoryClient('/follower') as arm:
    arm.wait_until_ready()
    observed = arm.observation(max_age_sec=0.3)
    q0 = tuple(observed.position[n] for n in JOINTS)
    q1 = tuple(q + (0.02 if i == 0 else 0.0) for i, q in enumerate(q0))
    chunk = Trajectory((0.0, 1.0, 2.0), (q0, q1, q0))
    arm.execute(chunk)  # 完了・実測到達確認まで待つ。失敗は例外。
```

`examples/lerobot_trajectory.py`の`execute_action_chunk()`に、ポリシーの`[N,6]`の角度列を渡す例があります。現在実測を時刻0に置き、最初の予測角までの接続時間を明示します。接続区間も制約検査の対象です。

予測軌道を実行せず保存するには、同ファイルの`save_action_chunk()`を利用できます。入力は逆正規化済みの絶対関節角radの`[N,6]`（2点以上）です。保存時には実測始点を追加せず、モータやROSへ接続しません。一定周期の出力なら次のように呼びます。

```python
from examples.lerobot_trajectory import save_action_chunk

save_action_chunk(
    actions_rad,
    "datasets/policy_001.json",
    "datasets/policy_001_interpolated.json",
    sample_period_sec=0.1,
    resample_dt=0.02,
    chunk_id=1,
)
```

不等間隔なら`times=[0.0, ...]`で各点の時刻（秒）を渡します。先頭0、間隔1 ms以上、全長3600秒以下という共通形式の制約が適用されます。7次元出力のグリッパは6関節角に混ぜず、共通のversion 2 `Trajectory`へ分離して設定し、下記のcore APIへ渡してください。

関節角配列をJSONへ出力済みの場合は、CLIでも保存できます。`--actions-json`指定時は保存のみを行います。

```bash
python3 examples/lerobot_trajectory.py --actions-json datasets/actions.json --raw-file datasets/policy_001.json --processed-file datasets/policy_001_interpolated.json --sample-period 0.1 --resample-dt 0.02
```

共通APIは`dynamixel_arm_core.trajectory_processing`の`trajectory_from_actions()`、`resample_trajectory()`、`save_trajectory_pair()`、`resample_file()`です。ROSなしで利用でき、`save_trajectory_pair(..., metadata={"source": "lerobot", "chunk_id": 1})`で生成元も保存できます。保存後はteachと同じ手順で検査・プレビューし、`prepare`で開始姿勢へ移動してから再生します。重複する推論チャンクは単純連結せず、採用区間と時間列を確定してから処理してください。チャンク間の連続実行機能は追加しません。

制御権とheartbeatは実行サーバが管理するため、通常は`acquire_control()`を呼びません。action実行は1件ずつ排他です。重なった要求は拒否します。現版は**chunkを完了してから次を送る停止型**です。先読み連続置換や非同期推論とのシームレスな接続には未対応です。まずteach&repeatと同じ軌道で外部接続を確認し、連続更新の仕様は別途追加します。

### LeRobotの仮想環境

`rclpy`のバイナリと同じPython 3.12を使用します。conda等で異なるPythonを使う場合は、ROS対応の別プロセスに軌道変換・送信を分離してください。

```bash
/usr/bin/python3 -m venv --system-site-packages .venv
source .venv/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python -c 'import rclpy; from dynamixel_arm_api.trajectory_client import TrajectoryClient'
```

LeRobotのインストール方法やモデル固有APIには依存しません。観測辞書`observed.position`はrad、`velocity`はrad/s、`effort`は設定された電流換算による推定値です。カメラ同期やLeRobotデータセット書出しは本版の対象外です。

別プロセス・別マシンからは、同じROS_DOMAIN_ID、互換RMW、ROSメッセージ型、ネットワーク疎通を用意し、`/follower/execute_trajectory`へ`control_msgs/action/FollowJointTrajectory`を送信できます。入力はpositionsとtime_from_startだけ、header.stampは0です。JTC内部のactionや指令topicへ直接送ると事前検査を迂回するため、外部接続には使わないでください。

## 9. 診断と検証

```bash
ros2 topic echo /follower/arm_status --once
ros2 topic hz /follower/hardware/joint_states
ros2 topic echo /follower/diagnostics --once
ros2 action info /follower/execute_trajectory
python3 -m pytest src/dynamixel_arm_core/test src/dynamixel_arm_driver/test src/dynamixel_arm_tools/test src/dynamixel_arm_control/test -q
```

検証内容と制限：[検証手順](docs/simulation.md)。パッケージ・ファイルの責務：[ソースコード解説](docs/source_code_guide/README.md)。

### 送信した角度指令の生値を表示

`motor_io_node` の `log_raw_commands`（既定 `false`）で、送信したGoal Positionの整数値を標準出力へ表示できます。
フォロワー起動時は `ros2 launch dynamixel_arm_bringup follower.launch.py log_raw_commands:=true` を指定します（必要に応じて `config_file:=...` も指定）。
実行中は次のコマンドで切り替えられます。

```bash
ros2 param set /follower/motor_io log_raw_commands true   # ON
ros2 param set /follower/motor_io log_raw_commands false  # OFF
```

出力例: `[/follower/motor_io] Goal Position TX (SDK): id=1 raw=2048, id=2 raw=2100`

表示値は速度・関節範囲制限と整数変換を適用した実際の送信データです。起動時・指令途絶時の保持指令も表示します。
SDK送信成功後の表示であり、モータの受信・到達を保証するものではありません。FakeTransportでは `(FAKE)` と表示し、簡易シミュレータは対象外です。
ON時は送信ごとに出力するため、確認後はOFFに戻してください。

### 受信した位置の生値を表示

`log_raw_states`（既定 `false`）で、受信したPresent Positionの整数値だけを標準出力へ表示できます。送信表示とは独立して切り替えられます。

```bash
ros2 param set /follower/motor_io log_raw_states true   # ON
ros2 param set /follower/motor_io log_raw_states false  # OFF
```

起動時は `follower.launch.py`、`leader.launch.py`、`teach.launch.py` に `log_raw_states:=true` を指定します。リーダーの場合は上記ノード名を `/leader/motor_io` に変更してください（教示起動では指定したnamespaceに従います）。

出力例: `[/follower/motor_io] present_position_raw RX (SDK): id=1 raw=2048, id=2 raw=2100`

表示値は単位変換前の符号付き位置生値です。
追加の読出しは行わず、Present Positionの取得成功時に表示します。FakeTransportは `(FAKE)`、簡易シミュレータは対象外です。出力量が多いため、確認後はOFFに戻してください。

### 送信・受信した位置の生値をCSVへ記録

`motor_io_node` の `record_positions`（既定 `false`）をONにすると、Goal Position送信とPresent Position受信、および両者から順運動学で求めたtool0位置を同じCSVへ記録します。標準出力の設定とは独立しています。

```bash
# 記録OFF中に保存先を指定（既定はリポジトリルート直下の arm_move_logs）
ros2 param set /follower/motor_io position_csv_directory /tmp/arm_positions
# 記録開始
ros2 param set /follower/motor_io record_positions true
# 記録停止・残りのデータを書き出してファイルを閉じる
ros2 param set /follower/motor_io record_positions false
```

ノード停止時（Ctrl+C／SIGTERM）も自動停止してファイルを閉じます。ONにするたびにローカル時刻の `YYYY-MM-DD-HH-MM-SS.csv` と同名のJSONメタデータを作り、開始・終了時に保存先をログへ表示します。同じ秒に記録を再開した場合など、同名ファイルがあるときだけ `_1`、`_2` の連番を付けて上書きを防ぎます。記録中の保存先変更は拒否します。リーダーではノード名を `/leader/motor_io` に変更してください。

起動時から記録する場合は、`follower.launch.py`、`leader.launch.py`、`teach.launch.py` に `record_positions:=true position_csv_directory:=/tmp/arm_positions` を追加します。起動時の現在位置取得や保持指令、指令途絶時の保持指令も対象です。FakeTransportはJSONに `FAKE` と記録し、簡易シミュレータは対象外です。

CSVの列は次のとおりです。1行が1モータ、同じ同期通信内のモータは時刻と連番を共有します。

| 列 | 内容 |
| --- | --- |
| `elapsed_ns` | 記録開始から通信完了までの経過時間（ns） |
| `event` | `tx`：Goal Position送信、`rx`：Present Position受信 |
| `sequence` | バス起動からの位置通信イベント連番（成功分のみ） |
| `command_sequence` | TX自身の連番／RX読出し開始時点の最新の成功したTX連番。送信前は空欄 |
| `motor_id` | Dynamixel ID |
| `position_raw` | 実際の送信・受信データから得た符号付き位置整数値 |
| `io_start_ns` / `io_end_ns` | 記録開始から通信処理の開始／完了までの経過時間（ns） |
| `tool0_command_x_m` / `tool0_command_y_m` / `tool0_command_z_m` | 最新のGoal Position指令から求めたtool0位置（URDFルートリンク基準、m） |
| `tool0_measured_x_m` / `tool0_measured_y_m` / `tool0_measured_z_m` | 最新のPresent Position実測値から求めたtool0位置（URDFルートリンク基準、m） |

送受信の時刻は共通の `monotonic_ns()` で取得し、OSの時刻補正の影響を避けます。JSONには開始時のUTC時刻（Unix ns）、単調増加時計の基準値、IDと関節名の対応を保存します。UTCと単調増加時計の基準値は連続して取得した概算の対応です。
`command_sequence` で受信を直前の指令と対応付けられます。途中から記録を開始すると、記録開始前のTX番号を参照する場合があります。PC側SDK通信の開始・終了時刻であり、モータ内部の測定時刻や受信・到達を保証するものではありません。

tool0位置はlaunchから渡される展開済みURDFと、Dynamixel設定の原点・方向・減速比を使用して計算します。各Present Position受信時に実測XYZを、各Goal Position送信時に指令XYZを更新し、各CSV行にはその時点で最新の両方を保存します。最初の完全な6軸値を得る前の列は空欄です。1通信内の各モータ行ではXYZ値が重複します。実際の基準・対象フレーム名と単位は同名JSONの `tool0` にも保存します。
標準の `follower.launch.py`、`leader.launch.py`、`teach.launch.py` はURDFを自動で渡します。`motor_io_node` を単体または独自launchから起動してCSV記録する場合は、展開済みURDFを文字列パラメータ `robot_description` として渡してください。

CSVは別スレッドで書き込みます。書込み失敗やキュー満杯時は記録を停止し、エラーを表示して `record_positions` を自動で `false` に戻します。モータ制御は継続します。JSONの `complete` と `error` で正常終了を確認できます。強制終了（SIGKILL）や電源断では終了処理・全データ保存は保証されません。

### CSV記録終了時の6軸位置グラフ

`plot_positions` は既定 `true` です。記録をOFFにするかノードを正常終了すると、CSVと同じ保存先へ同名のPNGを生成します（例：`arm_move_logs/2026-10-20-15-30-00.png`）。

```bash
# PNG生成の設定（記録開始時の値を、その記録に適用）
ros2 param set /follower/motor_io plot_positions true
ros2 param set /follower/motor_io record_positions true
# CSVを閉じ、PNG生成をバックグラウンドで開始
ros2 param set /follower/motor_io record_positions false
```

PNGは3行×2列の6軸比較です。横軸は記録開始から通信完了までの時間［秒］、縦軸は校正済み関節角度［deg］です。指令位置はオレンジの階段線、実測位置は青の実線で表示します。指令は次の送信まで保持されるものとして描き、最後の指令線は記録データの最終時刻まで延ばします。送信のない軸は実測線のみ、データのない軸は `No data` と表示します。

JSONへ記録開始時の原点・方向・減速比・1 tickあたりの角度を保存し、描画はその情報とCSVだけを使用します。後から校正ファイルを変更しても描画条件は変わりません。CSVの生値はそのまま保存します。

PNG保存完了または失敗をログに表示します。描画失敗時もCSVは保持し、JSONの `plot_status`（`pending` / `saved` / `failed` / `disabled`）と `plot_error` で確認できます。ノード正常終了時は描画完了まで待ちます。PNGが不要なら、記録開始前に `plot_positions false` を設定してください。起動時は各launchの `plot_positions:=false` でも無効化できます。

描画依存は `python3-matplotlib`（ROSパッケージ依存に追加済み）です。GUI・ディスプレイ接続は不要です。

## グリッパを含む把持・移動

[グリッパ付き直接教示・再生](docs/gripper_teaching.md)に、キーボード／手動の切替、軸別トルク、電流制限、version 2の記録形式、開閉API、再生手順をまとめています。画像付き収録と7次元の学習・推論は[LeRobot側の手順](../LeRobot_VLA/docs/gripper_learning.md)を参照してください。

### 直接教示の自重補償（デフォルトOFF）

質量・重心を使う電流制御によって、直接教示中の重さを軽減できます。校正済みURDFと専用設定を用意し、`gravity_compensation:=true`または`/leader/gravity_compensation/enable`サービスでONにします。OFFでは全軸Torque OFFになります。準備・設定例・切替方法・異常時の扱いは[自重補償ガイド](docs/gravity_compensation.md)を参照してください。既存の教示起動はデフォルトで補償OFFのままです。

通常followerで動作中でも手で姿勢を変更する操作は、[手動姿勢調整](docs/manual_pose_adjustment.md)を参照してください。

通常followerでも`ros2 run dynamixel_arm_tools gripper_keyboard --namespace /follower`でEnter / `o` / `c`によるグリッパ開閉が可能です（グリッパ校正・起動時Torque ONが必要）。アームの`f`による解放中も操作できます。軌道の開閉指令との優先順位などは[操作仕様](docs/manual_pose_adjustment.md#通常followerでのグリッパ開閉)を参照してください。
