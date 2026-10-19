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
- グリッパは6関節軌道に含めません。再生中もドライバが既存の目標を保持します。本版の外部APIにはグリッパ操作はありません。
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

プレビューだけを表示するには、別端末で次を実行します。Ctrl-Cで配信終了します。モータへの指令は送信しません。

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

時間を決めて記録する場合は`--duration 10`を追加します。最初の状態受信から10秒を記録します。初回受信は最大5秒待ち、`--wait-timeout`で変更できます。既存ファイルを上書きしません。記録開始後の受信間隔・送信時刻の間隔が既定0.5秒を超える、時刻逆転、重複、非有限角度、関節不足があればエラーとし保存しません。開始前にpublisherを起動してください。必要な場合だけ`--max-gap 1.0`等で変更します。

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

記録終了後、**教示launchを終了してから**再生用の`follower.launch.py`を起動します。稼働中のトルク切替機能は設けず、ポート所有とトルク状態が明確な起動単位で切り替えます。

## 6. repeat：検査・確認・移動・再生する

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
