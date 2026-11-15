# ROS・Pythonインターフェース

既定namespaceは`/follower`。launch構成はこのnamespaceに固定している。Python APIのnamespace引数だけを変更してもlaunch全体は変更されない。

## 外部公開

| 名前 | 型 | 内容 |
|---|---|---|
| `/follower/execute_trajectory` | `control_msgs/action/FollowJointTrajectory` | 検査・排他・監視付き実行 |
| `/follower/joint_states` | `sensor_msgs/msg/JointState` | 標準の現在関節状態 |
| `/follower/arm_status` | `dynamixel_arm_interfaces/msg/ArmStatus` | HOLD / TRAJECTORY / FAULT / DISABLED / MANUAL_FREE / TORQUE_SWITCHING、所有者 |
| `/follower/stop` | `dynamixel_arm_interfaces/srv/Stop` | FAULTへ移行 |
| `/follower/recover` | `dynamixel_arm_interfaces/srv/Recover` | 原因除去後にHOLDへ復帰要求 |
| `/follower/preview/joint_states` | `sensor_msgs/msg/JointState` | 表示専用。保存角度を時刻に合わせて配信、補間なし。実機指令には接続しない |
| `/follower/trajectory_preview` | `trajectory_msgs/msg/JointTrajectory` | 表示専用。TRANSIENT_LOCAL |
| `/follower/trajectory_markers` | `visualization_msgs/msg/MarkerArray` | 現在・指令・予定・実測軌跡 |

外部actionは関節順`joint_1`〜`joint_6`固定。各点はpositionsとtime_from_startのみ。時刻間隔1 ms以上、全長3600秒以下。velocities、accelerations、effort、非ゼロのheader.stampは拒否する。許容誤差は要求値をそのまま採用せずサーバ設定を適用する。feedbackはJTCのdesired/actual/error。result.error_code=0かつactionのSUCCEEDEDが成功条件。不正形式や制約違反・同時実行はgoal拒否。開始後の問題はABORTED、通常キャンセルはCANCELEDとなる。

## 内部経路

| 名前 | 型 | 用途 |
|---|---|---|
| `arm_controller/follow_joint_trajectory` | FollowJointTrajectory action | JTC実行。外部から直接使用しない |
| `commands/ros2_control` | JointState | topic-basedプラグイン→router |
| `trajectory_enable` | Bool | 実行サーバの50 ms周期出力許可 |
| `hardware/joint_commands` | JointState | router→driver/simulator |
| `hardware/joint_states` | JointState | driver/simulator→controller・実行監視 |
| `gripper/is_closed` | Bool | 校正済み実測位置の開閉状態（閉=true）。グリッパありの場合に毎周期配信 |
| `applied_joint_command` | JointState | ドライバ適用済み目標 |
| `diagnostics` | DiagnosticArray | 実機の通信、電流、温度、電圧、エラー |
| `control_mode` | String | モード通知。TRANSIENT_LOCAL |
| `control_heartbeat` | String | 制御権リース用トークン |

モード管理はAcquireControl、ReleaseControl、SetControlModeも保持する。通常の外部クライアントは利用せず、実行サーバが取得・返却する。同一owner名でも生存中のリースへの再取得は拒否する。

## 実機の取得周期

`motor_io`は位置・速度・電流・ハードウェア異常を毎周期取得する（既定50 Hz）。
温度・電圧は初回取得後、1秒ごとに更新し、途中は前回値を使用する。
通常周期の同期読出しは6回から4回になる。

制御レジスタの診断は250 msごとに1項目ずつ、Watchdog・Torque Enable・
Operating Mode・Goal Positionの順に取得する。各項目の更新周期は通常1秒。
読出し失敗時はエラーと前回値を保持し、同じ項目を再試行する。
`diagnostics`は1秒ごとにキャッシュを配信し、配信時に追加通信しない。
これらは目標周期であり、実際の周期は通信時間と処理負荷に依存する。

## サーバ設定

`trajectory_server`ノードのROSパラメータ。既定launchの50 Hz設定に合わせる。

| パラメータ | 既定値 | 意味 |
|---|---|---|
| `config_file` | 必須 | driverと同じ校正・制限YAML |
| `start_tolerance` | 0.10 | 始点と実測の角度差rad |
| `path_tolerance` | 0.15 | 実行中の角度差rad |
| `goal_tolerance` | 0.10 | 終点の角度差rad |
| `goal_time_tolerance` | 5.0 | 到達猶予秒 |
| `state_timeout` | 1.0 | hardware実測の受信鮮度秒 |
| `acceleration_limit` | 2.0 | 補間加速度上限rad/s²、全軸共通 |
| `use_simulator` | false | 実機診断の監視を省略。実機ではtrueにしない |

## Python

`TrajectoryClient`は状態取得・停止・復旧を`ArmClient`から継承し、`execute(Trajectory)`、`cancel()`を提供する。ROS executorを内部スレッドで回す。1プロセスにつき原則1クライアント。executeは同期処理であり、別スレッドからcancelできる。制御権・heartbeatはサーバ所有なのでクライアントは取得しない。

`Trajectory(times, positions)`はROS非依存データ型。`to_dict()` / `from_dict()`でversion=1、units=radのJSON互換形式へ変換する。`scaled(speed)`は時間だけ変更する。`validate(config, acceleration_limit)`はJTCへ送る3次曲線の極値を検査する。

JSONの`metadata`は任意。記録CLIはsource_topic、mappingファイル名、指定したsource_configのSHA-256を付ける。これは来歴情報であり、再生先の校正一致を自動保証するものではない。

## 直接教示の自重補償

`motor_io_node`は`gravity_compensation/enable`（`std_srvs/srv/SetBool`）を提供します。`data: true`でON、`false`で全軸Torque OFFと元の制御モード復元を行います。専用設定を読み込んだ教示ノードでのみ使用できます。デフォルトはOFFです。[設定と操作方法](gravity_compensation.md)を参照してください。

通常followerの動作指令より優先する`f`（アーム解放）・`h`（現在姿勢保持）、追加モード・サービスの仕様は[手動姿勢調整](manual_pose_adjustment.md)を参照してください。

通常followerの`/follower/gripper/closed`（`std_msgs/msg/Bool`）はキーボード開閉入力です。グリッパ校正・起動時Torque ON設定で有効になり、HOLD/TRAJECTORY/MANUAL_FREEで受理します。通常位置指令のグリッパ成分と最後に受理したものを優先します。
