# ROSインターフェース

以下はフォロワーを `/follower` 名前空間で起動した場合の名前です。

## 状態

| 名前 | 型 | 内容 |
|---|---|---|
| `/follower/hardware/joint_states` | `sensor_msgs/JointState` | ドライバが取得した生の実機状態 |
| `/follower/joint_states` | `sensor_msgs/JointState` | ros2_controlが公開する標準状態 |
| `/follower/applied_joint_command` | `sensor_msgs/JointState` | 制限適用後に実機へ書いた目標値 |
| `/follower/arm_status` | `dynamixel_arm_interfaces/ArmStatus` | モード、所有者、故障状態 |
| `/follower/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 通信、温度、電圧、エラー |
| `/leader/joint_states` | `sensor_msgs/JointState` | Torque OFFリーダーの実角度 |

## 指令入力

| トピック | 許可モード |
|---|---|
| `/follower/commands/leader` | `LEADER_FOLLOWER` |
| `/follower/commands/lerobot` | `LEROBOT` |
| `/follower/commands/replay` | `REPLAY` |
| `/follower/commands/ros2_control` | `MOVEIT_SERVO`, `MOVEIT_PLAN` |
| `/follower/commands/calibration` | `CALIBRATION` |

すべて位置単位radの `sensor_msgs/JointState` です。部分関節指令では未指定軸を最後の目標値に保持します。

## 制御サービス

- `/follower/acquire_control`: 所有者、モード、リース時間を指定してトークンを取得
- `/follower/release_control`: トークンを返却してHOLDへ移行
- `/follower/set_control_mode`: 所有中のモードを切替
- `/follower/stop`: 所有権に関係なくFAULTへ移行するソフトウェア停止
- `/follower/recover`: 原因除去後にFAULTからHOLDへ復帰

`/follower/control_heartbeat` へトークンを送る間だけリースが維持されます。`ArmClient` はこの処理を内部で行います。

`stop` は指令経路を止めるための機能で、物理非常停止やモータ電源遮断の代替ではありません。
