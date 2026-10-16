# ROSインターフェース

以下はフォロワーを `/follower` 名前空間で起動した場合の名前です。

## 状態

| 名前 | 型 | 内容 |
|---|---|---|
| `/follower/hardware/joint_states` | `sensor_msgs/JointState` | ドライバの実機状態、または簡易シミュレータの模擬現在値 |
| `/follower/joint_states` | `sensor_msgs/JointState` | ros2_controlが公開する標準状態 |
| `/follower/applied_joint_command` | `sensor_msgs/JointState` | 制限適用後に実機または簡易シミュレータへ適用した目標値 |
| `/follower/arm_status` | `dynamixel_arm_interfaces/ArmStatus` | モード、所有者、故障状態 |
| `/follower/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 通信、温度、電圧、エラー |
| `/leader/joint_states` | `sensor_msgs/JointState` | Torque OFFリーダーの実角度 |

簡易シミュレータ使用時は、次の可視化topicも使用します。

| 名前 | 型 | 内容 |
|---|---|---|
| `/follower/simulator/markers` | `visualization_msgs/MarkerArray` | 手先位置・軌跡、速度指令矢印、関節指令値 |

`/follower/diagnostics`は実機ドライバだけが発行します。簡易シミュレータはモータ温度・電圧・電流を生成しません。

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

## 簡易シミュレータ

`follower.launch.py use_simulator:=true`では、`motor_io_node`の代わりに`joint_command_simulator`が同じhardware topicへ接続します。`use_fake_transport`と異なり、位置指令へ速度制限付きで現在値を追従させます。詳しい起動方法は[`simulation.md`](simulation.md)を参照してください。
