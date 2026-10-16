# 設計

## 依存方向

```text
LeRobot/VLA（別ディレクトリ）
        │  ArmClient / ROS topics
        ▼
dynamixel_arm_api ───────────────┐
                                 ▼
MoveIt ─ ros2_control ─┐
leader_mapper ─────────┼─→ command_router ─┬─→ motor_io ─→ Dynamixel
replay / calibration ──┘          ▲         └─→ joint simulator
                                  │                    │
                            mode_manager               ▼
                                                joint states ─→ TF / RViz2
```

`dynamixel_arm_core` はROSに依存しません。実機使用時は`dynamixel_arm_driver`の`motor_io_node`だけがシリアルポートを所有し、ほかの機能はトピック経由で状態を読み、指令を送ります。実機なし確認では、同じhardware topicを`joint_command_simulator`へ差し替えます。このため通信方式、入力装置、学習器を個別に交換できます。

## 制御モード

`mode_manager` は `HOLD`、`LEADER_FOLLOWER`、`MOVEIT_SERVO`、`MOVEIT_PLAN`、`LEROBOT`、`REPLAY`、`CALIBRATION`、`FAULT` を管理します。`command_router` は現在モードに対応する1入力だけを実機へ転送します。

外部クライアントは制御権を取得し、トークンを定期送信します。プロセス停止などで生存通知が途切れると、モードは `HOLD` へ戻ります。ハードウェアドライバにも指令タイムアウトがあり、その時点の実角度を新しい保持目標にします。

## 直接教示

リーダーは `read_only: true` により位置指令を受け付けず、接続時にもTorque OFFを強制します。フォロワーへの対応はYAMLで方向、倍率、固定オフセットを定義します。デッドマンを押した瞬間に姿勢差をクラッチオフセットとして取り込み、追従開始時の跳躍を抑えます。

収録時は、LeRobot側で次を同一タイムラインに保存する想定です。

- リーダー関節状態（操作者の指示）
- フォロワー関節状態（実際の観測）
- フォロワーへ適用された指令
- 複数カメラ画像
- タスク文、成功判定、エピソード情報

## 拡張点

- 新しい入力装置: `commands/*` の新規入力とモードを追加
- 新しいモータ通信: `Transport` を実装し、`DynamixelBus`へ注入
- 力覚・電流制御: 独立コントローラとして追加し、モード管理へ登録
- シミュレータ: `joint_command_simulator`で結合確認し、物理挙動が必要ならGazebo等へ交換
- 記録・再生: 観測と適用済み指令をrosbag2または専用形式へ保存

関節名は `joint_1`～`joint_6`、`gripper_joint` を安定した外部契約とし、表示上の名前変更はアダプタ側で行います。
