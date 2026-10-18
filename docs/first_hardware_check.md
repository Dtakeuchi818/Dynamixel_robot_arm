# 最小設定で実機を確認する

最初はURDF、慣性、MoveIt、リーダー・フォロワー対応表を変更せず、**1モータの読出し→動作計画の確認→微小動作**を試せます。追加した`check_motor`はROSノードを起動せず、既存の通信ライブラリから指定したIDへ直接接続します。実機動作は未検証です。

## 1. 準備とビルド

1台のアームとUSB通信変換器、モータ用電源を接続します。TTL／RS-485と電源仕様を実機に合わせてください。全軸を支持し、電源をすぐ遮断できる状態にします。このテストは選択した1軸だけを通電するため、他の軸を保持しません。最初は支持しやすい軸や、機構から切り離したモータで試してください。

`follower.launch.py`、`leader.launch.py`、Dynamixel Wizardなど、同じシリアルポートを使うプログラムを終了します。バス内のIDは重複させないでください。重複IDがあると1軸だけの操作を保証できません。

以下はリポジトリのルートで実行します。ROS 2 JazzyとSDK等の導入はREADMEの環境構築手順を済ませてください。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select dynamixel_arm_core dynamixel_arm_tools
source install/setup.bash
mkdir -p runtime_config
cp src/dynamixel_arm_bringup/config/motor_check.example.yaml runtime_config/motor_check.yaml
```

この確認には`topic_based_ros2_control`、MoveIt、URDFのビルドは不要です。`runtime_config/motor_check.yaml`は実機ごとの設定として保管し、ソース内のexampleは残してください。

## 2. 通信条件とIDだけを合わせる

`runtime_config/motor_check.yaml`でまず以下を実機に合わせます。

| 設定 | 最初に設定する値 |
|---|---|
| `bus.port` | 使用する変換器のデバイス名。例：`/dev/ttyUSB0` |
| `bus.baudrate` | モータに設定されている通信速度。例：`3000000`。このコマンドから速度は変更しない |
| `joints[0].id` | 試すモータのID |
| `joints[0].name` | この試験では`joint_1`のままでよい。`--joint`と一致させる |

IDが不明なら先に走査します。これはTorqueを変更しません。

```bash
ros2 run dynamixel_arm_tools scan_bus \
  --port /dev/ttyUSB0 --baudrate 3000000 --min-id 1 --max-id 7
```

次は状態を1回読むだけです。**Torque、Goal Position、EEPROMを含め一切書き込みません。** すでにTorque ONならそのままなので、事前に支持した状態でOFFにしてください。

```bash
ros2 run dynamixel_arm_tools check_motor \
  --config "$PWD/runtime_config/motor_check.yaml" --joint joint_1
```

表示例：

```text
joint_1: ID=1 model_number=1020
position_raw=2048 position_rad=0.000000 torque=0 operating_mode=3 drive_mode=0 hardware_error=0 bus_watchdog=0
```

`position_raw`が読み取れれば通信確認は成功です。この段階の`position_rad`は仮の原点に基づくので、正しい実機角とは限りません。対応モデルはXM430-W350/W210、XM540-W150/W270です。それ以外はこのツールでは停止します。

## 3. 試験用の原点と狭い可動域を設定する

アームを支持して、少し動かしても干渉しない姿勢に置きます。読出した値と実機に合わせ、同じYAMLの以下を設定します。

| 設定 | 設定方法 |
|---|---|
| `expected_model_number` | 走査・読出しで得たモデル番号。ラベルの型式と対応することも確認 |
| `model` | 実際の型式名。これは表示用で、照合は上の番号を使用 |
| `zero_position_raw` | この試験姿勢で読んだ`position_raw`。例：実測が2300なら`2300` |
| `direction` | 試験開始時は`1`。正の微小動作の向きを確認した後、設計の関節正方向へ合わせる |
| `gear_ratio` | 外部減速なしなら`1.0`。外部減速ありならモータ回転数／関節回転数 |
| `lower_limit` / `upper_limit` | この試験原点から干渉せず動ける狭い範囲、rad。例：`-0.10` / `0.10`。範囲を実機で確保できる場合だけ使用 |
| `velocity_limit` | 初回は`0.05` rad/s以下。小さすぎてモータの速度分解能未満になるとツールが拒否 |

この原点は試運転用です。後でURDFの設計上の0 radに合わせて校正し直します。`zero_position_raw`の変更はソフトウェア変換だけであり、モータのHoming Offsetレジスタは変更しません。

`read_only: false`、`torque_on_activate: false`はexampleのまま使います。`check_motor`は明示的な`--execute`だけで選択軸をTorque ONにし、他のlaunchの自動有効化設定には従いません。

## 4. モータ側の事前条件を確認する

動作前に、支持した状態でDynamixel Wizard等を使い、選択モータを以下に設定してからWizardを終了します。ツールはこれらのEEPROM設定を自動変更しません。

- Torque Enable = `0`
- Operating Mode = `3`（Position Control Mode）
- Drive Mode = `0`（通常回転、速度ベースProfile、目標更新による自動Torque ONなし）
- Homing Offset = `0`
- Hardware Error Status = `0`、Bus Watchdog = `0`
- Min/Max Position Limit内に現在位置と微小移動先があり、単回転0～4095 count内にあること

電流・PWM等の上限は型式・負荷に合わせてモータ側で設定してください。微小角度や低速度だけで力が小さくなるとは限りません。設定を満たさない場合、エラーを無視して先へ進めず、表示された条件を修正します。多回転モード・非ゼロHoming Offsetでの試験はこのツールの対象外です。

根拠となるレジスタの単位・動作は[ROBOTIS公式Control Table](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/)を参照してください。各型式のマニュアルも確認してください。

## 5. 計画だけを確認し、その後1回動かす

まず現在位置から+0.02 rad（約1.15度）の移動先を計算します。**このコマンドは書込みません。** 可動域やモータ側設定も検査します。

```bash
ros2 run dynamixel_arm_tools check_motor \
  --config "$PWD/runtime_config/motor_check.yaml" --joint joint_1 --delta 0.02
```

目標の値と向きが妥当なら、同じコマンドに`--execute`を追加します。最初の動作は毎回、支持と電源遮断手段を確保した状態で行ってください。

```bash
ros2 run dynamixel_arm_tools check_motor \
  --config "$PWD/runtime_config/motor_check.yaml" --joint joint_1 --delta 0.02 --execute
```

指定した1軸に現在位置を目標として書き込んでからTorque ONにし、微小移動します。`--delta`はその実行時の現在位置からの相対角なので、繰り返すと同じ方向へ加算されます。原点へ自動復帰しません。逆方向を試す場合は`--delta=-0.02`を指定します。

ツールは変位を最大0.05 rad、速度をYAML上限以下かつ約0.05 rad/s以下に制限します。モータ内部のProfile VelocityとProfile Accelerationを一時設定し、500 msのBus Watchdogを有効にします。到達判定は目標から2 count以内、待機上限は10秒です。現在位置と目標はYAMLおよびモータ内部の位置制限で検査し、範囲外を自動で丸めずに拒否します。

正常終了、`Ctrl+C`、通信エラー時には選択軸のTorque OFFを試みます。確認できればWatchdogを解除し、元のProfile設定を復元します。**終了後は保持しないので、アームを支え続けてください。** Goal Positionには試験の目標が残ります。電源断や強制終了時の復元は保証できず、通信断ではソフトウェアからTorque OFFできないことがあります。Bus Watchdogも物理電源遮断の代わりにはなりません。

このコマンドは1軸確認専用で、CommandRouter、制御権管理、URDF衝突判定は経由しません。既存の実機ノードと同時使用しないでください。`bus_watchdog_ms`や`max_command_step`による通常ドライバの制限の代わりに、上記の専用制限を使います。

## 6. 成功後に進めること

- 通信成功：ID・型式・現在位置が読み取れる。
- 1軸動作成功：小さく動き、実測位置の到達が表示され、Torque OFFになる。
- 他軸確認：YAMLの対象ID・型式・原点・可動域を各軸に合わせ、1軸ずつ同じ確認をする。
- アーム運転：校正結果を通常の`follower.yaml`へ反映し、URDFの軸・寸法・制限を合わせてから、READMEのMoveIt Servoやキーボード操作へ進む。

この試験で確認できるのは通信と選択軸の小さな位置動作です。全軸の保持、衝突回避、手先の移動精度の確認には、通常のアーム設定とURDFが必要です。
