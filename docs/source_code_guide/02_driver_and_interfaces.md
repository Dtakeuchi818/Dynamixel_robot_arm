# 2. 通信・ドライバ・ROS型

## motor_io_node.py

シリアルポートを所有する唯一のノード。config_fileからDynamixelBusを作り、既定50 Hzで状態を読み出す。実測header時刻はノードのROS時計で付ける。位置・速度・電流換算effortをJointStateとして配信する。

`_connect_safely()`はTorque OFF、Watchdog解除、実測読出し、可動域検査、実測角を目標に書込み、Watchdog設定、設定に応じてTorque ONを順に行う。read_onlyならトルクOFFで読出しだけにする。教示launchのrequire_read_only=trueを渡すと、read_onlyでない設定を通信開始前に拒否する。

`_on_command()`は関節位置を受信し、velocity_limit/50とmax_command_stepによる変化量制限を掛ける。未指定関節は最後の目標を保持する。`_update()`は指令が0.25秒途絶した時に実測位置を保持目標にする。`_publish_diagnostics()`は通信例外、Watchdog、トルク状態、各モータの温度・電圧・電流・hardware_errorを公開する。

メインループはSDK通信をシグナルで途中中断しないよう終了要求を記録し、通信後に終了する。destroy_nodeで既定Torque OFF、バス切断を行う。終了時に自重で落ちるアームは支持する。

## joint_command_simulator.py

同じhardware topicを使い、速度上限付きで目標へ近づく模擬関節状態を生成する。実機driverと同時起動しない。初期姿勢は設定可動域に制限する。物理エンジンではない。

## interfaces

`ArmStatus.msg`はモード・所有者・ready・faulted・説明文を持つ。AcquireControlはowner、mode、timeout_secからトークンを返す。ReleaseControl/SetControlModeはトークンを要求する。Stopは理由、Recoverは要求者を受ける。公開名とパラメータは[インターフェース](../interfaces.md)を参照。

readyはモード管理上の状態であり、モータがトルクONで実行可能なことを単独で保証しない。実行サーバはhardware状態・診断を別に確認する。
