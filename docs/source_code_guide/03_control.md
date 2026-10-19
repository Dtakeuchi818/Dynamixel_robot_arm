# 3. 軌道実行とインターロック

## trajectory_server.py

`goal()`で単一実行ロックを取得し、`unpack()`で外部ROS型をTrajectoryへ変換・検査する。外部の速度・加速度・effortは拒否し、補間接線速度はサーバで生成する。制約と異なる許容誤差を外部要求で緩めることもできない。

`execute()`はArmClientを通じて状態を確認・制御権を取得し、先頭姿勢を実測と比較する。JTC actionへ送った後で出力許可を開く。ReentrantCallbackGroupとMultiThreadedExecutorにより、同期処理を待つ間もaction応答・診断・cancel・heartbeatを処理する。ArmClientの状態・リース用executorは別スレッドで動く。

`check_health()`はTRAJECTORYモード、期待する所有者、実測鮮度を確認する。実機時は診断の鮮度とERROR、トルク状態、hardware_errorも確認する。シミュレータ時だけ診断確認を省く。

キャンセルではJTCへcancelを送り外部actionをCANCELEDにする。異常では応答待ちの前に出力許可を閉じ、JTCのcancelとstopを要求しABORTEDを返す。finallyで出力許可を閉じ、制御権を返却し、ロックを解放する。成功ではJTC結果に加えて実測終点を再確認する。

## mode_manager.py

モードはDISABLED、HOLD、TRAJECTORY、FAULTだけ。所有権は期限付きトークンで表す。生存リースがある場合は同じowner名からも再取得を拒否する。heartbeatは0.2秒周期、既定リースは1秒。期限切れはHOLD、stopはFAULT、recoverはHOLDへ遷移する。

## command_router.py

唯一の指令入力はcommands/ros2_control。TRAJECTORYモードかつtrajectory_enableが0.3秒以内に有効化されている場合だけ指令を通す。グリッパは除外する。

HOLD/FAULT/DISABLEDへの遷移時は最後に受信した実測位置を保持指令として送る。許可heartbeatが途絶したTRAJECTORY状態でも保持指令へ置き換える。ドライバ・通信そのものが停止していれば保持指令は届かない。

内部topicへの送信者認証はなく、ROSドメインに信頼できるプログラムだけを接続する運用を前提とする。
