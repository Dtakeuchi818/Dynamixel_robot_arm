# 4. モデル・起動・RViz

## description

CADから表示メッシュを作る具体的な手順は[CADからRViz表示モデルを作成する](../cad_to_rviz.md)を参照。

`arm.urdf.xacro`はbase_linkから6関節、tool0、gripper_jointのリンクを定義する。形状・慣性には仮値が含まれる。関節名は外部契約のため固定し、表示の座標軸・原点は校正と一致させる。

`arm_ros2_control.xacro`はtopic_based_ros2_control/TopicBasedSystemを使う。7関節のstateとposition command interfaceを定義するが、JTCは6関節だけを制御する。trigger_joint_command_threshold=-1で停止中を含め毎周期出力し、ドライバの指令タイムアウトと衝突しないようにする。

`config/controllers.yaml`はjoint_state_broadcasterとarm_controllerだけを定義する。軌道の終端速度は0を要求する。JTCの位置・速度stateはtopic-based pluginが実測から供給する。既存pluginの初期実測同期修正は維持している。

## launch

- `follower.launch.py`：実機またはsimulator、mode_manager、router、controller_manager、2コントローラspawner、robot_state_publisher、trajectory_server、visualizer、RVizを起動する。
- `teach.launch.py`：必須config_fileでread_onlyのdriverとrobot_state_publisherだけを起動する。namespaceはleaderまたはfollowerを選ぶ。軌道実行系は起動しない。
- `leader.launch.py`：既存リーダー読出し用途。教示時はread_onlyを強制するteach.launch.pyを推奨する。
- `display.launch.py`：状態topicを指定してモデルを表示する。実機制御ノードは起動しない。

follower.launchの引数はconfig_file、use_simulator、simulator_config_file、simulator_speed_scale、use_fake_transport、initial_mode、use_rviz。実行窓口はトルクON設定を実機再生の条件とする。use_fake_transportは通信単体用で軌道追従モデルではない。

## trajectory_visualizer.py

起動時に同じrobot_descriptionを読み、base_link→tool0の直列関節を解析する。URDFのxyz、rpy、axisを使う同次変換で各リンク位置を計算する。

hardware状態、applied_joint_command、trajectory_previewを購読し、現在姿勢、適用指令姿勢、予定手先経路、代表姿勢、実測手先軌跡をMarkerArrayへ変換する。予定点間は入力速度を使うHermite曲線をサンプリングする。テキストはモード、経過／全体時間と適用指令／実測の最大角度差。表示周期10 Hz、実測履歴は最大3000点。予定経路の表示はサンプリング近似で、衝突検査ではない。
