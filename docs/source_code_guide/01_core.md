# 1. コアと軌道数学

## trajectory.py

`Trajectory`は時刻tuple、6関節角度tuple、固定関節名を持つ。JSON変換にはversion=1または2とunits=radを要求する。version 2は各点のグリッパ実測角と二値目標も保持する。`check_shape`は2点以上、先頭0秒、1 ms以上の時刻増加・全長3600秒以下、各点6有限値を確認する。

`velocities()`は隣接点間の傾きを計算する。隣接する傾きの符号が異なるときは速度0、同じときは絶対値が小さい傾きを選ぶ。両端も0。これにより形状を保つ単調な3次Hermite区間を作る。記録のノイズを取り除くフィルタではない。

1区間の時間h、端点q0/q1、接線速度v0/v1に対して、区間内時刻tの位置は次になる。

```text
q(t) = a t³ + b t² + v0 t + q0
a = [2(q0-q1) + h(v0+v1)] / h³
b = [3(q1-q0) - h(2v0+v1)] / h²
```

`validate()`は単調性から端点の位置を検査する。速度は両端と加速度0の内部点、加速度は両端を検査する。この曲線をJTCもpositions+velocitiesから作る。加速度は連続保証をしないが各区間の絶対値を制限する。jerk制約はない。速度は関節設定のvelocity_limitとmax_command_step×50の小さい方を使う。

`scaled(speed)`は時刻をspeedで割る。位置は変更せず、速度は倍率、加速度は倍率の2乗で小さくなる。制限に合わせて自動補正はせず、実行側が検査する。

## 設定・角度変換

`configuration.py`はYAMLをArmConfig/JointConfigへ変換する。deg接尾辞の位置制限をradへ変換し、rad形式との混在、関節名／ID重複、read_onlyとTorque ONの矛盾を拒否する。

`joint_converter.py`は生エンコーダ値とROS関節角の相互変換を行う。zero_position_raw、direction、gear_ratioが座標系を決める。同一関節を教示と再生で同じ座標系にする必要がある。

## bus.pyとtransport

`DynamixelBus`は1アームの接続、モデル検査、同期状態読出し、位置書込み、Torque、Watchdogをまとめる。`transport/base.py`は通信抽象、`dynamixel_sdk.py`は公式SDKの実装、`fake.py`はメモリ上のレジスタ実装。read_onlyアームへの位置書込みは下層でも禁止する。

`control_table.py`はアドレス、データ長、単位、整数変換。`types.py`はJointState/ArmSnapshotなどのROS非依存型。`exceptions.py`は設定・通信・保護違反の例外を定義する。

`gripper.py`の`GripperConfig`は開閉角と任意のGoal Current設定を持ち、角度の正規化を行う。`binary()`は0.4/0.6のヒステリシスで開閉を二値化する。`set_torque(enabled, names=...)`は指定軸だけを切り替え、`configure_gripper()`はTorque OFF・Current Limit確認後にMode 5とGoal Currentを設定する。[手順](../gripper_teaching.md)を参照。
