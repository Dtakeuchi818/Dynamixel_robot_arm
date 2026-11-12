"""教示用端末。Enter=開閉切替、o=開、c=閉、f=アーム解放、h=現在姿勢保持、q=終了。"""
import argparse
import select
import sys
import termios
import tty
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='/follower')
    args = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error('対話端末で起動してください')
    rclpy.init()
    node = Node('gripper_keyboard', namespace=args.namespace)
    pub = node.create_publisher(Bool, 'gripper/closed', 10)
    closed = None
    hold_client = node.create_client(SetBool, "manual_hold")
    pending = None

    def on_state(message):
        nonlocal closed
        closed = message.data

    subscription = node.create_subscription(Bool, 'gripper/is_closed', on_state, 10)
    mode_subscription = node.create_subscription(
        String, 'control_mode', lambda message: print(f'状態: {message.data}', flush=True),
        rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
    settings = termios.tcgetattr(sys.stdin)
    print('Enter=開閉切替 / o=開 / c=閉 / f=アーム解放 / h=現在姿勢保持 / q=終了。終了時はトルク状態を維持します。', flush=True)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.02)
            if pending is not None and pending.done():
                try:
                    result = pending.result()
                    print(('成功: ' if result.success else '拒否・失敗: ') + result.message, flush=True)
                except Exception as exc:
                    print(f'サービス応答エラー: {exc}', flush=True)
                pending = None
            if select.select([sys.stdin], [], [], .05)[0]:
                key = sys.stdin.read(1)
                if key in ('q', '\x03'):
                    break
                if key in ('f', 'h'):
                    if pending is not None:
                        print('トルク切替の応答待ちです。', flush=True)
                    elif not hold_client.service_is_ready():
                        print('followerのmanual_holdサービスが利用できません。', flush=True)
                    else:
                        pending = hold_client.call_async(SetBool.Request(data=key == 'h'))
                        print('切替要求を送信しました。応答を待ってください。', flush=True)
                elif key in ('o', 'c'):
                    pub.publish(Bool(data=key == 'c'))
                elif key in ('\r', '\n'):
                    if closed is None:
                        print('グリッパの状態受信待ちです。', flush=True)
                    else:
                        pub.publish(Bool(data=not closed))
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.try_shutdown()
