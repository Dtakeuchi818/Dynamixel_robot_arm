"""教示用端末。Enter=開閉切替、o=開、c=閉、q=終了。"""
import argparse
import select
import sys
import termios
import tty
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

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

    def on_state(message):
        nonlocal closed
        closed = message.data

    subscription = node.create_subscription(Bool, 'gripper/is_closed', on_state, 10)
    settings = termios.tcgetattr(sys.stdin)
    print('Enter=開閉切替 / o=開 / c=閉 / q=終了。終了後も最後の目標を保持します。', flush=True)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.02)
            if select.select([sys.stdin], [], [], .05)[0]:
                key = sys.stdin.read(1)
                if key in ('q', '\x03'):
                    break
                if key in ('o', 'c'):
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
