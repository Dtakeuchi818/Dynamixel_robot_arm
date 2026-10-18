"""Isolated simulator-only keyboard/Servo integration check. Never starts motor_io."""

import os
import pty
import signal
import subprocess
import time
from collections import Counter

import rclpy
from control_msgs.msg import JointJog
from moveit_msgs.msg import ServoStatus, PlanningScene
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

if not os.environ.get('ROS_DOMAIN_ID') or os.environ['ROS_DOMAIN_ID'] == '0':
    raise RuntimeError('Set a separate, unused ROS_DOMAIN_ID before running this simulator test.')

processes = []
files = []
def start(args, name, stdin=None):
    log = open('/tmp/chain_' + name + '.log', 'w')
    files.append(log)
    proc = subprocess.Popen(args, stdin=stdin, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(proc)
    return proc

with open('/tmp/chain_pose.yaml', 'w') as stream:
    stream.write('/**:\n  ros__parameters:\n    initial_positions: [0.0767, 0.2516, 1.33, -0.1089, 1.5417, 0.0291, 0.046]\n')
rclpy.init()
node = rclpy.create_node('keyboard_chain_observer')
scene_pub = node.create_publisher(PlanningScene, '/planning_scene', 10)
sim_pub = node.create_publisher(JointState, '/follower/hardware/joint_commands', 10)
state = {}
jogs, trajectories, statuses = [], [], []
subscriptions = [
    node.create_subscription(JointState, '/follower/hardware/joint_states', lambda m: state.update(zip(m.name, m.position)), 10),
    node.create_subscription(JointJog, '/servo_node/delta_joint_cmds', jogs.append, 100),
    node.create_subscription(JointTrajectory, '/follower/arm_controller/joint_trajectory', trajectories.append, 100),
    node.create_subscription(ServoStatus, '/servo_node/status', lambda m: statuses.append((m.code, m.message)), 100),
]
def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)

master, slave = pty.openpty()
try:
    start(['ros2', 'launch', 'dynamixel_arm_bringup', 'keyboard_simulator.launch.py',
           'use_rviz:=false', 'start_keyboard:=false', 'auto_start_servo:=false',
           'config_file:=runtime_configs/follower.yaml', 'simulator_config_file:=/tmp/chain_pose.yaml'], 'launch')
    spin(10)
    assert len(state) == 7, state
    scene = PlanningScene()
    scene.is_diff = True
    scene.robot_state.is_diff = True
    scene_pub.publish(scene)
    nudge = JointState()
    # Simulator-only state change works around Servo's static-scene startup wait.
    nudge.name = ['joint_1']
    nudge.position = [state['joint_1'] + 0.002]
    sim_pub.publish(nudge)
    spin(2)
    start(['ros2', 'run', 'dynamixel_arm_teleop', 'keyboard_servo'], 'keyboard', slave)
    spin(2)
    os.write(master, b'm')
    spin(1)
    os.write(master, b'2')
    spin(0.5)
    for key in (b'+', b'-'):
        before = dict(state)
        jogs.clear(); trajectories.clear(); statuses.clear()
        for _ in range(10):
            os.write(master, key)
            spin(0.05)
        os.write(master, b' ')
        spin(0.7)
        delta = {name: round(state[name] - before[name], 6) for name in state}
        print('KEY', key, 'DELTA', delta, 'JOGS', Counter((tuple(m.joint_names), tuple(m.velocities)) for m in jogs),
              'TRAJECTORIES', len(trajectories), 'STATUS', Counter(statuses), flush=True)
        direction = 1.0 if key == b'+' else -1.0
        assert direction * delta['joint_2'] > 0.01, ('Wrong or absent joint_2 motion', delta)
        assert all(abs(value) < 0.001 for name, value in delta.items() if name != 'joint_2'), delta
        assert trajectories, 'No Servo output'
        assert all(code == 0 for code, _ in statuses), Counter(statuses)
    print('PASS: keyboard -> Servo -> controller -> simulated joints, both signs; other axes held.', flush=True)
finally:
    for proc in reversed(processes):
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
    for proc in processes:
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=3)
    os.close(master); os.close(slave)
    node.destroy_node(); rclpy.shutdown()
    for log in files:
        log.close()
