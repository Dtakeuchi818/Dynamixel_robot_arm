"""URDFの順運動学で予定・指令・実測をRViz Markerにする。"""
import math
import xml.etree.ElementTree as ET
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from visualization_msgs.msg import Marker, MarkerArray


def rotation(axis,angle):
    axis = np.asarray(axis,dtype=float)
    axis /= np.linalg.norm(axis)
    x,y,z = axis
    K = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+math.sin(angle)*K+(1-math.cos(angle))*(K@K)


class Visualizer(Node):
    def __init__(self):
        super().__init__('trajectory_visualizer')
        self.declare_parameter('robot_description','')
        root = ET.fromstring(self.get_parameter('robot_description').value)
        self.chain = []
        parent = 'base_link'
        while parent != 'tool0':
            joint = next(j for j in root.findall('joint') if j.find('parent').get('link') == parent)
            origin = joint.find('origin')
            xyz = [float(x) for x in origin.get('xyz','0 0 0').split()] if origin is not None else [0]*3
            rpy = [float(x) for x in origin.get('rpy','0 0 0').split()] if origin is not None else [0]*3
            axis = joint.find('axis')
            self.chain.append((joint.get('name'),xyz,rpy,
                               [float(x) for x in axis.get('xyz','1 0 0').split()] if axis is not None else None))
            parent = joint.find('child').get('link')
        self.actual = None
        self.command = None
        self.plan = []
        self.path = deque(maxlen=3000)
        self.mode = 'HOLD'
        self.elapsed = 0.
        self.duration = 0.
        self.pub = self.create_publisher(MarkerArray,'trajectory_markers',10)
        self.create_subscription(JointState,'hardware/joint_states',self.on_state,10)
        self.create_subscription(JointState,'applied_joint_command',self.on_command,10)
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointTrajectory,'trajectory_preview',self.on_plan,qos)
        self.create_subscription(JointTrajectoryControllerState,'arm_controller/controller_state',self.on_progress,10)
        self.create_subscription(String,'control_mode',lambda m:setattr(self,'mode',m.data),qos)
        self.create_timer(.1,self.publish)

    def fk(self,positions):
        transform = np.eye(4)
        points = [Point(x=0.,y=0.,z=0.)]
        for name,xyz,rpy,axis in self.chain:
            origin = np.eye(4)
            origin[:3,3] = xyz
            origin[:3,:3] = rotation([0,0,1],rpy[2])@rotation([0,1,0],rpy[1])@rotation([1,0,0],rpy[0])
            transform = transform@origin
            if axis is not None:
                motion = np.eye(4)
                motion[:3,:3] = rotation(axis,positions.get(name,0.))
                transform = transform@motion
            points.append(Point(x=float(transform[0,3]),y=float(transform[1,3]),z=float(transform[2,3])))
        return points

    def on_state(self,msg):
        self.actual = dict(zip(msg.name,msg.position))
        self.path.append(self.fk(self.actual)[-1])

    def on_command(self,msg):
        self.command = dict(zip(msg.name,msg.position))

    def on_progress(self,msg):
        self.elapsed = msg.reference.time_from_start.sec + msg.reference.time_from_start.nanosec*1e-9

    def on_plan(self,msg):
        self.path.clear()
        self.duration = (msg.points[-1].time_from_start.sec + msg.points[-1].time_from_start.nanosec*1e-9) if msg.points else 0.
        self.elapsed = 0.
        self.plan = []
        stride = max(1,math.ceil(len(msg.points)/500))
        indices = sorted(set(range(0,len(msg.points),stride)) | ({len(msg.points)-1} if msg.points else set()))
        for i in indices:
            p = msg.points[i]
            q = dict(zip(msg.joint_names,p.positions))
            self.plan.append(self.fk(q))
            # 実行サーバが設定した速度を用いて3次補間し、予定手先経路を表示。
            if i+1 < len(msg.points):
                nxt = msg.points[i+1]
                h = (nxt.time_from_start.sec-p.time_from_start.sec)+(nxt.time_from_start.nanosec-p.time_from_start.nanosec)*1e-9
                if h <= 0:
                    continue
                for u in (.2,.4,.6,.8):
                    v0 = p.velocities or [0.]*len(p.positions)
                    v1 = nxt.velocities or [0.]*len(p.positions)
                    values = [(2*u**3-3*u**2+1)*a+(u**3-2*u**2+u)*h*va+
                              (-2*u**3+3*u**2)*b+(u**3-u**2)*h*vb
                              for a,b,va,vb in zip(p.positions,nxt.positions,v0,v1)]
                    self.plan.append(self.fk(dict(zip(msg.joint_names,values))))

    def marker(self,index,points,color,width=.008):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'trajectory'
        m.id = index
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.
        m.scale.x = width
        m.color.r,m.color.g,m.color.b,m.color.a = color
        m.points = points
        return m

    def publish(self):
        markers = []
        if self.actual:
            markers.append(self.marker(0,self.fk(self.actual),(0.,1.,0.,1.)))
        if self.command:
            markers.append(self.marker(1,self.fk(self.command),(1.,.5,0.,.8),.012))
        markers.append(self.marker(2,list(self.path),(0.,1.,1.,1.),.004))
        markers.append(self.marker(3,[p[-1] for p in self.plan],(.4,.5,1.,1.),.004))
        # 一つのLINE_LISTにまとめ、プレビュー更新時に古い姿勢を残さない。
        ghost = self.marker(4,[],(.4,.5,1.,.25),.006)
        ghost.type = Marker.LINE_LIST
        for posture in self.plan[::max(1,len(self.plan)//20)]:
            for a,b in zip(posture,posture[1:]):
                ghost.points.extend([a,b])
        markers.append(ghost)
        text = self.marker(5,[],(1.,1.,1.,1.))
        text.type = Marker.TEXT_VIEW_FACING
        text.pose.position.z = .65
        text.scale.z = .035
        error = max((abs(self.actual[n]-self.command[n]) for n in self.actual.keys() & self.command.keys()),default=0.) if self.actual and self.command else 0.
        text.text = f'{self.mode} | {min(self.elapsed,self.duration):.1f}/{self.duration:.1f} s | error {error:.3f} rad'
        markers.append(text)
        self.pub.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = Visualizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
