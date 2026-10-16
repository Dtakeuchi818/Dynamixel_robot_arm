"""簡易シミュレータの手先位置、軌跡、指令値をRViz Markerとして発行する。"""

from __future__ import annotations

import math
from time import monotonic

import rclpy
from geometry_msgs.msg import Point, TwistStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


class SimulationVisualizer(Node):
    """TFと入力指令から、実機なし動作確認用の補助表示を生成する。"""

    def __init__(self) -> None:
        super().__init__("simulation_visualizer")
        self.declare_parameter("target_topic", "/follower/applied_joint_command")
        self.declare_parameter("twist_topic", "/servo_node/delta_twist_cmds")
        self.declare_parameter("marker_topic", "/follower/simulator/markers")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("tool_frame", "tool0")
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("command_timeout_sec", 0.25)
        self.declare_parameter("linear_arrow_scale", 2.0)
        self.declare_parameter("angular_arrow_scale", 0.25)
        self.declare_parameter("path_min_distance", 0.003)
        self.declare_parameter("path_max_points", 500)
        self.declare_parameter("text_x", -0.35)
        self.declare_parameter("text_y", 0.30)
        self.declare_parameter("text_z", 0.55)

        publish_rate = float(self.get_parameter("publish_rate_hz").value)
        if publish_rate <= 0.0:
            raise RuntimeError("publish_rate_hzは正値にしてください")
        if int(self.get_parameter("path_max_points").value) <= 1:
            raise RuntimeError("path_max_pointsは2以上にしてください")

        self._base_frame = str(self.get_parameter("base_frame").value)
        self._tool_frame = str(self.get_parameter("tool_frame").value)
        self._target_positions: dict[str, float] = {}
        self._latest_twist: TwistStamped | None = None
        self._last_twist_time = 0.0
        self._path: list[Point] = []
        self._missing_tf_reported: set[tuple[str, str]] = set()

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._marker_pub = self.create_publisher(
            MarkerArray, str(self.get_parameter("marker_topic").value), 10
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter("target_topic").value),
            self._on_target,
            10,
        )
        self.create_subscription(
            TwistStamped,
            str(self.get_parameter("twist_topic").value),
            self._on_twist,
            10,
        )
        self.create_timer(1.0 / publish_rate, self._publish_markers)

    def _on_target(self, message: JointState) -> None:
        """制限適用後の関節目標を、画面上の数値表示用に保存する。"""

        for name, position in zip(message.name, message.position, strict=False):
            if math.isfinite(float(position)):
                self._target_positions[name] = float(position)

    def _on_twist(self, message: TwistStamped) -> None:
        """最新のCartesian速度指令を矢印表示用に保存する。"""

        self._latest_twist = message
        self._last_twist_time = monotonic()

    def _new_marker(self, namespace: str, marker_id: int, marker_type: int) -> Marker:
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = self._base_frame
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _lookup_tool_point(self, reference_frame: str) -> Point | None:
        transform_key = (reference_frame, self._tool_frame)
        try:
            transform = self._tf_buffer.lookup_transform(
                reference_frame, self._tool_frame, Time()
            )
        except TransformException:
            if transform_key not in self._missing_tf_reported:
                self.get_logger().info(
                    f"{reference_frame}から{self._tool_frame}へのTFを待っています"
                )
                self._missing_tf_reported.add(transform_key)
            return None
        self._missing_tf_reported.discard(transform_key)
        translation = transform.transform.translation
        return Point(x=translation.x, y=translation.y, z=translation.z)

    def _tool_marker(self, tool_point: Point) -> Marker:
        marker = self._new_marker("current_tool", 0, Marker.SPHERE)
        marker.pose.position = tool_point
        marker.scale.x = marker.scale.y = marker.scale.z = 0.035
        marker.color.r = 0.10
        marker.color.g = 1.00
        marker.color.b = 0.25
        marker.color.a = 0.95
        return marker

    def _path_marker(self, tool_point: Point) -> Marker:
        minimum_distance = float(self.get_parameter("path_min_distance").value)
        if not self._path or self._distance(self._path[-1], tool_point) >= minimum_distance:
            self._path.append(Point(x=tool_point.x, y=tool_point.y, z=tool_point.z))
            maximum = int(self.get_parameter("path_max_points").value)
            if len(self._path) > maximum:
                self._path = self._path[-maximum:]

        marker = self._new_marker("tool_path", 0, Marker.LINE_STRIP)
        marker.scale.x = 0.008
        marker.color.r = 0.10
        marker.color.g = 0.55
        marker.color.b = 1.00
        marker.color.a = 0.85
        marker.points = list(self._path)
        return marker

    @staticmethod
    def _distance(first: Point, second: Point) -> float:
        return math.sqrt(
            (first.x - second.x) ** 2
            + (first.y - second.y) ** 2
            + (first.z - second.z) ** 2
        )

    def _target_text_marker(self) -> Marker:
        marker = self._new_marker("command_values", 0, Marker.TEXT_VIEW_FACING)
        marker.pose.position.x = float(self.get_parameter("text_x").value)
        marker.pose.position.y = float(self.get_parameter("text_y").value)
        marker.pose.position.z = float(self.get_parameter("text_z").value)
        marker.scale.z = 0.026
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 0.95

        if not self._target_positions:
            marker.text = "Joint command: waiting"
            return marker
        preferred_order = [f"joint_{index}" for index in range(1, 7)] + ["gripper_joint"]
        remaining = sorted(set(self._target_positions) - set(preferred_order))
        lines = ["Joint command  [rad / deg]"]
        for name in preferred_order + remaining:
            if name not in self._target_positions:
                continue
            radians = self._target_positions[name]
            lines.append(f"{name}: {radians:+.3f} / {math.degrees(radians):+.1f}")
        marker.text = "\n".join(lines)
        return marker

    def _arrow_marker(
        self,
        namespace: str,
        marker_id: int,
        origin: Point,
        vector: tuple[float, float, float],
        length_scale: float,
        color: tuple[float, float, float],
    ) -> Marker:
        marker = self._new_marker(namespace, marker_id, Marker.ARROW)
        marker.scale.x = 0.010
        marker.scale.y = 0.022
        marker.scale.z = 0.035
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 0.95
        marker.points = [
            Point(x=origin.x, y=origin.y, z=origin.z),
            Point(
                x=origin.x + vector[0] * length_scale,
                y=origin.y + vector[1] * length_scale,
                z=origin.z + vector[2] * length_scale,
            ),
        ]
        return marker

    def _delete_marker(self, namespace: str, marker_id: int) -> Marker:
        marker = self._new_marker(namespace, marker_id, Marker.ARROW)
        marker.action = Marker.DELETE
        return marker

    def _command_markers(self) -> list[Marker]:
        timeout = float(self.get_parameter("command_timeout_sec").value)
        if self._latest_twist is None or monotonic() - self._last_twist_time > timeout:
            return [
                self._delete_marker("linear_command", 0),
                self._delete_marker("angular_command", 0),
            ]

        frame = self._latest_twist.header.frame_id or self._base_frame
        origin = self._lookup_tool_point(frame)
        if origin is None:
            return []
        twist = self._latest_twist.twist
        linear = (twist.linear.x, twist.linear.y, twist.linear.z)
        angular = (twist.angular.x, twist.angular.y, twist.angular.z)
        markers: list[Marker] = []
        for namespace, vector, scale, color in (
            (
                "linear_command",
                linear,
                float(self.get_parameter("linear_arrow_scale").value),
                (1.0, 0.15, 0.10),
            ),
            (
                "angular_command",
                angular,
                float(self.get_parameter("angular_arrow_scale").value),
                (0.85, 0.20, 1.00),
            ),
        ):
            if math.sqrt(sum(component * component for component in vector)) > 1e-6:
                marker = self._arrow_marker(namespace, 0, origin, vector, scale, color)
                marker.header.frame_id = frame
                markers.append(marker)
            else:
                markers.append(self._delete_marker(namespace, 0))
        return markers

    def _publish_markers(self) -> None:
        tool_point = self._lookup_tool_point(self._base_frame)
        markers = [self._target_text_marker(), *self._command_markers()]
        if tool_point is not None:
            markers.extend([self._tool_marker(tool_point), self._path_marker(tool_point)])
        self._marker_pub.publish(MarkerArray(markers=markers))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SimulationVisualizer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
