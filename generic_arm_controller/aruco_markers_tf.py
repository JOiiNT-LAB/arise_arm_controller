"""
One TF frame per ArUco marker, for a cell with several markers (a station per device, the panel).

aruco_ros `marker_publisher` detects every marker in the image but publishes them only as a
MarkerArray. This node turns each detection whose id is in `marker_ids` into the TF
camera_optical_frame -> aruco_marker_<id>, stamped with the image time, as aruco_single does
for its one marker. Ids not in the list are ignored (a misread would become a frame).
`primary_id` is also published as plain `aruco_marker`, so sequences and chat commands saved
against the single marker keep working.

The marker lock (marker_lock.py) reads these frames like `aruco_marker`.
"""

import rclpy
from aruco_msgs.msg import MarkerArray
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from generic_arm_controller.marker_lock import MARKER_FRAME


def parse_ids(text):
    """'26, 31,32' -> [26, 31, 32]."""
    return [int(t) for t in str(text).replace(',', ' ').split()]


class ArucoMarkersTf(Node):

    def __init__(self):
        super().__init__('aruco_markers_tf')
        self.declare_parameter('marker_ids', '')
        self.declare_parameter('primary_id', -1)
        self.declare_parameter('markers_topic', '/aruco_markers/markers')
        self.ids = set(parse_ids(self.get_parameter('marker_ids').value))
        self.primary = int(self.get_parameter('primary_id').value)
        topic = self.get_parameter('markers_topic').value
        self.tf = TransformBroadcaster(self)
        self.create_subscription(MarkerArray, topic, self._on_markers, 10)
        self.get_logger().info(
            f"{topic} -> TF {', '.join(f'{MARKER_FRAME}_{i}' for i in sorted(self.ids))}"
            + (f" (+ {MARKER_FRAME} = {self.primary})" if self.primary in self.ids else ''))

    def _on_markers(self, msg):
        out = []
        for m in msg.markers:
            if m.id not in self.ids:
                continue
            names = [f'{MARKER_FRAME}_{m.id}'] + ([MARKER_FRAME] if m.id == self.primary else [])
            for name in names:
                t = TransformStamped()
                t.header = m.header
                t.child_frame_id = name
                p, q = m.pose.pose.position, m.pose.pose.orientation
                t.transform.translation.x, t.transform.translation.y = p.x, p.y
                t.transform.translation.z = p.z
                t.transform.rotation = q
                out.append(t)
        if out:
            self.tf.sendTransform(out)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoMarkersTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
