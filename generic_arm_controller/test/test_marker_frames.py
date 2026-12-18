"""Which frames go through the marker lock, and the marker_ids list of aruco_markers_tf."""

import pytest

from generic_arm_controller.aruco_markers_tf import parse_ids
from generic_arm_controller.marker_lock import is_marker_frame, MarkerLocker
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.clock import Clock


@pytest.mark.parametrize('frame, expected', [
    ('aruco_marker', True),
    ('aruco_marker_31', True),
    ('aruco_marker_', False),
    ('aruco_marker_31_locked_teach', False),
    ('object_red_cube', True),
    ('object_', False),
    ('object_Red Cube', False),
    ('object_red_cube_locked_run', False),
    ('fr3_hand', False),
    ('fr3_link0', False),
    ('', False),
])
def test_is_marker_frame(frame, expected):
    assert is_marker_frame(frame) is expected


def test_parse_ids():
    assert parse_ids('26, 31,32 33') == [26, 31, 32, 33]
    assert parse_ids('') == []


class FakeTf:
    """The camera 0.5 m above the base, looking down, moved along x with time."""

    def lookup_transform(self, target, source, when, timeout=None):
        ts = TransformStamped()
        ts.header.frame_id, ts.child_frame_id = target, source
        ts.transform.translation.x = when.nanoseconds / 1e9
        ts.transform.translation.z = 0.5
        ts.transform.rotation.x, ts.transform.rotation.w = 1.0, 0.0
        return ts


class FakeNode:
    def get_clock(self):
        return Clock()


def locker(locate_object):
    return MarkerLocker(FakeNode(), FakeTf(), 'base', 'optical', 0.2, 0.5, 5,
                        locate_object=locate_object)


def test_object_lock():
    asked = []

    def locate(name):
        asked.append(name)
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp.sec = 'optical', 2
        pose.pose.position.y, pose.pose.position.z = 0.1, 0.4
        pose.pose.orientation.x, pose.pose.orientation.w = 1.0, 0.0
        return pose, ''
    lock = locker(locate)
    ts, _, new = lock.get_or_acquire('object_red_cube')
    t = ts.transform.translation
    # where the camera was when the image was taken (stamp 2 s), not where it is now
    assert (t.x, t.y, t.z) == pytest.approx((2.0, -0.1, 0.1))
    assert abs(ts.transform.rotation.w) == pytest.approx(1)
    assert new and ts.header.frame_id == 'base'
    assert lock.get_or_acquire('object_red_cube')[2] is False
    assert asked == ['red cube']


def test_object_not_found_keeps_the_previous_lock():
    answers = [(PoseStamped(), ''), (None, 'not in the image')]
    lock = locker(lambda name: answers.pop(0))
    lock.acquire('object_red_cube')
    assert lock.acquire('object_red_cube') == (None, 'not in the image')
    assert lock.is_locked('object_red_cube')
    assert locker(None).acquire('object_red_cube')[0] is None
