"""Which frames go through the marker lock, and the marker_ids list of aruco_markers_tf."""

import pytest

from generic_arm_controller.aruco_markers_tf import parse_ids
from generic_arm_controller.marker_lock import is_marker_frame


@pytest.mark.parametrize('frame, expected', [
    ('aruco_marker', True),
    ('aruco_marker_31', True),
    ('aruco_marker_', False),
    ('aruco_marker_31_locked_teach', False),
    ('fr3_hand', False),
    ('fr3_link0', False),
    ('', False),
])
def test_is_marker_frame(frame, expected):
    assert is_marker_frame(frame) is expected


def test_parse_ids():
    assert parse_ids('26, 31,32 33') == [26, 31, 32, 33]
    assert parse_ids('') == []
