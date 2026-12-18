"""
Pure logic of /pick_object (no ROS): where to grasp a located object, as steps of a sequence.

The object frame comes from arise_object_locator: centre of the top face, z up, x along the long
side.
The hand comes down on it vertically with the fingers across the short side.
"""

APPROACH_M = 0.10         # TCP above the top face, before and after the grasp
MAX_DEPTH_M = 0.03        # TCP below the top face: more and the palm gets close to the object
MIN_DEPTH_M = 0.005       # less and the fingertips barely touch it
TABLE_CLEARANCE_M = 0.015  # TCP above the table: the fingertips reach about 9 mm below it
# Names that describe nothing: the camera would pick whatever it finds ("prendi il pezzo" is the
# gripper closing where the arm already is).
GENERIC_NAMES = {'object', 'the object', 'piece', 'the piece', 'part', 'item', 'thing', 'it',
                 'pezzo', 'oggetto', 'something', 'anything'}


def is_generic(name):
    """Tell whether name says nothing about which object it is."""
    return name.strip().lower() in GENERIC_NAMES


def pick_steps(frame, size, max_width_m, tcp_offset_m, orientation):
    """
    Return the steps for sequence.run; ValueError, with the reason, if it can't be grasped.

    size: (long side, short side, height) of the object. tcp_offset_m: from the end effector to
    the TCP. orientation: of the end effector with the hand down and the fingers closing along y.
    """
    _, width, height = size
    if width > max_width_m:
        raise ValueError(f'it is {width * 100:.1f} cm wide, the hand takes up to '
                         f'{max_width_m * 100:.1f} cm')
    depth = min(MAX_DEPTH_M, height - TABLE_CLEARANCE_M)
    if depth < MIN_DEPTH_M:
        raise ValueError(f'it is only {height * 100:.1f} cm high, the fingers would hit the table')

    def move(name, tcp_z):
        return {'task_type': 'move', 'task_name': name, 'source_frame': frame, 'transform': {
            'translation': {'x': 0.0, 'y': 0.0, 'z': tcp_z + tcp_offset_m},
            'rotation': dict(zip('xyzw', orientation))}}
    return [{'task_type': 'gripper', 'command': 'open', 'sleep_time': 0.0},
            move('above the object', APPROACH_M), move('down to the object', -depth),
            {'task_type': 'gripper', 'command': 'close'}, move('lift', APPROACH_M)]


def holding(finger_m):
    """Tell whether the fingers stopped on something: neither closed nor fully open."""
    # shortcut: one finger of the Franka Hand, 0 to 0.04 m; make it a parameter for other grippers
    return 0.002 < finger_m < 0.038


def inside(point, workspace):
    """Tell whether (x, y, z) is inside [x_min, x_max, y_min, y_max, z_min, z_max]."""
    return all(low <= v <= high for v, low, high in zip(point, workspace[::2], workspace[1::2]))
