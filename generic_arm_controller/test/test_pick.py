"""Where /pick_object grasps, and what it refuses."""

from generic_arm_controller import sequence
from generic_arm_controller.pick import holding, inside, is_generic, pick_steps
import pytest

DOWN = (0.924, -0.383, 0.0, 0.0)


def steps(size):
    return pick_steps('object_red_cube', size, 0.07, 0.1, DOWN)


@pytest.mark.parametrize('height, tcp_z', [(0.06, -0.03), (0.20, -0.03), (0.03, -0.015)])
def test_steps(height, tcp_z):
    entries = steps((0.09, 0.06, height))
    assert sequence.check(entries) is None
    assert [e.get('command', e.get('task_name')) for e in entries] == [
        'open', 'above the object', 'down to the object', 'close', 'lift']
    z = [e['transform']['translation']['z'] for e in entries if e['task_type'] == 'move']
    assert z == pytest.approx([0.2, tcp_z + 0.1, 0.2])


@pytest.mark.parametrize('size, reason', [
    ((0.09, 0.08, 0.06), 'wide'), ((0.06, 0.06, 0.018), 'table'), ((0.06, 0.06, -0.01), 'table')])
def test_refused(size, reason):
    with pytest.raises(ValueError, match=reason):
        steps(size)


def test_holding():
    assert [holding(v) for v in (0.0, 0.03, 0.04)] == [False, True, False]


def test_inside():
    box = [0.3, 0.7, -0.4, 0.4, 0.0, 0.5]
    assert inside((0.5, 0.0, 0.2), box)
    assert not inside((0.5, -0.5, 0.2), box)
    assert not inside((0.5, 0.0, 0.6), box)


@pytest.mark.parametrize('name, generic', [
    ('piece', True), ('the object', True), (' Pezzo ', True), ('it', True),
    ('red cube', False), ('bottle', False), ('yellow box', False),
])
def test_is_generic(name, generic):
    assert is_generic(name) is generic
