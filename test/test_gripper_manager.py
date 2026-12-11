"""Franka Hand GripperCommand path: success follows the action status."""

from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from generic_arm_controller.gripper_manager import GripperManager
from generic_arm_interfaces.srv import GripperCommand as GripperSrv
import pytest


class _Done:
    def __init__(self, value):
        self._value = value

    def done(self):
        return True

    def result(self):
        return self._value


def _fake_manager(status, reached_goal, stalled):
    result = SimpleNamespace(position=0.0, reached_goal=reached_goal, stalled=stalled)
    goal_handle = SimpleNamespace(
        accepted=True,
        get_result_async=lambda: _Done(SimpleNamespace(status=status, result=result)))
    client = SimpleNamespace(wait_for_server=lambda timeout_sec: True,
                             send_goal_async=lambda goal: _Done(goal_handle))
    logger = SimpleNamespace(info=lambda m: None, warn=lambda m: None, error=lambda m: None)
    return SimpleNamespace(franka_hand_native=False, franka_hand_client=client,
                           get_logger=lambda: logger)


@pytest.mark.parametrize('status, reached, stalled, expected', [
    (GoalStatus.STATUS_SUCCEEDED, True, False, True),   # width reached
    (GoalStatus.STATUS_SUCCEEDED, False, True, True),   # closed on an object
    (GoalStatus.STATUS_ABORTED, False, False, False),   # driver gave up
    (GoalStatus.STATUS_CANCELED, False, False, False),
])
def test_success_follows_status(status, reached, stalled, expected):
    manager = _fake_manager(status, reached, stalled)
    response = GripperManager._handle_franka_hand(manager, 0.0, GripperSrv.Response())
    assert response.success is expected


def test_public_command_refused_while_a_sequence_runs():
    manager = _fake_manager(GoalStatus.STATUS_SUCCEEDED, True, False)
    manager.sequence_running = True
    manager.gripper_callback = lambda req, res: pytest.fail('gripper moved')
    response = GripperManager.public_gripper_callback(
        manager, GripperSrv.Request(command='open'), GripperSrv.Response())
    assert response.success is False and 'sequence is running' in response.message
