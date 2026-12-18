"""
Client of /locate_object (arise_object_locator): where an object without a marker is.

arise_object_locator is optional, like franka_msgs: without it the markers work as usual and an
object is refused with the reason.
"""

from generic_arm_controller.service_call import call_with_timeout
from rclpy.callback_groups import ReentrantCallbackGroup

try:
    from arise_object_locator_msgs.srv import LocateObject
except ImportError:
    LocateObject = None

# Below the 10 s llm_app waits for /save_pose.
LOCATE_TIMEOUT_S = 8.0


class ObjectClient:
    """Callable for MarkerLocker. The node must run on a MultiThreadedExecutor."""

    def __init__(self, node):
        self.size = None  # (long side, short side, height) [m] of the last object found
        self._client = LocateObject and node.create_client(
            LocateObject, '/locate_object', callback_group=ReentrantCallbackGroup())

    def __call__(self, name):
        """Return (PoseStamped in the camera frame, '') or (None, reason)."""
        if self._client is None:
            return None, f"'{name}' not located: arise_object_locator is not installed"
        if not self._client.service_is_ready():
            return None, f"'{name}' not located: arise_object_locator is not running"
        done, result = call_with_timeout(
            self._client, LocateObject.Request(object_name=name), LOCATE_TIMEOUT_S)
        if not done:
            return None, f"'{name}' not located: no answer within {LOCATE_TIMEOUT_S:.0f} s"
        if not result.success:
            return None, result.message
        self.size = (result.size.x, result.size.y, result.size.z)
        return result.pose, ''
