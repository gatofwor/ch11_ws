"""Offline client branch checks. No ROS messages are sent."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/my_arm_examples/scripts"))
from types import SimpleNamespace as S
from unittest.mock import MagicMock as M

for n in [
    'rclpy',
    'rclpy.node',
    'rclpy.action',
    'action_msgs.msg',
    'builtin_interfaces.msg',
    'control_msgs.action',
    'trajectory_msgs.msg',
]:
    sys.modules[n] = M()
sys.modules['rclpy.node'].Node = object
import arm_trajectory_client as p

p.GoalStatus.STATUS_SUCCEEDED = 4
p.FollowJointTrajectory.Result.SUCCESSFUL = 0
a = object.__new__(p.ArmTrajectoryClient)
a.client = M()
a.get_logger = M()
s = a.client.send_goal_async.return_value
h = s.result.return_value
r = h.get_result_async.return_value
q = [0] * 4
for st, err in [(4, 0), (6, 0), (4, -5), (5, 0)]:
    r.result.return_value = S(status=st, result=S(error_code=err, error_string=''))
    assert a.move_to_joints(q) == (st == 4 and err == 0)
r.done.return_value = False
assert not a.move_to_joints(q) and h.cancel_goal_async.called
h.accepted = False
assert not a.move_to_joints(q)
s.done.return_value = False
assert not a.move_to_joints(q)
assert not a.move_to_joints([4] * 4)
p.ArmTrajectoryClient = M()
b = p.ArmTrajectoryClient.return_value
b.move_to_joints.side_effect = [True, False, True]
assert p.main() == 1 and b.move_to_joints.call_count == 2
print('passed')
