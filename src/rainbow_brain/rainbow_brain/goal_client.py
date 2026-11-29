"""An action client without the feedback and status subscriptions.

rclpy's ActionClient always subscribes to the action's feedback and status
topics and decodes every message, for every goal, whoever sent it. Nav2's
bt_navigator publishes navigate_to_pose feedback on every behavior tree tick
(bt_loop_duration, 10 ms): 100 messages a second during any goal, the phone
page's too, decoded on the brain's big node (MultiThreadedExecutor, ~70
entities), which took the brain to ~47% of a core while driving. The brain
reads none of it.

An action is three services and two topics; this client uses only the
services: send_goal, get_result (answered when the goal ends) and cancel_goal.
It has the part of ActionClient's interface the brain uses: wait_for_server,
server_is_ready, send_goal_async -> handle with accepted, get_result_async()
(a future of the response: status, result) and cancel_goal_async().
"""

import uuid

from action_msgs.srv import CancelGoal
from unique_identifier_msgs.msg import UUID


class GoalHandle:
    """A goal sent by GoalClient."""

    def __init__(self, client, goal_id, accepted):
        self.client = client
        self.goal_id = goal_id
        self.accepted = accepted

    def get_result_async(self):
        """Future of the GetResult response (status, result); done when the goal ends."""
        request = self.client.action_type.Impl.GetResultService.Request()
        request.goal_id = self.goal_id
        return self.client.result.call_async(request)

    def cancel_goal_async(self):
        request = CancelGoal.Request()
        request.goal_info.goal_id = self.goal_id
        return self.client.cancel.call_async(request)


class GoalClient:
    """Sends goals to an action server over its services only (no feedback)."""

    def __init__(self, node, action_type, name, callback_group=None):
        self.action_type = action_type
        g = {'callback_group': callback_group}
        self.send = node.create_client(
            action_type.Impl.SendGoalService, f'{name}/_action/send_goal', **g)
        self.result = node.create_client(
            action_type.Impl.GetResultService, f'{name}/_action/get_result', **g)
        self.cancel = node.create_client(CancelGoal, f'{name}/_action/cancel_goal', **g)

    def server_is_ready(self):
        return all(c.service_is_ready() for c in (self.send, self.result, self.cancel))

    def wait_for_server(self, timeout_sec=None):
        return all(c.wait_for_service(timeout_sec=timeout_sec)
                   for c in (self.send, self.result, self.cancel))

    async def send_goal_async(self, goal, feedback_callback=None):
        """Send goal; returns a GoalHandle. feedback_callback is ignored (no feedback)."""
        request = self.action_type.Impl.SendGoalService.Request()
        request.goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        request.goal = goal
        response = await self.send.call_async(request)
        return GoalHandle(self, request.goal_id, response.accepted)
