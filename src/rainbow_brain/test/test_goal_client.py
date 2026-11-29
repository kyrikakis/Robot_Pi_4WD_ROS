"""GoalClient against a stand-in navigate_to_pose server (needs rclpy; domain 77)."""

import os
import threading
import time

import pytest

os.environ['ROS_DOMAIN_ID'] = '77'      # never the robot's Nav2 (domain 20)
rclpy = pytest.importorskip('rclpy')

from action_msgs.msg import GoalStatus  # noqa: E402, I100
from nav2_msgs.action import NavigateToPose  # noqa: E402
from rainbow_brain.goal_client import GoalClient  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

ACTION = 'test_goal_client/navigate_to_pose'


def execute(goal_handle):
    """Succeed for x 1, abort for x 2, run (with feedback) until cancelled for x 3."""
    x = goal_handle.request.pose.pose.position.x
    result = NavigateToPose.Result()
    if x == 2.0:
        goal_handle.abort()
        return result
    end = time.monotonic() + (0.3 if x == 1.0 else 10.0)
    while time.monotonic() < end:
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result
        goal_handle.publish_feedback(NavigateToPose.Feedback(distance_remaining=1.0))
        time.sleep(0.01)
    goal_handle.succeed()
    return result


@pytest.fixture(scope='module')
def ends():
    rclpy.init()
    group = ReentrantCallbackGroup()
    server_node = rclpy.create_node('stand_in_nav2')
    ActionServer(server_node, NavigateToPose, ACTION, execute, callback_group=group,
                 cancel_callback=lambda _: CancelResponse.ACCEPT)
    client_node = rclpy.create_node('goal_client_test')
    client = GoalClient(client_node, NavigateToPose, ACTION, callback_group=group)
    executor = MultiThreadedExecutor()
    executor.add_node(server_node)
    executor.add_node(client_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    assert client.wait_for_server(timeout_sec=5.0)
    yield executor, client, client_node
    executor.shutdown()
    rclpy.shutdown()


def run(executor, coro, timeout=10.0):
    """Run a coroutine as a task of the executor (as the brain does) and wait for it."""
    task = executor.create_task(coro)
    end = time.monotonic() + timeout
    while not task.done() and time.monotonic() < end:
        time.sleep(0.01)
    assert task.done(), 'timed out'
    return task.result()


def goal(x):
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = 'map'
    g.pose.pose.position.x = x
    return g


async def send_and_wait(client, x, cancel_after=None):
    handle = await client.send_goal_async(goal(x), feedback_callback=lambda _: None)
    assert handle.accepted
    if cancel_after is not None:
        time.sleep(cancel_after)
        handle.cancel_goal_async()
    response = await handle.get_result_async()
    return response.status


def test_ready(ends):
    _, client, _ = ends
    assert client.server_is_ready()


def test_succeeds(ends):
    executor, client, _ = ends
    assert run(executor, send_and_wait(client, 1.0)) == GoalStatus.STATUS_SUCCEEDED


def test_aborts(ends):
    executor, client, _ = ends
    assert run(executor, send_and_wait(client, 2.0)) == GoalStatus.STATUS_ABORTED


def test_cancel(ends):
    executor, client, _ = ends
    assert run(executor, send_and_wait(client, 3.0, cancel_after=0.3)) == \
        GoalStatus.STATUS_CANCELED


def test_no_feedback_or_status_subscription(ends):
    _, _, client_node = ends
    subscribed = [name for name, _ in client_node.get_subscriber_names_and_types_by_node(
        'goal_client_test', '/')]
    assert not [t for t in subscribed if '_action' in t], subscribed
