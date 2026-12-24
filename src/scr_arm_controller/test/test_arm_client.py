"""机械臂客户端：控制器拒绝、失败、不应答、晚应答与中止时，技能层得到正确的结局."""
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

from scr_arm_controller.cartesian_cutting import CartesianCuttingController  # noqa: E402


class FakeArm:
    """假的 joint_trajectory_controller：按 behaviour 决定怎样结束目标."""

    def __init__(self):
        self.behaviour = 'ok'
        self.accepted, self.cancelled = threading.Event(), threading.Event()
        self.node = rclpy.create_node('fake_arm')
        self.server = ActionServer(
            self.node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory',
            execute_callback=self._execute, goal_callback=self._goal,
            cancel_callback=self._cancel, callback_group=ReentrantCallbackGroup())
        self.executor = MultiThreadedExecutor(num_threads=3)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _goal(self, _req):
        if self.behaviour == 'slow_accept':     # 应答晚于客户端的时限（1.5 s）
            time.sleep(2.0)
        self.accepted.set()
        return GoalResponse.REJECT if self.behaviour == 'reject' else GoalResponse.ACCEPT

    def _cancel(self, _gh):
        self.cancelled.set()
        return CancelResponse.ACCEPT

    def _execute(self, gh):
        res = FollowJointTrajectory.Result()
        if self.behaviour == 'ok':
            gh.succeed()
        elif self.behaviour == 'late':
            time.sleep(1.0)
            gh.succeed()
        elif self.behaviour == 'tolerance':
            res.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            gh.abort()
        else:                                   # 'silent' / 'slow_accept'：直到被取消都不给结果
            t_end = time.monotonic() + 20.0
            while not gh.is_cancel_requested and time.monotonic() < t_end:
                time.sleep(0.02)
            gh.canceled() if gh.is_cancel_requested else gh.abort()
        return res


@pytest.fixture(scope='module')
def arm(ros_domain):
    rclpy.init(domain_id=ros_domain)
    fake = FakeArm()
    client = CartesianCuttingController()
    client.RESULT_MARGIN = 1.5
    yield fake, client
    fake.executor.shutdown()
    fake.thread.join(timeout=5.0)
    client.destroy_node()
    fake.node.destroy_node()
    rclpy.shutdown()


HOME = [0.0, 0.0, 0.02, 0.0]


@pytest.mark.parametrize('behaviour, expected',
                         [('ok', True), ('late', True), ('reject', False), ('tolerance', False)])
def test_outcome_is_reported(arm, behaviour, expected, monkeypatch):
    fake, client = arm
    fake.behaviour = behaviour
    monkeypatch.setattr(client, 'RESULT_MARGIN', 10.0)      # 结局与时限无关，不受机器快慢影响
    assert client.move_to_joints(HOME, duration=0.1) is expected


def test_missing_result_times_out_and_cancels(arm):
    fake, client = arm
    fake.behaviour = 'silent'
    fake.cancelled.clear()
    t0 = time.monotonic()
    assert client.move_to_joints(HOME, duration=0.1) is False
    assert time.monotonic() - t0 < 10.0         # 服务端 20 s 后才会自己放弃
    assert fake.cancelled.wait(10.0)


def test_goal_accepted_after_the_time_limit_is_cancelled(arm):
    fake, client = arm
    fake.behaviour = 'slow_accept'
    fake.cancelled.clear()
    t0 = time.monotonic()
    assert client.move_to_joints(HOME, duration=0.1) is False
    assert time.monotonic() - t0 < 10.0
    # 返回之后客户端节点不再处理回调：取消必须在返回之前已经发出
    assert fake.cancelled.wait(10.0)


def test_abort_before_the_goal_is_acknowledged(arm):
    """应答晚到时机械臂可能已经在动：等待应答期间的中止请求同样有效，目标在返回之前取消."""
    fake, client = arm
    fake.behaviour = 'slow_accept'
    fake.cancelled.clear()
    fake.accepted.clear()
    seen = []

    def should_abort():
        seen.append(fake.accepted.is_set())
        return len(seen) > 5
    client.should_abort = should_abort
    try:
        assert client.move_to_joints(HOME, duration=5.0) is False
    finally:
        client.should_abort = None
    assert seen == [False] * 6                  # 应答之前就在检查，成立之后不再等下去
    assert fake.cancelled.wait(10.0)


def test_abort_request_stops_the_wait(arm):
    fake, client = arm
    fake.behaviour = 'silent'
    fake.cancelled.clear()
    t0 = time.monotonic()
    client.should_abort = lambda: time.monotonic() - t0 > 0.3
    try:
        assert client.move_to_joints(HOME, duration=5.0) is False
    finally:
        client.should_abort = None
    assert time.monotonic() - t0 < 4.0          # 没有注意到中止请求时为 5.0 + 1.5 s
    assert fake.cancelled.wait(10.0)
