"""后台线程：单个回调抛出异常之后，后续消息仍然得到处理."""
import itertools
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import Int32  # noqa: E402

from scr_arm_controller.background_node import BackgroundNode  # noqa: E402
from scr_arm_controller.base_hold import BaseHold  # noqa: E402


@pytest.fixture()
def node(ros_domain):
    rclpy.init(domain_id=ros_domain)
    n = rclpy.create_node('publisher')
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _wait(cond, timeout=30.0):
    t_end = time.monotonic() + timeout
    while not cond() and time.monotonic() < t_end:
        time.sleep(0.01)
    return cond()


def test_failing_callback_does_not_stop_the_thread(node):
    bg, seen = BackgroundNode('background_under_test', use_sim_time=False), []

    def callback(msg):
        seen.append(msg.data)
        if msg.data == 0:
            raise ValueError('测试用异常')
    bg.node.create_subscription(Int32, 'numbers', callback, 10)
    pub = node.create_publisher(Int32, 'numbers', 10)
    assert _wait(lambda: pub.get_subscription_count() == 1)
    for k in range(3):
        pub.publish(Int32(data=k))
    assert _wait(lambda: seen == [0, 1, 2]), seen
    bg.shutdown()
    assert not bg._thread.is_alive()


def test_hold_survives_a_failing_tick_callback(node):
    hold, cmds, failures = BaseHold(mode='p'), [], []

    def fail_once(stamp):
        if not failures:
            failures.append(stamp)
            raise RuntimeError('测试用异常')
    hold.tick_callbacks.append(fail_once)
    node.create_subscription(Twist, '/cmd_vel', lambda m: cmds.append(m.linear.x), 10)
    pub = node.create_publisher(Odometry, '/odom', 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    msg = Odometry()
    msg.pose.pose.orientation.w = 1.0

    def send(x, k):
        msg.pose.pose.position.x = x
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(k * 20000000, 10 ** 9)
        pub.publish(msg)
        executor.spin_once(timeout_sec=0.02)

    def first_tick():
        send(0.0, 0)
        return failures
    assert _wait(first_tick)
    hold.hold()
    ticks = itertools.count(1)

    def corrected():
        send(0.01, next(ticks))
        return any(v < -0.04 for v in cmds)         # 5 /s × 10 mm，朝保持点方向
    ok = _wait(corrected)
    executor.shutdown()
    hold.shutdown()
    assert ok, cmds
