"""定点保持节点：由里程计时间戳换算控制律推进的拍数."""
import math

import pytest

rclpy = pytest.importorskip('rclpy')
from nav_msgs.msg import Odometry  # noqa: E402

from scr_arm_controller.base_hold import BaseHold  # noqa: E402


@pytest.fixture
def hold(ros_domain):
    rclpy.init(domain_id=ros_domain)
    h = BaseHold(mode='dob')
    yield h
    h.shutdown()
    rclpy.shutdown()


def odom(t, x=0.0, yaw=0.0, y=0.0):
    m = Odometry()
    m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(round((t % 1.0) * 1e9))
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m


def steps_used(hold, stamps):
    """依次送入各时间戳的里程计，返回控制律每次被调用时的拍数."""
    calls, update = [], hold._law.update

    def record(dev, ff_wrench=None, steps=1):
        calls.append(steps)
        return update(dev, ff_wrench, steps=steps)
    hold._law.update = record
    for t in stamps:
        hold._on_odom(odom(t))
    return calls


def test_regular_and_lost_frames(hold):
    hold._on_odom(odom(100.0))
    hold.hold()
    assert steps_used(hold, [100.02, 100.04, 100.06, 100.16, 100.18]) == [1, 1, 1, 5, 1]


def test_frames_faster_than_the_design_rate_are_skipped(hold):
    hold._on_odom(odom(100.0))
    hold.hold()
    stamps = [100.0 + 0.005 * k for k in range(1, 21)] + [100.1]        # 200 Hz，最后一帧重复
    calls = steps_used(hold, stamps)
    assert 5 <= len(calls) <= 7 and set(calls) == {1}


def test_a_new_hold_does_not_count_the_time_before_it(hold):
    hold._on_odom(odom(100.0))
    hold.hold()
    hold._on_odom(odom(100.02))
    hold.release()
    hold._on_odom(odom(130.0))
    hold.hold()
    assert steps_used(hold, [130.02, 130.04]) == [1, 1]


def test_integer_in_the_parameter_file_is_accepted(ros_domain):
    """参数文件里写 0（整数）表示不作监督，节点应当照常启动."""
    rclpy.init(args=['--ros-args', '-p', 'hold.max_tip_error:=0', '-p', 'hold.max_lin:=1'],
               domain_id=ros_domain)
    h = BaseHold(mode='dob')
    try:
        assert h.max_tip_error == 0.0 and isinstance(h.max_tip_error, float)
    finally:
        h.shutdown()
        rclpy.shutdown()


def test_offset_is_in_the_body_frame_and_only_given_while_holding(hold):
    hold._on_odom(odom(100.0, x=1.0, yaw=math.pi / 2))
    assert hold.offset() is None
    hold.hold()
    # 面向 +y：世界系中向 +x 移动 3 mm，在机体系中是向右（−y）
    hold._on_odom(odom(100.02, x=1.003, yaw=math.pi / 2))
    assert hold.offset() == pytest.approx((0.0, -0.003, 0.0), abs=1e-9)
    hold._on_odom(odom(100.04, x=1.0, y=0.002, yaw=math.pi / 2 + 0.01))
    assert hold.offset() == pytest.approx((0.002, 0.0, 0.01), abs=3e-5)
    hold.enabled = False                    # 只测量、不控制的对照试验
    assert hold.offset() is None
    hold.enabled = True
    hold.release()
    assert hold.offset() is None
