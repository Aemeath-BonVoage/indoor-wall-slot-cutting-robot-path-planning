"""
墙面闭环在测量过期时的行为.

用一个极简的运动学仿真（底盘积分 /cmd_vel、平直墙面的激光）驱动真实的 CuttingSkills，在
横移途中注入里程计滞后、里程计中断、激光中断、里程计看不到的底盘转动，并经过门洞。墙厚
0.15 m（洞口两侧有侧壁），激光测距噪声 1 cm，与 Gazebo 中的激光相同。

结果不应取决于机器快慢：处理器来不及时仿真变慢，等待和时限都按仿真时间计（MiniSim.wait /
sleep / finish）；仿真每走一步，都等估计器收到已发布的数据、闭环算完这一周期（MiniSim.settled），
滞后只来自注入的故障。
"""
from contextlib import contextmanager
import math
import threading
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from builtin_interfaces.msg import Time as TimeMsg  # noqa: E402
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.action import ActionServer  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import Image, LaserScan  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from scr_arm_controller import visual_servo_ros  # noqa: E402
from scr_arm_controller.task_skills import CuttingSkills  # noqa: E402

WALL_X, WALL_T, HZ = 0.70, 0.15, 100


class MiniSim:
    """底盘面向 x = WALL_X 的墙；仿真时间跟随墙钟，处理器来不及时变慢，不成批补发."""

    def __init__(self):
        self.node = n = rclpy.create_node('mini_sim')
        self.pose, self.cmd = [0.0, 0.0, 0.0], (0.0, 0.0, 0.0)      # pose：里程计
        self.truth = [0.0, 0.0]                 # 真实位置；真实朝向为 pose[2] + slip
        self.odom_delay, self.odom_on, self.scan_on = 0.0, True, True
        self.images_on = False
        self.slip = 0.0                         # 里程计看不到的底盘转角（rad）
        self.opening, self.behind = None, None  # 门洞的 y 范围；洞口后方的面离墙面的距离
        self.now = 0.0                          # 仿真时间（秒）
        self.sent_odom = self.sent_scan = 0.0   # 最近发布的里程计、激光的时间戳
        self.settled = None                     # 函数：接收方与闭环是否都已跟上；None 为不等
        self.loop = None                        # 正在运行的闭环所在的线程
        self.loop_sleeps_until = 0              # 闭环等到的仿真时刻（纳秒）；计算时为 0
        self.hist, self.sent = [], -1           # 各时刻的里程计；已发布到第几个
        self.rng = np.random.default_rng(3)
        self.clock = n.create_publisher(Clock, '/clock', 10)
        self.odom = n.create_publisher(Odometry, '/odom', 10)
        self.scan = n.create_publisher(LaserScan, '/scan', 10)
        self.image = n.create_publisher(Image, '/front_camera/image_raw', 1)
        self.image_msg = Image(height=480, width=640, encoding='bgr8', step=1920,
                               data=bytes(480 * 1920))
        self.tf = n.create_publisher(TFMessage, '/tf_static', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        n.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.arm = ActionServer(n, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory', self._arm)
        self.tf.publish(TFMessage(transforms=[
            self._frame('lidar_link', 0.0), self._frame('link4', 0.45)]))
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(n)
        self.running = True
        self.threads = [threading.Thread(target=self.executor.spin, daemon=True),
                        threading.Thread(target=self._loop, daemon=True)]
        for t in self.threads:
            t.start()

    @staticmethod
    def _frame(child, x):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'base_link', child
        t.transform.translation.x, t.transform.rotation.w = x, 1.0
        return t

    @staticmethod
    def _arm(gh):
        gh.succeed()
        return FollowJointTrajectory.Result()

    def _on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)

    def wait(self, condition, limit=10.0, poll=0.01):
        """等到条件成立或仿真时间过去 limit 秒，返回条件是否成立."""
        t_end, last, seen = self.now + limit, self.now, time.monotonic()
        while not condition() and self.now < t_end:
            if self.now > last:
                last, seen = self.now, time.monotonic()
            assert time.monotonic() - seen < 30.0, '仿真线程已停止'
            time.sleep(poll)
        return condition()

    def sleep(self, duration):
        self.wait(lambda: False, duration)

    def start(self, loop, *args, **kw):
        """在线程中运行一个闭环 → (线程, 结果字典)."""
        out = {}
        self.loop = threading.Thread(target=lambda: out.update(ok=loop(*args, **kw)), daemon=True)
        self.loop.start()
        return self.loop, out

    def finish(self, thread, limit):
        """闭环线程应在 limit 秒仿真时间内结束."""
        assert self.wait(lambda: not thread.is_alive(), limit), f'{limit} s 仿真时间内没有结束'

    def _loop(self):
        k, t0 = 0, time.monotonic()
        while self.running:
            k += 1
            now = k / HZ
            ahead = t0 + now - time.monotonic()
            if ahead > 0.0:
                time.sleep(ahead)
            else:
                t0 -= ahead
            x, y, a = self.pose
            vx, vy, w = self.cmd
            c, s = math.cos(a + self.slip), math.sin(a + self.slip)
            self.truth = [self.truth[0] + (c * vx - s * vy) / HZ,
                          self.truth[1] + (s * vx + c * vy) / HZ]
            c, s = math.cos(a), math.sin(a)
            self.pose = [x + (c * vx - s * vy) / HZ, y + (s * vx + c * vy) / HZ, a + w / HZ]
            self.hist.append((now, tuple(self.pose)))
            self.now = now
            stamp = TimeMsg(sec=k // HZ, nanosec=(k % HZ) * (10 ** 9 // HZ))
            self.clock.publish(Clock(clock=stamp))
            if k % 2 == 0 and self.odom_on:
                self._publish_odom(now - self.odom_delay)
            if k % 10 == 0 and self.scan_on:
                self._publish_scan(stamp)
            if k % 3 == 0 and self.images_on:
                self.image_msg.header.stamp = stamp
                self.image.publish(self.image_msg)
            t = time.monotonic()
            while (self.running and self.settled is not None
                   and not self.settled(time.monotonic() - t)):
                time.sleep(0.001)

    def _publish_odom(self, t):
        i = int(round(t * HZ)) - 1
        if i <= self.sent:              # 滞后刚变大时没有新的一帧
            return
        self.sent = i
        m, (x, y, a) = Odometry(), self.hist[i][1]
        k = i + 1
        m.header.stamp = TimeMsg(sec=k // HZ, nanosec=(k % HZ) * (10 ** 9 // HZ))
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        self.odom.publish(m)
        self.sent_odom = k / HZ

    def _range(self, th):
        """方向 th 上到墙面、洞口侧壁或洞口后方的面的距离."""
        (x, y), c, t = self.truth, math.cos(th), math.tan(th)
        if c < 0.05:
            return 10.0
        d = WALL_X - x
        if self.opening is None or not self.opening[0] < y + d * t < self.opening[1]:
            return min(d / c, 10.0)
        depth = WALL_T if self.behind is None else min(WALL_T, self.behind)
        side = self.opening[1] if t > 0 else self.opening[0]
        if not self.opening[0] < y + (d + depth) * t < self.opening[1]:
            return (side - y) / math.sin(th)
        return 10.0 if self.behind is None else min((d + self.behind) / c, 10.0)

    def _publish_scan(self, stamp):
        m, n = LaserScan(), 360
        m.header.stamp, m.header.frame_id = stamp, 'lidar_link'
        m.angle_min, m.angle_increment, m.range_max = -math.pi, 2 * math.pi / n, 20.0
        a = m.angle_min + self.pose[2] + self.slip
        noise = self.rng.normal(0.0, 0.01, n)
        m.ranges = [self._range(a + i * m.angle_increment) + float(noise[i]) for i in range(n)]
        self.scan.publish(m)
        self.sent_scan = stamp.sec + stamp.nanosec * 1e-9

    def shutdown(self):
        self.running = False
        self.threads[1].join(timeout=5.0)
        self.executor.shutdown()
        self.threads[0].join(timeout=5.0)
        self.arm.destroy()
        self.node.destroy_node()


@pytest.fixture()
def rig(ros_domain):
    rclpy.init(domain_id=ros_domain)
    try:
        sim = MiniSim()
        try:
            yield from _skills_in(sim)
        finally:
            sim.shutdown()
    finally:
        rclpy.shutdown()


def _skills_in(sim):
    skills = CuttingSkills()
    skills.distance_from_marker = WALL_X
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(skills)
    skills.executor_driven = True
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    est = skills.estimator

    def started():
        est.step()
        return est.ekf.stats['wall'][0] >= 10

    def sleep_sim(duration, sleep=skills.sleep_sim):
        now = skills.get_clock().now().nanoseconds
        sim.loop_sleeps_until = now + int(duration * 1e9)
        sleep(duration)
        sim.loop_sleeps_until = 0

    def settled(waited):
        """闭环在等待下一周期，且数据都已收到；激光与 /clock 可能丢帧，数据最多等 2 s."""
        own, now = skills.get_clock().now().nanoseconds, round(sim.now * 1e9)
        looping = sim.loop is not None and sim.loop.is_alive()
        if looping and sim.loop_sleeps_until <= own:
            return False
        scan = est.servo.scans[-1].header.stamp
        return waited > 2.0 or (
            est.clock_now() > sim.now - 1e-6 and est.now() > sim.sent_odom - 1e-6
            and scan.sec + scan.nanosec * 1e-9 > sim.sent_scan - 1e-6
            and (own >= now or not looping))
    skills.sleep_sim = sleep_sim
    try:
        assert sim.wait(started, 10.0, poll=0.05)
        est.rebase_u(0.0)                   # 建立墙面坐标：u = 0 为当前位置
        sim.settled = settled
        yield sim, skills
    finally:
        sim.settled = None
        executor.shutdown()
        thread.join(timeout=5.0)    # 解释器退出时仍在运行的线程会使进程 abort
        skills.trajectory_visualizer.destroy_node()
        skills.arm_controller._action_client.destroy()
        skills.arm_controller.destroy_node()
        skills.destroy_node()


def _wait_travel(sim, y):
    assert sim.wait(lambda: abs(sim.pose[1]) >= y)


def test_strafe_converges_with_fresh_data(rig):
    sim, skills = rig
    t, out = sim.start(skills.strafe_to, 0.15)
    sim.finish(t, 20.0)
    assert out.get('ok') is True and skills.servo_fault is None
    assert abs(sim.pose[1] + 0.15) < 0.005       # 面向墙面向右为正，即 −y
    assert skills.estimator.lag_stats()[1] == 0         # 没有一个周期滞后超过 0.1 s


@pytest.mark.parametrize('fault', ['odom_delay', 'odom_lost', 'scan_lost'])
def test_stale_data_stops_the_base(rig, fault):
    sim, skills = rig
    t, out = sim.start(skills.strafe_to, 0.6)
    _wait_travel(sim, 0.05)
    if fault == 'odom_delay':
        sim.odom_delay = 1.0
    elif fault == 'odom_lost':
        sim.odom_on = False
    else:
        sim.scan_on = False
    p0 = tuple(sim.pose)
    sim.sleep(2.0)
    p1 = tuple(sim.pose)
    # 0.1 m/s 的横移：里程计 0.3 s、激光 0.6 s 判为过期后停车（不停车时走 0.2 m）
    limit = 0.13 if fault == 'scan_lost' else 0.10
    assert math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < limit
    sim.finish(t, 10.0)
    assert out.get('ok') is False and skills.servo_fault
    assert math.hypot(sim.pose[0] - p1[0], sim.pose[1] - p1[1]) < 0.002


def test_constant_odometry_lag_below_the_limit(rig):
    """里程计固定滞后 0.2 s（上限 0.3 s）：激光帧等里程计追上后再用，照常得到墙面更新并到位."""
    sim, skills = rig
    sim.odom_delay = 0.2
    sim.sleep(0.3)
    t, out = sim.start(skills.strafe_to, 0.3)
    sim.finish(t, 20.0)
    assert out.get('ok') is True and skills.servo_fault is None
    n, late, _ = skills.estimator.lag_stats()
    assert late > 0.9 * n
    assert sum(bool(r[-1]) for r in skills.align_trace) > 0.3 * n    # 被采用的激光帧
    assert skills.measure_residual(0.3) is not None


def test_missing_odometry_is_reported_before_the_filter_starts(rig):
    sim, skills = rig
    sim.odom_on = False
    skills.estimator.reset()                    # 重新对位：滤波器等待第一帧可用的墙面测量
    t0 = skills.estimator.clock_now()
    t, out = sim.start(skills.strafe_to, 0.1)
    sim.finish(t, 10.0)
    assert out.get('ok') is False and '里程计' in skills.servo_fault
    assert skills.estimator.clock_now() - t0 < 5.0


def test_a_short_gap_does_not_abort(rig):
    sim, skills = rig
    t, out = sim.start(skills.strafe_to, 0.3)
    _wait_travel(sim, 0.05)
    sim.scan_on = False
    sim.sleep(1.2)
    sim.scan_on = True
    sim.finish(t, 20.0)
    assert out.get('ok') is True and skills.servo_fault is None
    assert abs(sim.pose[1] + 0.3) < 0.005


def test_rotation_unseen_by_the_odometry_stops_the_base(rig):
    sim, skills = rig
    t, out = sim.start(skills.strafe_to, 0.6)
    _wait_travel(sim, 0.05)
    sim.slip, y0 = math.radians(3.0), sim.pose[1]
    sim.finish(t, 20.0)
    # 整个视场是同一个平面，离墙距离不变而朝向不同：约 0.8 s 后停车，2 s 后中止
    assert out.get('ok') is False and '转动' in skills.servo_fault
    assert abs(sim.pose[1] - y0) < 0.25
    skills.estimator.reset()                    # 重新对位时滤波器由新的测量初始化
    sim.sleep(0.2)
    X, _ = skills.estimator.step()
    assert X[2] == pytest.approx(sim.slip + sim.pose[2], abs=math.radians(1.0))


@pytest.mark.parametrize('slip_deg', [0.0, 1.0, 3.0])
def test_residual_after_a_rotation_unseen_by_the_odometry(rig, slip_deg):
    sim, skills = rig
    sim.slip = math.radians(slip_deg)
    sim.sleep(0.2)
    residual = skills.measure_residual(0.0)
    assert residual[2] == pytest.approx(sim.slip, abs=math.radians(0.25))
    assert abs(residual[1]) < 0.003


def test_residual_next_to_a_recessed_panel(rig):
    """视场内有第二个面（退进 5 cm）时拟合本身有偏差，不能用它改写估计."""
    sim, skills = rig
    sim.opening, sim.behind = (-1.0, -0.15), 0.05
    sim.sleep(0.2)
    residual = skills.measure_residual(0.0)
    assert residual is None or abs(residual[2]) < math.radians(0.5)


def test_no_residual_without_a_laser(rig):
    sim, skills = rig
    sim.scan_on = False
    sim.sleep(0.7)
    assert skills.measure_residual(0.0) is None


@pytest.mark.parametrize('opening, behind, speed', [
    ((-0.95, -0.35), None, 0.1),        # 0.6 m 宽的门洞，后方 10 m 内没有墙，默认速度
    ((-1.25, -0.35), 2.5, 0.25),        # 0.9 m 宽的门洞，后方 2.5 m 处有墙
    ((-1.25, -0.35), 0.1, 0.25)])       # 0.9 m 宽、退进 10 cm 的门扇
def test_strafe_past_an_opening(rig, opening, behind, speed):
    sim, skills = rig
    sim.opening, sim.behind = opening, behind
    target = 0.35 - opening[0]
    t, out = sim.start(skills.strafe_to, target, max_lin=speed)
    sim.finish(t, 30.0)
    assert out.get('ok') is True and skills.servo_fault is None
    assert abs(sim.pose[1] + target) < 0.01
    assert abs(sim.pose[0]) < 0.006 and abs(sim.pose[2]) < math.radians(0.6)


def test_travel_without_wall_updates_is_limited(rig):
    sim, skills = rig
    skills.align_cfg['max_travel_without_wall'] = 0.4
    sim.opening = (-4.0, -0.35)
    t, out = sim.start(skills.strafe_to, 3.0, max_lin=0.25)
    sim.finish(t, 25.0)
    assert out.get('ok') is False and 'm 没有墙面更新' in skills.servo_fault
    # 最后一段墙移出视场（约 0.8 m 处）之后再走 0.4 m
    assert 0.6 < -sim.pose[1] < 1.5


def test_no_arrival_in_front_of_an_opening(rig):
    sim, skills = rig
    sim.opening = (-2.0, -0.35)
    t, out = sim.start(skills.strafe_to, 1.0, max_lin=0.25)
    sim.finish(t, 25.0)
    assert out.get('ok') is False and skills.servo_fault
    assert abs(sim.pose[1] + 1.0) < 0.03


def test_guard_forbids_forward_motion_without_a_wall(rig):
    sim, skills = rig

    def guarded():
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = 0.05, 0.02
        out = skills.apply_wall_guard(cmd)
        return out.linear.x, out.linear.y
    assert guarded() == (0.05, 0.02)            # 离墙还远：指令不变
    sim.scan_on = False
    assert sim.wait(lambda: guarded()[0] == 0.0, 3.0)
    assert guarded() == (0.0, 0.02)


def test_unknown_mode_is_rejected(rig):
    _, skills = rig
    skills.positioning_mode = 'visul'
    skills.servo_fault = '里程计滞后 900 ms'      # 上一次闭环留下的原因不应算到这一次
    assert skills.precise_positioning_to_marker() is False
    assert skills.servo_fault is None


@contextmanager
def _blocked_skill_executor(skills):
    """占住技能节点的默认回调组（订阅与定时器都在其中），退出时解除."""
    block = threading.Event()
    timers = [skills.create_timer(0.01, block.wait) for _ in range(2)]
    try:
        yield
    finally:
        block.set()
        for x in timers:
            skills.destroy_timer(x)


def _median_odom_age(sim, skills):
    """
    1 s 内每隔约 10 ms 取一次里程计历史的滞后，返回中位数；其间历史必须在前进.

    仿真不等接收方：这时的滞后由接收线程决定，也与机器快慢有关，应与同一台机器上没有干扰时的
    数值比较。
    """
    sim.settled = None
    ages, t0 = [], skills.estimator.now()
    sim.wait(lambda: ages.append(skills.estimator.odom_age()), 1.0)
    assert skills.estimator.now() - t0 > 0.5        # 时钟与里程计一起停住时滞后也很小
    return sorted(ages)[len(ages) // 2]


def test_sensor_intake_does_not_depend_on_the_skill_executor(rig):
    """技能节点的回调全部被占住时，里程计历史仍然是新鲜的."""
    sim, skills = rig
    undisturbed = _median_odom_age(sim, skills)
    with _blocked_skill_executor(skills):
        sim.sleep(1.0)
        assert _median_odom_age(sim, skills) < undisturbed + 0.08


def test_slow_image_processing_does_not_delay_the_odometry(rig, monkeypatch):
    """标记检测耗时大于图像间隔（处理器繁忙）时，里程计历史仍然是新鲜的."""
    sim, skills = rig
    undisturbed, images = _median_odom_age(sim, skills), []

    def slow_detection(*_args):
        images.append(1)
        sim.sleep(0.15)
        return []
    monkeypatch.setattr(visual_servo_ros.fd, 'detect_apriltags', slow_detection)
    sim.images_on = True
    sim.sleep(1.0)
    age = _median_odom_age(sim, skills)
    sim.images_on = False
    assert len(images) > 5
    assert age < undisturbed + 0.06         # 与图像处理同一线程时多出约 0.12 s


def test_arm_timing_does_not_need_the_skill_node(rig):
    """顺序调用时技能节点在等待动作期间不处理回调，机械臂客户端的计时仍按仿真时间前进."""
    sim, skills = rig
    with _blocked_skill_executor(skills):
        sim.sleep(0.3)
        t0 = skills.arm_controller._mark()[1]
        assert sim.wait(lambda: skills.arm_controller._mark()[1] - t0 > 0.4, 2.0)
