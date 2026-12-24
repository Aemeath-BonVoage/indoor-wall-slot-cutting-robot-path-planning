"""切割时对定点保持的监督：底盘被推开、打滑或测量中断时，中止机械臂运动并退刀."""
import math
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from scr_arm_controller import visual_servo as vs
from scr_arm_controller.hold_supervision import HoldSupervisor

HELD = (0.0, 0.0, 0.0)


@pytest.mark.parametrize('offset, fault', [
    ((0.0, 0.049, 0.0), False), ((0.0, 0.051, 0.0), True), ((0.051, 0.0, 0.0), True),
    ((0.0, 0.03, 0.02), False),             # 平移与偏航在刀尖处合成：30 + 14 mm
    ((0.0, 0.03, 0.04), True), ((0.0, 0.03, -0.04), False)])
def test_odometry_offset_is_projected_to_the_tool(offset, fault):
    s = HoldSupervisor(0.05)
    s.check_odometry(offset)
    assert (s.fault is not None) == fault


def scans(s, n, rng, distance=0.7, psi=0.0, offset=HELD):
    """送入 n 帧带噪声的墙面拟合（噪声与仿真激光相同），返回出现失效时的帧数."""
    for k in range(n):
        s.check_wall(distance + rng.normal(0.0, 0.0013),
                     psi + math.radians(rng.normal(0.0, 0.26)), offset)
        if s.fault:
            return k + 1
    return None


def test_laser_noise_and_motion_seen_by_the_odometry_are_no_slip():
    for seed in range(20):
        rng, s = np.random.default_rng(seed), HoldSupervisor(0.05)
        assert scans(s, 200, rng) is None
        # 底盘前移 30 mm、转 2°，里程计同样报告
        assert scans(s, 50, rng, 0.67, math.radians(2.0),
                     (0.03, 0.0, math.radians(2.0))) is None


def test_slip_is_found_by_the_laser():
    rng, s = np.random.default_rng(1), HoldSupervisor(0.05)
    assert scans(s, 50, rng) is None
    # 以 6 mrad/s 转动，里程计读数不变
    for k in range(200):
        s.check_wall(0.7, 0.0006 * k + math.radians(rng.normal(0.0, 0.26)), HELD)
        if s.fault:
            break
    assert 1.4 < math.degrees(0.0006 * k) < 2.1
    assert '打滑' in s.fault and s.slipped


def supervised_cut(seed, edge, recess, slip, n):
    """
    墙在正前方 0.7 m，左侧 edge 米以外是退进 recess 米的门扇；底盘以 slip（m/s）向后打滑.

    按执行时的做法选出光束并逐帧监督 n 帧（10 Hz）→ (监督对象, 停下时的帧数).
    """
    rng, a = np.random.default_rng(seed), -math.pi + 2 * math.pi / 360 * np.arange(360)

    def scan(d):
        with np.errstate(divide='ignore'):
            r = np.where(np.cos(a) > 1e-3,
                         np.where(d * np.tan(a) > edge, d + recess, d) / np.cos(a), np.inf)
        return r + rng.normal(0.0, 0.01, 360)
    step, s = 2 * math.pi / 360, HoldSupervisor(0.05)
    beams = vs.plane_beams([scan(0.7) for _ in range(5)], -math.pi, step)
    for k in range(n):
        w = vs.fit_wall(scan(0.7 + 0.1 * k * slip), -math.pi, step, beams=beams)
        s.check_wall(w['distance'], -w['yaw_error'], HELD)
        if s.fault:
            return s, k
    return s, None


@pytest.mark.parametrize('edge, recess', [
    (9.0, 0.05), (0.05, 0.10), (0.15, 0.05), (0.20, 0.05), (0.15, 0.03), (0.40, 0.05)])
def test_slip_check_next_to_a_door_leaf(edge, recess):
    for seed in range(4):
        s, stopped = supervised_cut(seed, edge, recess, 0.0, 600)
        assert s.fault is None, (seed, stopped)
    s, stopped = supervised_cut(9, edge, recess, 0.003, 100)
    assert s.slipped and 30 <= stopped <= 60       # 移动 10 mm 左右时停下


def test_missing_measurements_end_the_cut():
    s = HoldSupervisor(0.05, max_age=2.0)
    s.check_age(1.9, 1.9)
    assert s.fault is None
    s.check_age(0.0, 2.1)
    assert '激光' in s.fault and not s.slipped
    s = HoldSupervisor(0.05, max_age=2.0)
    s.check_age(2.1, 0.0)
    assert '里程计' in s.fault


def test_wall_already_skewed_at_the_start_is_no_slip():
    s = HoldSupervisor(0.05)
    assert scans(s, 100, np.random.default_rng(2), 0.705, math.radians(1.4)) is None


class FakeArm:
    """执行 100 个周期（每个 0.1 s）的轨迹；每个周期检查一次中止条件."""

    def __init__(self):
        self.should_abort = lambda: False
        self.cycles, self.moves, self.stuck, self.stopped = 0, [], False, None

    def follow_points(self):
        for self.cycles in range(1, 101):
            if self.should_abort():
                self.stopped = self.cycles
                return False
        return True

    def wait(self, _duration):
        self.cycles += 1

    def wait_arm_state(self):
        return 0.0, [0.3, 0.02, 0.11, 1.57]

    def move_to_joints(self, joints, duration):
        self.moves.append(joints)
        return not self.should_abort() and not self.stuck


def skills(offset, psi=lambda k: 0.0, limit=0.05, last_scan=1000, last_odom=1000):
    """只含切割所需部分的技能对象；offset、psi 为周期数的函数，每个周期一帧激光、一帧里程计."""
    CuttingSkills = pytest.importorskip('scr_arm_controller.task_skills').CuttingSkills
    arm = FakeArm()
    sk = SimpleNamespace(
        arm_controller=arm, abort_requested=lambda: False, approach_joint3=-0.05,
        sim_now=lambda: 0.1 * arm.cycles, sleep_sim=arm.wait,
        estimator=SimpleNamespace(u_known=True),
        align_cfg={'stale_odom_stop': 0.3, 'stale_wall_stop': 0.6, 'stale_abort': 2.0},
        blade_in_wall=False,
        servo=SimpleNamespace(
            plane_beams=lambda: None, newest_scan=lambda: scans_seen[min(arm.cycles, last_scan)],
            wall_in_base=lambda s, _beams: ({'distance': 0.7, 'yaw_error': -psi(s.k)}, None)),
        # 重新测量墙面时刀片应当已经退出
        measure_residual=lambda _u: sk.remeasured.append(sk.blade_in_wall), remeasured=[],
        get_logger=lambda: SimpleNamespace(error=lambda _msg: None,
                                           warn=lambda _msg, **_kw: None))
    scans_seen = [SimpleNamespace(k=k) for k in range(101)]
    sk.base_hold = FakeHold(limit, lambda: offset(min(arm.cycles, last_odom)),
                            lambda: 0.1 * min(arm.cycles, last_odom))
    for name in ('_cut_abort', 'withdraw_blade', 'clear_blade', 'hold_supervision', 'hold_fault',
                 'wait_base_stopped'):
        setattr(sk, name, getattr(CuttingSkills, name).__get__(sk))
    return sk


class FakeHold:
    """定点保持节点中监督用到的部分."""

    def __init__(self, max_tip_error, offset, stamp):
        self.max_tip_error, self.offset, self._stamp = max_tip_error, offset, stamp

    @property
    def stamp(self):
        return self._stamp()


def cut(sk):
    with sk.hold_supervision():
        return sk.arm_controller.follow_points()


@pytest.mark.parametrize('offset, psi, last_cycle, reason', [
    (lambda k: (0.0, 0.002 if k < 40 else 0.06, 0.0), lambda k: 0.0, 40, '60 mm'),
    (lambda k: HELD, lambda k: 0.0 if k < 40 else 0.1, 42, '打滑')])
def test_cut_is_stopped_and_the_blade_withdrawn(offset, psi, last_cycle, reason):
    sk = skills(offset, psi)
    assert not cut(sk)
    assert sk.arm_controller.stopped == last_cycle and reason in sk.hold_fault()
    # 只有伸缩轴退回，其余关节停在原处；监督只在切割期间有效
    assert sk.arm_controller.moves == [[0.3, 0.02, -0.05, 1.57]] and not sk.blade_in_wall
    assert not sk.arm_controller.should_abort()
    # 打滑之后里程计外推的沿墙位置作废；被推开时里程计看得到，仍然有效
    assert sk.estimator.u_known == ('打滑' not in reason)
    assert sk.remeasured == [False]


@pytest.mark.parametrize('lost, offset, psi, reason', [
    ('last_scan', lambda k: HELD, lambda k: 0.0 if k <= 40 else 0.1, '激光'),       # 随后打滑
    ('last_odom', lambda k: (0.0, 0.0 if k <= 40 else 0.2, 0.0), lambda k: 0.0, '里程计')])
def test_cut_ends_when_the_base_can_no_longer_be_watched(lost, offset, psi, reason):
    # 第 40 个周期起没有新数据，底盘随后离开保持点：最后一帧看不出来
    sk = skills(offset, psi, **{lost: 40})
    assert not cut(sk)
    assert 60 <= sk.arm_controller.stopped <= 62 and reason in sk.hold_fault()
    assert len(sk.arm_controller.moves) == 1
    # 里程计中断时偏差停在旧值上，不能当作底盘已经停稳：等满 10 s 才重新测墙
    assert (sk.arm_controller.cycles > 150) == (lost == 'last_odom')


@pytest.mark.parametrize('offset, measured_after', [
    (lambda k: max(0.0, 0.06 - 0.0015 * (k - 40)), 80),             # 被推开，4 s 后回到保持点
    (lambda k: 0.06 + 0.01 * (k % 2), 140)])                        # 一直停不下来：10 s 后不再等
def test_the_wall_is_measured_again_after_the_base_has_stopped(offset, measured_after):
    sk = skills(lambda k: (0.002 if k < 40 else offset(k), 0.0, 0.0))
    assert not cut(sk) and sk.arm_controller.stopped == 40
    assert sk.remeasured == [False]
    assert measured_after < sk.arm_controller.cycles <= measured_after + 6


def test_failed_withdrawal_is_repeated_before_anything_else_moves():
    sk = skills(lambda k: (0.0, 0.06, 0.0))
    sk.arm_controller.stuck = True
    assert not cut(sk)
    assert sk.blade_in_wall and not sk.clear_blade()
    sk.arm_controller.stuck = False
    assert sk.clear_blade() and not sk.blade_in_wall
    assert len(sk.arm_controller.moves) == 3
    assert sk.clear_blade() and len(sk.arm_controller.moves) == 3       # 已在墙外，不再移动


@pytest.mark.parametrize('offset, limit', [
    (lambda k: (0.0, 0.04, 0.0), 0.05),     # 切削力消失后的瞬态仍在上限以内
    (lambda k: (0.0, 0.2, 0.0), 0.0),       # 上限为 0：不作监督
    (lambda k: None, 0.05)])                # 没有在保持
def test_cut_continues(offset, limit):
    sk = skills(offset, limit=limit)
    assert cut(sk) and sk.hold_fault() is None and sk.arm_controller.moves == []
    assert sk.remeasured == []


def test_the_next_cut_starts_without_the_previous_fault():
    sk = skills(lambda k: (0.0, 0.06, 0.0))
    assert not cut(sk)
    sk.base_hold.offset = lambda: HELD
    assert cut(sk) and sk.hold_fault() is None


def test_a_cancelled_action_is_not_reported_as_a_hold_fault():
    sk = skills(lambda k: HELD)
    sk.abort_requested = lambda: sk.arm_controller.cycles >= 10
    assert not cut(sk)
    assert sk.hold_fault() is None and sk.arm_controller.moves == []
    # 取消之后机械臂停在原处，刀片可能还在槽里：下一个技能开始时才退刀
    assert sk.blade_in_wall


def test_the_last_cutting_state_after_a_stop_is_zero():
    """时间表在保持线程里发布，停止在动作线程里：停止之后不能再有一条非零切深."""
    reporter = pytest.importorskip('scr_arm_controller.task_skills').CutStateReporter
    depths, computing = [], threading.Event()

    def publisher(msg_type, topic, _depth):
        return SimpleNamespace(publish=(lambda m: depths.append(m.data))
                               if topic.endswith('engagement') else lambda _m: None)

    def state(_t):
        computing.set()
        time.sleep(0.05)                        # 停止请求在计算与发布之间到来
        return SimpleNamespace(depth=0.035)

    r = reporter(SimpleNamespace(node=SimpleNamespace(create_publisher=publisher),
                                 tick_callbacks=[]))
    r.start(SimpleNamespace(duration=10.0, state=state, direction=lambda _t: 1,
                            wrench=lambda _t: SimpleNamespace(planar=(0.0, 0.0, 0.0))), 0.0)
    tick = threading.Thread(target=r._tick, args=(1.0,))
    tick.start()
    assert computing.wait(5.0)
    r.stop()
    tick.join(5.0)
    assert depths[-1] == 0.0
    r._tick(2.0)
    assert depths[-1] == 0.0
