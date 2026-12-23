"""切割时对定点保持的监督：底盘被推开或打滑时，中止机械臂运动并退刀."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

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
    assert '打滑' in s.fault


def test_wall_already_skewed_at_the_start_is_no_slip():
    s = HoldSupervisor(0.05)
    assert scans(s, 100, np.random.default_rng(2), 0.705, math.radians(1.4)) is None


class FakeArm:
    """执行 100 个周期的轨迹；每个周期检查一次中止条件."""

    def __init__(self):
        self.should_abort = lambda: False
        self.cycles, self.moves = 0, []

    def follow_points(self):
        for self.cycles in range(1, 101):
            if self.should_abort():
                return False
        return True

    def wait_arm_state(self):
        return 0.0, [0.3, 0.02, 0.11, 1.57]

    def move_to_joints(self, joints, duration):
        self.moves.append(joints)
        return not self.should_abort()


def skills(offset, psi=lambda k: 0.0, limit=0.05):
    """只含切割所需部分的技能对象；offset、psi 为周期数的函数，每个周期一帧激光."""
    CuttingSkills = pytest.importorskip('scr_arm_controller.task_skills').CuttingSkills
    arm = FakeArm()
    sk = SimpleNamespace(
        arm_controller=arm, abort_requested=lambda: False, approach_joint3=-0.05,
        base_hold=SimpleNamespace(max_tip_error=limit, offset=lambda: offset(arm.cycles)),
        servo=SimpleNamespace(
            newest_scan=lambda: SimpleNamespace(k=arm.cycles),
            wall_in_base=lambda s: ({'distance': 0.7, 'yaw_error': -psi(s.k)}, None)),
        get_logger=lambda: SimpleNamespace(error=lambda _msg: None))
    for name in ('_cut_abort', 'withdraw_blade', 'hold_supervision', 'hold_fault'):
        setattr(sk, name, getattr(CuttingSkills, name).__get__(sk))
    return sk


def cut(sk):
    with sk.hold_supervision():
        return sk.arm_controller.follow_points()


@pytest.mark.parametrize('offset, psi, last_cycle, reason', [
    (lambda k: (0.0, 0.002 if k < 40 else 0.06, 0.0), lambda k: 0.0, 40, '60 mm'),
    (lambda k: HELD, lambda k: 0.0 if k < 40 else 0.1, 42, '打滑')])
def test_cut_is_stopped_and_the_blade_withdrawn(offset, psi, last_cycle, reason):
    sk = skills(offset, psi)
    assert not cut(sk)
    assert sk.arm_controller.cycles == last_cycle and reason in sk.hold_fault()
    # 只有伸缩轴退回，其余关节停在原处；监督只在切割期间有效
    assert sk.arm_controller.moves == [[0.3, 0.02, -0.05, 1.57]]
    assert not sk.arm_controller.should_abort()


@pytest.mark.parametrize('offset, limit', [
    (lambda k: (0.0, 0.04, 0.0), 0.05),     # 切削力消失后的瞬态仍在上限以内
    (lambda k: (0.0, 0.2, 0.0), 0.0),       # 上限为 0：不作监督
    (lambda k: None, 0.05)])                # 没有在保持
def test_cut_continues(offset, limit):
    sk = skills(offset, limit=limit)
    assert cut(sk) and sk.hold_fault() is None and sk.arm_controller.moves == []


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
