"""技能服务器：定点保持的归属、刀片还在墙里时的处理、打滑之后沿墙位置未知时的到站结果."""
import math
import threading
import time
from types import SimpleNamespace

import pytest

skill_server = pytest.importorskip('scr_arm_controller.skill_server')


class FakeHold:
    """只记录保持的开始与解除."""

    def __init__(self):
        self.enabled, self.active, self.generation, self.released = True, False, 0, 0

    def hold(self):
        self.active, self.generation = True, self.generation + 1

    def release(self):
        self.active, self.released = False, self.released + 1

    def error(self):
        return (0.0, 0.0) if self.active else None


class Goal:
    """动作目标句柄中用到的部分."""

    def __init__(self, **request):
        self.request = SimpleNamespace(**request)
        self.is_cancel_requested, self.outcome = False, None

    def publish_feedback(self, _fb):
        pass

    def succeed(self):
        self.outcome = 'succeeded'

    def abort(self):
        self.outcome = 'aborted'

    def canceled(self):
        self.outcome = 'canceled'


@pytest.fixture
def server(monkeypatch):
    """不启动 ROS 节点的技能服务器；技能库换成记录调用的替身."""
    monkeypatch.setattr(skill_server.rclpy, 'ok', lambda: True)
    calls = []
    log = SimpleNamespace(info=calls.append, warn=calls.append, error=calls.append)

    def arm(joint1):
        calls.append(('retract', joint1))
        return True

    def strafe(u, **_kw):
        calls.append(('strafe', u))
        return True
    s = skill_server.SkillServer.__new__(skill_server.SkillServer)
    s.skills = SimpleNamespace(
        base_hold=FakeHold(), hold_base=True, servo_fault=None, distance_from_marker=0.7,
        clear_blade=lambda: True, move_arm_for_approach=arm, observe_before_strafe=lambda: True,
        strafe_to=strafe, abort_requested=lambda: False, stop_robot=lambda: None,
        set_phase=lambda *_a, **_kw: None, sim_now=time.monotonic, get_logger=lambda: log,
        estimator=SimpleNamespace(u_known=True, odom_since_fix=0.0,
                                  state=lambda: (0.7, 0.3, 0.0)))
    s.log, s.calls = log, calls
    s._motion_lock, s._motion_goal, s._hold_goal = threading.Lock(), None, None
    return s


def call(s, skill, goal):
    s._motion_lock.acquire()                # 由 _accept_motion 占用，_run_motion 结束时释放
    return getattr(s, skill)(goal)


STATION = dict(lateral_offset=0.3, standoff=0.0, station=4, max_speed=0.0, timeout=0.0)


def test_hold_left_by_a_station_ends_with_the_retraction(server):
    """到站、精对位之后保持仍在；收臂之后 Nav2 要移动底盘，不能再有别的节点发速度指令."""
    hold = server.skills.base_hold
    goal = Goal(**STATION)
    assert call(server, '_move_to_station', goal).success and hold.active
    assert call(server, '_retract_arm', Goal(lift=0.0)).success
    assert not hold.active and hold.released == 1


def test_hold_requested_by_a_client_survives_the_retraction(server):
    hold, goal = server.skills.base_hold, Goal()
    holding = threading.Thread(target=server._hold_base, args=(goal,))
    holding.start()
    for _ in range(100):
        if server._hold_goal is not None:
            break
        time.sleep(0.02)
    assert call(server, '_retract_arm', Goal(lift=0.0)).success and hold.active
    goal.is_cancel_requested = True
    holding.join(5.0)
    assert goal.outcome == 'canceled' and not hold.active and server._hold_goal is None


@pytest.mark.parametrize('skill, request_', [('_move_to_station', STATION),
                                             ('_retract_arm', dict(lift=0.0))])
def test_nothing_moves_while_the_blade_is_in_the_wall(server, skill, request_):
    server.skills.clear_blade = lambda: False
    goal = Goal(**request_)
    result = call(server, skill, goal)
    assert not result.success and goal.outcome == 'aborted'
    assert not [c for c in server.calls if isinstance(c, tuple)]
    assert not server._motion_lock.locked()


def test_station_is_refused_when_the_position_along_the_wall_is_unknown(server):
    server.skills.estimator.u_known = False
    result = call(server, '_move_to_station', Goal(**STATION))
    assert not result.success and 'unknown' in result.message
    assert not server.skills.base_hold.active


def test_exception_in_a_skill_without_a_message_field_is_a_failure(server):
    def broken(joint1):
        raise RuntimeError(f'joint1 = {joint1}')
    server.skills.move_arm_for_approach = broken
    goal = Goal(lift=0.0)
    assert not call(server, '_retract_arm', goal).success and goal.outcome == 'aborted'


def test_residual_of_a_converged_station_is_reported(server):
    result = call(server, '_move_to_station', Goal(**STATION))
    assert result.converged and result.message == 'converged'
    assert math.isclose(result.lateral_error, 0.0, abs_tol=1e-9)
