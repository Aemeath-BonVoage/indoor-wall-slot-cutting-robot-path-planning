"""visual_servo 纯算法单元测试（合成数据，已知真值）."""
import math

import numpy as np
import pytest

from scr_arm_controller import visual_servo as vs


def synth_scan(wall_dist, wall_yaw, noise=0.0, n=360, seed=0):
    """机器人在原点，墙面法向与 x 轴夹角 wall_yaw、垂直距离 wall_dist，生成 360 线激光."""
    rng = np.random.default_rng(seed)
    angle_min, inc = -math.pi, 2 * math.pi / n
    a = angle_min + inc * np.arange(n)
    cos_rel = np.cos(a - wall_yaw)
    with np.errstate(divide='ignore'):
        r = np.where(cos_rel > 1e-3, wall_dist / cos_rel, np.inf)
    r = r + rng.normal(0, noise, n)
    return r.tolist(), angle_min, inc


@pytest.mark.parametrize('dist,yaw',
                         [(0.7, 0.0), (1.0, math.radians(8)), (0.9, math.radians(-15))])
def test_fit_wall_recovers_plane(dist, yaw):
    r, amin, inc = synth_scan(dist, yaw, noise=0.01)
    w = vs.fit_wall(r, amin, inc)
    assert w is not None
    assert w['distance'] == pytest.approx(dist, abs=0.01)
    assert w['yaw_error'] == pytest.approx(yaw, abs=math.radians(0.5))


def test_fit_wall_rejects_outliers():
    r, amin, inc = synth_scan(0.8, 0.0, noise=0.005)
    r = list(r)
    r[180] = 0.3                     # 正前方一个障碍点
    r[183] = 0.35
    w = vs.fit_wall(r, amin, inc)
    assert w['distance'] == pytest.approx(0.8, abs=0.01)


@pytest.mark.parametrize('edge_deg', [-20.0, 5.0, 27.0])
def test_fit_wall_next_to_an_opening(edge_deg):
    """方位角 edge_deg 以左（逆时针侧）是洞口，洞口后方 2.5 m 处另有一面墙."""
    near, amin, inc = synth_scan(0.7, math.radians(3.0), noise=0.01)
    far, _, _ = synth_scan(3.2, math.radians(3.0), noise=0.01)
    edge = int(round((math.radians(edge_deg) - amin) / inc))
    w = vs.fit_wall(list(near[:edge]) + list(far[edge:]), amin, inc)
    expected = 0.7 if edge_deg > 0 else 3.2             # 占视场较大的一面
    assert w['distance'] == pytest.approx(expected, abs=0.02)
    assert w['yaw_error'] == pytest.approx(math.radians(3.0), abs=math.radians(1.0))
    assert w['rms'] < 0.02


def test_fit_wall_next_to_a_recessed_door():
    """门扇退进墙面 5 cm，占视场约四分之一：多数帧仍按墙面拟合."""
    d, yaw = [], []
    for seed in range(21):
        rng = np.random.default_rng(seed)
        a = -math.pi + 2 * math.pi / 360 * np.arange(360)
        depth = np.where(0.7 * np.tan(a) > 0.25, 0.75, 0.7)
        r = np.where(np.cos(a) > 0.05, depth / np.maximum(np.cos(a), 0.05), 10.0)
        w = vs.fit_wall(r + rng.normal(0.0, 0.01, 360), -math.pi, 2 * math.pi / 360)
        d.append(w['distance'])
        yaw.append(w['yaw_error'])
    assert abs(np.median(d) - 0.7) < 0.003 and abs(np.median(yaw)) < math.radians(0.5)


@pytest.mark.parametrize('noise', [0.003, 0.01, 0.02])
def test_fit_wall_residual_correlation_tells_one_plane_from_two(noise):
    """相邻光束残差的相关系数：单一平面约为 0，台阶高于噪声 2 倍时明显大于 0，与噪声大小无关."""
    rng, a = np.random.default_rng(5), -math.pi + 2 * math.pi / 360 * np.arange(360)
    front = np.where(np.abs(a) < math.radians(40), 0.7 / np.cos(a), 5.0)
    step = np.where((a > math.radians(12)) & (a < math.radians(40)), 2.5 * noise / np.cos(a), 0.0)

    def corr(ranges):
        return np.mean([vs.fit_wall(ranges + rng.normal(0.0, noise, 360), -math.pi,
                                    2 * math.pi / 360)['corr'] for _ in range(10)])
    assert abs(corr(front)) < 0.12
    assert corr(front + step) > 0.2


@pytest.mark.parametrize('recess', [0.10, 2.0])
def test_plane_beams_leave_out_the_door_and_the_edge(recess):
    a = -math.pi + 2 * math.pi / 360 * np.arange(360)
    door = 0.7 * np.tan(a) > 0.15
    r = np.where(np.cos(a) > 0.05,
                 np.where(door, 0.7 + recess, 0.7) / np.maximum(np.cos(a), 0.05), np.inf)
    for seed in range(5):
        rng = np.random.default_rng(seed)
        beams = vs.plane_beams([r + rng.normal(0.0, 0.01, 360) for _ in range(5)],
                               -math.pi, 2 * math.pi / 360)
        assert not (beams & door).any() and beams.sum() > 30
        assert not beams[np.flatnonzero(door & (np.cos(a) > 0.8))[0] - 1]   # 紧靠边缘的光束
        w = vs.fit_wall(r, -math.pi, 2 * math.pi / 360, beams=beams)
        assert w['distance'] == pytest.approx(0.7, abs=1e-6)
    assert vs.plane_beams([[np.inf] * 360], -math.pi, 2 * math.pi / 360) is None


def test_fit_wall_none_when_no_wall():
    w = vs.fit_wall([float('inf')] * 360, -math.pi, 2 * math.pi / 360)
    assert w is None


def test_detect_marker_center():
    img = np.zeros((480, 640, 3), np.uint8)
    img[200:230, 300:330] = (0, 255, 255)      # BGR 黄色
    det = vs.detect_marker(img)
    assert det is not None
    assert det['u'] == pytest.approx(314.5, abs=1.0)
    assert det['v'] == pytest.approx(214.5, abs=1.0)


def test_detect_marker_none_on_empty():
    assert vs.detect_marker(np.zeros((480, 640, 3), np.uint8)) is None


def test_ray_wall_intersection():
    # 光心在 (0, 0, 0.5)，墙面 x = 1.0，射线指向 (1, 0.1, 0.1) 方向
    d = np.array([1.0, 0.1, 0.1])
    p = vs.intersect_ray_wall(np.array([0.0, 0.0, 0.5]), d / np.linalg.norm(d), (1.0, 0.0), 1.0)
    assert p == pytest.approx([1.0, 0.1, 0.6])


def test_pixel_to_ray_center_is_optical_axis():
    assert vs.pixel_to_ray(320, 240, 381.4, 381.4, 320, 240) == pytest.approx([0, 0, 1])


def test_pbvs_command_directions():
    wall = {'yaw_error': math.radians(5), 'distance': 1.0, 'normal': (1.0, 0.0)}
    err = vs.pbvs_error((1.0, 0.2, 0.6), wall, desired_distance=0.7)
    assert err['normal'] == pytest.approx(0.3)
    assert err['lateral'] == pytest.approx(0.2)
    vx, vy, wz = vs.pbvs_command(err)
    assert vx > 0 and vy > 0 and wz > 0          # 前进、向左、逆时针
    assert math.hypot(vx, vy) <= 0.2 + 1e-9


def test_pbvs_closed_loop_converges():
    """简化运动学闭环：全向底盘按指令运动，误差应收敛到 1 mm 以内."""
    x, y, th = -0.4, 0.15, math.radians(10)     # 机器人在世界系中的位姿
    wall_x, marker = 1.0, np.array([1.0, 0.0])   # 墙面 x = 1.0，方块位于 (1.0, 0)
    dt = 0.1
    for _ in range(400):
        # 世界 → 机器人坐标系下的墙面与方块
        n_b = np.array([math.cos(-th), math.sin(-th)])
        dist = wall_x - x
        wall = {'yaw_error': math.atan2(n_b[1], n_b[0]), 'distance': dist, 'normal': tuple(n_b)}
        rel = marker - np.array([x, y])
        m_b = np.array([rel[0] * math.cos(th) + rel[1] * math.sin(th),
                        -rel[0] * math.sin(th) + rel[1] * math.cos(th)])
        err = vs.pbvs_error(m_b, wall, desired_distance=0.7)
        vx, vy, wz = vs.pbvs_command(err, pos_deadband=0.0005, ang_deadband=math.radians(0.05))
        x += (vx * math.cos(th) - vy * math.sin(th)) * dt
        y += (vx * math.sin(th) + vy * math.cos(th)) * dt
        th += wz * dt
    assert x == pytest.approx(0.3, abs=0.002)
    assert y == pytest.approx(0.0, abs=0.002)
    assert th == pytest.approx(0.0, abs=math.radians(0.2))
