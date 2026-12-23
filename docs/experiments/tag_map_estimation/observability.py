#!/usr/bin/env python3
"""
可观测性的数值检验（第 2.2 节）：测量对全部未知量的雅可比，其列秩与零空间（不依赖 ROS）.

  python3 observability.py            # → observability.csv，约 5 s

未知量 θ = (d, u, ψ, s, m_0, m_2, m_4, e, f)：初始的墙面相对状态、横移比例修正、三个标记的沿墙位置、
标记边长的比例误差 e 与相机焦距的比例误差 f，各情形取其中一部分，其余视为已知。边长偏差使 PnP 的
平移整体乘 (1 + e)；焦距偏差只使深度乘 (1 + f)，横向 = 像素坐标 × 深度 / 焦距，两处相消。运动方程与
测量方程直接用滤波器的实现
（WallEKF.predict、h_wall、h_tag），里程计增量当作已知输入，把一段运动中的全部测量按噪声加权后对 θ
作中心差分。奇异值小于最大值的 1e-7 记为零；零空间就是这组测量分辨不出的方向。σ 是把所有误差都当作
独立白噪声时的下界，只用来比较信息的强弱，不是实际精度（系统误差见第 5 节）。
"""
import csv
import math
import os

from common import HERE, np
from scr_arm_controller.wall_ekf import WallEKF

NAMES = ('d', 'u', 'psi', 's', 'm0', 'm2', 'm4', 'e', 'f')
# 每一列的单位：mm、mm、mrad、%、mm × 3、千分之一 × 2
UNIT = np.array([1e-3, 1e-3, 1e-3, 1e-2, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3])
TAGS = {'m0': 0.0, 'm2': 0.6, 'm4': 1.2}
S_TRUE, D = -0.028, 0.70
SIGMA_WALL = np.array([1.13e-3, 3.9e-3])      # 激光单帧：距离（米）、朝向（rad），noise_model.yaml
SIGMA_TAG = np.array([5e-3, 0.6e-3])          # 标记：深度、横向（米），滤波器所用的量级
VIEW = 0.38                                   # 标记可见的范围：|底盘 − 标记|（米），离墙 0.7 m
STEP = 0.01                                   # 每个周期的横移（米）


def strafe(a, b):
    """从 a 横移到 b（真实的沿墙位置）：每个周期的真实位移."""
    n = max(1, round(abs(b - a) / STEP))
    return [(b - a) / n] * n


def measure(theta, moves, see, start):
    """按运动方程推进，返回全部测量（按噪声加权）；see(k, u) 给出第 k 个周期用到的标记."""
    f = WallEKF(estimate_scale=True)
    f.reset(*theta[:3])
    f.x[3] = theta[3]
    out, u = [], start
    for k in range(len(moves) + 1):
        if k:
            # 里程计读数由真实位移反推，对所有 θ 相同：里程计是已知输入
            f.predict(0.0, -moves[k - 1] / (1.0 + S_TRUE), 0.0)
            u += moves[k - 1]
        out.append(f.h_wall(f.x[:3]) / SIGMA_WALL)
        for name in see(k, u):
            z = f.h_tag(f.x[:3], theta[NAMES.index(name)])
            out.append(z * (1.0 + theta[7]) * np.array([1.0 + theta[8], 1.0]) / SIGMA_TAG)
    return np.concatenate(out)


def theta_true(psi, start):
    return np.array([D, start, psi, S_TRUE, *TAGS.values(), 0.0, 0.0])


def jacobian(free, moves, see, psi, start):
    cols = [NAMES.index(n) for n in free]
    x = theta_true(psi, start)
    J = []
    for c in cols:
        h = np.zeros(len(x))
        h[c] = 1e-3 * UNIT[c]
        J.append((measure(x + h, moves, see, start) - measure(x - h, moves, see, start)) / 2e-3)
    return np.array(J).T                      # 每一列对应一个单位（mm、mrad、%、千分之一）


def in_view(names, only=None):
    """视野之内的标记；only 给出时只在这些周期使用（例如只在两端停着时）."""
    def see(k, u):
        return [n for n in names
                if abs(u - TAGS[n]) < VIEW and (only is None or k in only)]
    return see


WAIT = [0.0] * 30                             # 停 30 个周期
HALF = strafe(0.0, 0.3)
FULL = strafe(0.0, 1.2)
ENDS = set(range(31)) | set(range(30 + len(FULL), 61 + len(FULL)))
BACK = strafe(0.0, 0.8) + strafe(0.8, 0.0)
BACK_ENDS = set(range(31)) | set(range(30 + len(BACK), 61 + len(BACK)))
ROBOT = ('d', 'u', 'psi', 's')

THREE = in_view(tuple(TAGS))
PASS = WAIT + FULL + WAIT

# 名称，未知量，运动，使用标记的规则，朝向（度），起点（米）
CASES = [
    ('laser only, square to the wall', ROBOT, FULL, in_view(()), 0.0, 0.0),
    ('laser only, heading 0.5 deg', ROBOT, FULL, in_view(()), 0.5, 0.0),
    ('reference tag, standing still', ROBOT, WAIT, in_view(('m0',)), 0.0, 0.0),
    ('reference tag, strafing 0.3 m in view', ROBOT, HALF, in_view(('m0',)), 0.0, 0.0),
    ('reference tag at both ends of a round trip', ROBOT, WAIT + BACK + WAIT,
     in_view(('m0',), BACK_ENDS), 0.0, 0.0),
    ('two tags 0.6 m apart in one frame, standing still', ROBOT + ('m2',), WAIT,
     in_view(('m0', 'm2')), 0.0, 0.3),
    ('two tags 1.2 m apart, each seen standing still', ROBOT + ('m4',), PASS,
     in_view(('m0', 'm4'), ENDS), 0.0, 0.0),
    ('same, spacing measured', ROBOT, PASS, in_view(('m0', 'm4'), ENDS), 0.0, 0.0),
    ('same, tags also used while strafing in view', ROBOT + ('m4',), PASS,
     in_view(('m0', 'm4')), 0.0, 0.0),
    ('three tags, one pass, no tag fixed', ROBOT + ('m0', 'm2', 'm4'), PASS, THREE, 0.0, 0.0),
    ('three tags, one pass, reference fixed', ROBOT + ('m2', 'm4'), PASS, THREE, 0.0, 0.0),
    ('same, tag size unknown', ROBOT + ('m2', 'm4', 'e'), PASS, THREE, 0.0, 0.0),
    ('same, tag size and focal length unknown', ROBOT + ('m2', 'm4', 'e', 'f'), PASS, THREE,
     0.0, 0.0),
    ('same, spacing 0-4 measured', ROBOT + ('m2', 'e', 'f'), PASS, THREE, 0.0, 0.0),
]


def analyse(free, moves, see, psi_deg, start):
    J = jacobian(free, moves, see, math.radians(psi_deg), start)
    _, sv, Vt = np.linalg.svd(J, full_matrices=True)
    sv = np.concatenate([sv, np.zeros(len(free) - len(sv))])
    zero = sv < 1e-7 * sv[0]
    null = Vt[zero]
    # 参与零空间的未知量不可观测；其余的下界由伪逆给出
    lost = np.sqrt((null ** 2).sum(axis=0)) > 1e-4 if len(null) else np.zeros(len(free), bool)
    cov = np.linalg.pinv(J.T @ J, rcond=1e-14)
    sigma = [math.inf if x else math.sqrt(cov[i, i]) for i, x in enumerate(lost)]
    return int((~zero).sum()), null, sigma


def direction(free, v):
    """零空间向量写成可读的形式，最大的分量取 1（单位：mm、mrad、%、千分之一）."""
    v = v / v[np.argmax(np.abs(v))]
    return ' '.join(f'{n}:{x:+.3g}' for n, x in zip(free, v) if abs(x) > 1e-4)


def main():
    rows = []
    for name, free, moves, see, psi, start in CASES:
        rank, null, sigma = analyse(free, moves, see, psi, start)
        if len(null) > 1:                     # 多于一维时化成最简的基
            null = reduce_basis(null)
        row = {'case': name, 'heading_deg': psi, 'unknowns': len(free), 'rank': rank,
               'unobservable': ' | '.join(direction(free, v) for v in null)}
        row.update({f'sigma_{n}': '' for n in NAMES})
        row.update({f'sigma_{n}': 'inf' if math.isinf(s) else f'{s:.3g}'
                    for n, s in zip(free, sigma)})
        rows.append(row)
        print(f'{name:52s} {rank}/{len(free)}  {row["unobservable"]:44s} '
              + ' '.join(f'{n}={row["sigma_" + n]}' for n in free))
    with open(os.path.join(HERE, 'observability.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def reduce_basis(V):
    """行最简形：每个基向量尽量只含少数未知量."""
    V = V.copy()
    r = 0
    for c in range(V.shape[1]):
        p = r + int(np.argmax(np.abs(V[r:, c])))
        if abs(V[p, c]) < 1e-6:
            continue
        V[[r, p]] = V[[p, r]]
        V[r] /= V[r, c]
        for k in range(len(V)):
            if k != r:
                V[k] -= V[k, c] * V[r]
        r += 1
        if r == len(V):
            break
    return V


if __name__ == '__main__':
    main()
