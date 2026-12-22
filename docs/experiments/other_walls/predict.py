#!/usr/bin/env python3
"""
换墙面验证的事前预测：每面墙的站点耗时与沿墙估计误差，在运行 Gazebo 之前存档.

  OPENBLAS_NUM_THREADS=1 python3 predict.py            # 3 个进程约 1.5 min，不需要 ROS
  OPENBLAS_NUM_THREADS=1 python3 predict.py --dt 0.05  # 估计周期的影响，只打印

耗时直接取规划文件中的预测（时间模型 traj_v1）。沿墙估计误差（到站残差测量结束时的
û − u）由 tag_map_estimation/wall_sim.py 的离线定位模型给出，配置与执行时的默认值相同：
三个标记、在线估计标记地图（先验取地图文件的 σ = 2 mm）、估计横移比例。

与该目录已有用法的两点区别：
1. 轨迹。新墙面没有录制数据，停靠站位置取自规划文件：精对位段沿用录制的两次运行，之后每次
   横移为加速度 0.15 m/s²、最高 0.1 m/s 的梯形速度，加 1.0 s 停稳、1.0 s 到站测量；切割期间
   估计器不运行。
2. 里程计误差。原模型给每次横移抽一个固定的比例误差，标准差由约 0.12 m 的横移拟合；新墙面
   有 1 m 以上的横移，不能这样外推。这里直接按仿真器的编码器误差模型
   （encoder_error_model.hpp）逐周期合成，参数取自 URDF，随机数独立抽取。
激光与标记的噪声仍取 noise_model.yaml（由 /clock 为 10 Hz 时的录制数据拟合）。

先用 11 站示例规划检查：同一组站点，录制轨迹 + 原噪声模型与合成轨迹 + 编码器模型的结果应当
一致（check 行）。

判据（运行前定下，不随结果修改）：
  耗时    每次运行各站耗时之和与预测相差不超过 2 %；
  误差    每次运行各站 |û − u| 的最大值落在预测的 5–95 % 区间内；
  所有运行都列入报告，包括失败的。
输出 predictions.csv（每面墙一行）、predictions_stations.csv（每站一行）。
"""
import argparse
import csv
import math
from multiprocessing import Pool
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tag_map_estimation'))
import wall_sim as ws  # noqa: E402
from common import MARKER_U_PLAN, relative_pose, TAG0_X, WALL_Y  # noqa: E402

ROLES = ('left', 'strafe', 'bearing', 'dense', 'outside', 'negotiated')
DT = 0.1                      # s，估计器周期（激光 10 Hz）
T_SCAN = 0.1                  # s，激光周期
SUB = 10                      # 每周期内编码器模型的积分步数
V_MAX, ACC = 0.10, 0.15       # m/s、m/s²（task_skills 的站间横移上限与制动减速度）
T_SETTLE, T_ARRIVE = 1.0, 1.0
STANDOFF = 0.70
FLOOR = 0.0005                # tag_map_floor 默认值
# 编码器误差模型：scr_robot_gazebo.urdf 的 MecanumBase 参数
R_WHEEL, K_WHEEL = 0.05, 0.29658 + 0.2469
SCALE = np.array([0.004, -0.003, 0.005, -0.006])
SLIP_SIGMA, SLIP_TAU, LATERAL_SLIP, YAW_SLIP = 0.02, 0.5, 0.03, 0.02
INV = np.array([[1, -1, -K_WHEEL], [1, 1, K_WHEEL], [1, 1, -K_WHEEL], [1, -1, K_WHEEL]]) / R_WHEEL
FWD = np.linalg.pinv(INV)


def strafe_profile(length):
    """横移 length（米，带符号）在每个周期末的位移，含停稳时间."""
    s = abs(length)
    t_acc = V_MAX / ACC
    if s >= V_MAX * t_acc:
        v, t_a, t_c = V_MAX, t_acc, (s - V_MAX * t_acc) / V_MAX
    else:
        v = math.sqrt(s * ACC)
        t_a, t_c = v / ACC, 0.0
    total = 2 * t_a + t_c
    n = max(int(math.ceil((total + T_SETTLE) / DT)), 1)
    t = np.minimum(np.arange(1, n + 1) * DT, total)
    x = np.where(t < t_a, 0.5 * ACC * t ** 2,
                 np.where(t < t_a + t_c, 0.5 * ACC * t_a ** 2 + v * (t - t_a),
                          s - 0.5 * ACC * (total - t) ** 2))
    return math.copysign(1.0, length) * x


def synthetic(base, stations_rel, t_cut=10.0):
    """由录制运行 base 的精对位段与停靠站位置（相对参考标记，米）合成一次作业的真值."""
    rec = ws.load_scenario(base)
    k_end = np.where(rec['align'])[0][-1] + 1
    d, u = list(rec['d'][:k_end]), list(rec['u'][:k_end])
    psi, t = list(rec['psi'][:k_end]), list(rec['t'][:k_end])
    seg, gap, align = [-1] * k_end, [False] * k_end, [True] * k_end
    ends = []

    def add(du_list, j):
        u0 = u[-1]
        for x in du_list:
            t.append(t[-1] + DT)
            u.append(u0 + x)
            d.append(STANDOFF)
            psi.append(0.0)
            seg.append(j)
            gap.append(False)
            align.append(False)

    for j, target in enumerate(stations_rel):
        add(strafe_profile(target - u[-1]), j)
        add(np.zeros(int(round(T_ARRIVE / DT))), -1)
        ends.append(len(t) - 1)
        if j + 1 < len(stations_rel):             # 切割：估计器停止，下一周期跨过整个切割
            add([0.0], -1)
            gap[-1] = True
            t[-1] += t_cut - DT
    t, d, u, psi = map(np.array, (t, d, u, psi))
    pose = np.column_stack([TAG0_X - u, d + WALL_Y, psi - math.pi / 2])
    inc = np.zeros((len(t), 3))
    for k in range(1, len(t)):
        inc[k] = relative_pose(pose[k - 1], pose[k])
    v = np.zeros(len(t))
    v[1:] = np.diff(u) / np.diff(t)
    return dict(name=base, t=t, d=d, u=u, psi=psi, inc=inc, seg=np.array(seg), gap=np.array(gap),
                v=v, n_seg=len(stations_rel), align=np.array(align), stations=ends,
                station_ids=list(range(len(ends))))


def encoder_odometry(scn, model, rng):
    """按仿真器的编码器误差模型，由真值增量合成里程计增量."""
    n = len(scn['t'])
    odom = np.zeros((n, 3))
    g = SLIP_SIGMA * rng.standard_normal(4)
    for k in range(1, n):
        dt = scn['t'][k] - scn['t'][k - 1]
        if scn['gap'][k]:                         # 定点保持：与原模型相同的拟合噪声
            odom[k] = scn['inc'][k]
            odom[k, 1] += model['hold_u'] * rng.standard_normal()
            odom[k, 2] += model['hold_psi'] * rng.standard_normal()
            g = SLIP_SIGMA * rng.standard_normal(4)
            continue
        dx, dy, dpsi = scn['inc'][k] / SUB
        w = INV @ np.array([dx, (1 + LATERAL_SLIP) * dy, (1 + YAW_SLIP) * dpsi])
        a = math.exp(-dt / SUB / SLIP_TAU)
        b = SLIP_SIGMA * math.sqrt(1 - a * a)
        for _ in range(SUB):
            g = a * g + b * rng.standard_normal(4)
            odom[k] += FWD @ (w * (1 + SCALE + g))
    return odom


def simulate(stations_rel, n, seed, model):
    """返回 n 次试验的 û − u（毫米，n × 站数）."""
    tags = ws.layouts()[3]
    scns = [synthetic(b, stations_rel) for b in ('default_s1', 'default_s2')]
    out = []
    for k in range(n):
        rng = np.random.default_rng(seed + k)
        scn = scns[k % 2]
        trial = ws.Trial(scn, model, rng, tags)
        trial.odom = encoder_odometry(scn, model, rng)
        if DT < T_SCAN:                           # 合成段：两次扫描之间的周期没有墙面测量
            k = np.arange(len(scn['t'])) - np.where(scn['align'])[0][-1] - 1
            trial.wall[(k >= 0) & (k % round(T_SCAN / DT) != 0)] = np.nan
        r = ws.run_pass(scn, trial, ws.make_map(tags), 'slam', True, prior_sigma=None,
                        map_floor=FLOOR)
        out.append(r['err'])
    return np.array(out) * 1e3


def recorded(n, seed, model):
    """对照：录制轨迹 + 原噪声模型（与 gazebo_predictions.py 的 slam_ok 相同，先验 2 mm）."""
    tags = ws.layouts()[3]
    out = []
    for k in range(n):
        rng = np.random.default_rng(seed + k)
        scn = ws.load_scenario(('default_s1', 'default_s2')[k % 2])
        r = ws.run_pass(scn, ws.Trial(scn, model, rng, tags), ws.make_map(tags), 'slam', True,
                        prior_sigma=None, map_floor=FLOOR)
        out.append(r['err'])
    return np.array(out) * 1e3


def summary(name, e, **extra):
    mx = np.abs(e).max(axis=1)
    return dict(name=name, n=len(e), stations=e.shape[1], **extra,
                run_max_mean_mm=mx.mean(), run_max_p5_mm=np.percentile(mx, 5),
                run_max_p95_mm=np.percentile(mx, 95), signed_mean_mm=e.mean(),
                rms_mm=math.sqrt((e ** 2).mean()))


def main():
    global DT
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('-n', type=int, default=200, help='每面墙的试验次数')
    ap.add_argument('-j', type=int, default=3, help='进程数')
    ap.add_argument('--dt', type=float, default=DT,
                    help='估计器周期（秒）；与默认值不同时只打印，不改写存档的预测')
    args = ap.parse_args()
    stored, DT = args.dt == DT, args.dt
    model = ws.load_model()
    rows, per = [], []
    rec = ws.load_scenario('default_s1')
    rel11 = [float(rec['u'][k]) for k in rec['stations']]
    plans = {}
    for role in ROLES:
        path = os.path.join(HERE, 'plans', role + '.yaml')
        if os.path.exists(path):
            with open(path) as f:
                plans[role] = yaml.safe_load(f)
    with Pool(args.j) as pool:                    # 试验的随机数只由种子决定，与进程数无关
        jobs = {'recorded': pool.apply_async(recorded, (args.n, 100, model)),
                'synthetic': pool.apply_async(simulate, (rel11, args.n, 100, model))}
        for role, plan in plans.items():
            rel = [s['u_c'] - MARKER_U_PLAN for s in plan['stations']]
            jobs[role] = pool.apply_async(simulate, (rel, args.n, 1000, model))
        errs = {k: j.get() for k, j in jobs.items()}
    for path in ('recorded', 'synthetic'):
        rows.append(summary(f'check: 11-station task, {path} path', errs[path]))
    for role, plan in plans.items():
        us, e = [s['u_c'] for s in plan['stations']], errs[role]
        p = plan['prediction']
        rows.append(summary(role, e, t_total_s=p['t_total'], t_move_s=p['t_move'],
                            t_cut_s=p['t_cut']))
        for j, u in enumerate(us):
            lo, hi = np.percentile(e[:, j], [2.5, 97.5])
            per.append(dict(wall=role, station=j, u_c=u, mean_mm=e[:, j].mean(),
                            std_mm=e[:, j].std(), p2_5_mm=lo, p97_5_mm=hi))
    for path, data in (('predictions.csv', rows), ('predictions_stations.csv', per)):
        if not stored:
            break
        cols = list(dict.fromkeys(c for r in data for c in r))
        with open(os.path.join(HERE, path), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=cols, restval='')
            w.writeheader()
            for r in data:
                w.writerow({c: (f'{v:.3f}' if isinstance(v, float) else v) for c, v in r.items()})
    for r in rows:
        print('  '.join(f'{c}={v:.2f}' if isinstance(v, float) else f'{v}' for c, v in r.items()))


if __name__ == '__main__':
    main()
