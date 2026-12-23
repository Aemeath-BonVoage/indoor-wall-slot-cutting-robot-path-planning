#!/usr/bin/env python3
"""
底盘失去保持时，切割期间的监督在什么时候停下（离线，第 13.4 节）.

  python3 supervision_check.py [--jobs 3]      # → supervision_check.csv（3 进程约 5 min）

联合规划 11 站，烧结砖，5.5 mm/s，μ = 0.3，切削力用改正后的规则（第 12.7 节），保持控制律为扰动观测器
+ 70 % 前馈。运行时的监督 HoldSupervisor 逐周期处理里程计（50 Hz）与带噪声的激光（10 Hz；离墙距离
1.3 mm、朝向 0.26°，1σ），记录它停下时刀尖的真实偏移，与不停下时同一站的最大偏移对照。三种情形：

- slip：底盘换成会相对轮子滑移的 ContactPlant（plant:=wheels）。里程计看不到滑移，保持控制律不动作，
  只能由激光发现；每一站从零滑移开始；
- push：底盘不打滑，第 PUSH['cut'] 刀到达全切深 5 s 后被推一下（与 push_base.py 相同），应由里程计发现；
- rigid：对照，底盘不打滑也不被推，监督不应动作；记录激光与里程计之差的最大值。
"""
import argparse
import csv
import math
from multiprocessing import Pool
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import friction_limit as fl  # noqa: E402
import incut as ic  # noqa: E402
import plant_sim as ps  # noqa: E402
from scr_arm_controller.hold_supervision import HoldSupervisor  # noqa: E402

MU, SIGMA_D, SIGMA_PSI = 0.3, 1.3e-3, math.radians(0.26)
TIP_X = ps.PF.tool_tip(ps.cf.SLOT_DEPTH)[0]
PUSH = dict(cut=5, after=5.0, duration=0.4, force=-120.0)       # s、N（背离墙面），见 push_base.py
FIELDS = ('plant', 'seed', 'station', 'stopped', 'cut', 'feed_time_s', 'tip_along_mm',
          'tip_into_mm', 'heading_deg', 'unsupervised_max_mm', 'unseen_standoff_max_mm',
          'unseen_heading_max_deg')


class PushedCut(ps.SlotCut):
    """第 PUSH['cut'] 刀中另加一个短时外力（作用在底盘原点）."""

    def __init__(self, noise):
        super().__init__(noise)
        self.cuts, self.time = 0, None

    def step(self, tool, depth, theta, plant, dt, direction=0.0):
        fx, fy, mz = super().step(tool, depth, theta, plant, dt, direction)
        if depth <= 0.0:
            self.time = None
        elif depth >= 0.034:
            if self.time is None:
                self.cuts, self.time = self.cuts + 1, 0.0
            self.time += dt
            start = PUSH['after']
            if self.cuts == PUSH['cut'] and start <= self.time < start + PUSH['duration']:
                fx += PUSH['force']
        return fx, fy, mz


def supervise(rec, rng):
    """一站的记录 → (停下时的采样序号或 None, 各帧平均后的未反映量的最大值：距离 mm、朝向 °)."""
    s, worst = HoldSupervisor(0.05), np.zeros(2)
    t = rec['t']
    for k in range(int(np.searchsorted(t, rec['job'].traj.duration))):
        into, yaw = rec['odom_into'][k] * 1e-3, rec['odom_yaw'][k]
        along = (rec['along'][k] + rec['odom_error'][k]) * 1e-3
        offset = (into, -along - TIP_X * yaw, yaw)
        s.check_odometry(offset)
        if k % 5 == 0:                                                      # 激光 10 Hz
            s.check_wall(0.7 - rec['into'][k] * 1e-3 + rng.normal(0.0, SIGMA_D),
                         rec['yaw'][k] + rng.normal(0.0, SIGMA_PSI), offset)
        if s._start is not None:
            d = np.abs(np.mean(s._unseen, axis=0) - s._start)
            worst = np.maximum(worst, (d[0] * 1e3, math.degrees(d[1])))
        if s.fault:
            return k, worst
    return None, worst


def run(job):
    kind, seed = job
    jobs, hold, ff, plant = fl.setup('mu0.3', seed, True)
    if kind == 'slip':
        plant = ps.ContactPlant(mu=MU)
    rows, rng = [], np.random.default_rng(100 + seed)
    cut = (PushedCut if kind == 'push' else ps.SlotCut)(ps.PluginInhomogeneity(seed))
    for i, rec in enumerate(ps.simulate_wall(jobs, hold, cut, plant, ff)):
        k, worst = supervise(rec, rng)
        spans = [(a, b) for _, a, b, _ in ic.cut_spans(rec)]
        row = dict(plant=kind, seed=seed, station=i, stopped=int(k is not None),
                   unsupervised_max_mm=round(float(np.hypot(rec['along'],
                                                            rec['into']).max()), 1),
                   unseen_standoff_max_mm=round(worst[0], 2),
                   unseen_heading_max_deg=round(worst[1], 3))
        if k is not None:
            t = rec['t'][k]
            before = [j for j, (a, _) in enumerate(spans) if a <= t]
            row.update(cut=before[-1] if before else '',
                       feed_time_s=round(t - spans[before[-1]][0], 1) if before else '',
                       tip_along_mm=round(rec['along'][k], 1),
                       tip_into_mm=round(rec['into'][k], 1),
                       heading_deg=round(math.degrees(rec['yaw'][k]), 2))
        rows.append(row)
    print(kind, seed, [(r['station'], r['stopped'], r.get('feed_time_s'), r.get('tip_along_mm'),
                        r['unsupervised_max_mm'], r['unseen_heading_max_deg']) for r in rows],
          flush=True)
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--jobs', type=int, default=3)
    args = ap.parse_args()
    with Pool(args.jobs) as pool:
        out = pool.map(run, [(k, s) for k in ('slip', 'push', 'rigid') for s in (1, 2)],
                       chunksize=1)
    with open(os.path.join(HERE, 'supervision_check.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, restval='')
        w.writeheader()
        w.writerows(r for rows in out for r in rows)


if __name__ == '__main__':
    main()
