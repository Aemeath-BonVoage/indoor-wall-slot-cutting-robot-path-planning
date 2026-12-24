#!/usr/bin/env python3
"""
底盘失去保持时，切割期间的监督在什么时候停下（离线，第 13.4 节）.

  python3 supervision_check.py [--jobs 3]           # → supervision_check.csv（3 进程约 3 min）
  python3 supervision_check.py --door [--jobs 3]    # → supervision_door.csv（3 进程约 5 min）
  python3 supervision_check.py --gazebo             # runs/ 下已有的运行 → supervision_gazebo.csv

联合规划 11 站，烧结砖，5.5 mm/s，μ = 0.3，切削力用改正后的规则（第 12.7 节），保持控制律为扰动观测器
+ 70 % 前馈。运行时的监督 HoldSupervisor 逐周期处理里程计（50 Hz）与带噪声的激光（10 Hz；离墙距离
1.3 mm、朝向 0.26°，1σ），记录它停下时刀尖的真实偏移，与不停下时同一站的最大偏移对照。三种情形：

- slip：底盘换成会相对轮子滑移的 ContactPlant（plant:=wheels）。里程计看不到滑移，保持控制律不动作，
  只能由激光发现；每一站从零滑移开始；
- push：底盘不打滑，第 PUSH['cut'] 刀到达全切深 5 s 后被推一下（与 push_base.py 相同），应由里程计发现；
- rigid：对照，底盘不打滑也不被推，监督不应动作；记录激光与里程计之差的最大值。

--door：墙上有退进 recess 米的门扇，边缘在机器人左侧 edge 米处。底盘停住 60 s（监督不应动作）、以
3 mm/s 向后打滑、以 0.3°/s 转动三种情形，逐帧合成激光（10 mm 噪声，一圈 360 束），按执行时的做法选出
光束、拟合并监督（fit = fixed beams）；底盘停住时另按“每帧各自挑选内点”算一遍（per frame）作对照。

--gazebo：读取被推一下（push_contact）与轮子打滑（wheels_contact）的运行，中止过的停靠站每次到站一行：
停在哪一刀的哪一步、停下时与此后刀尖的真实位移（真值，以这次到站时的位姿为零）、重切是否完成。
"""
import argparse
import csv
import glob
from itertools import groupby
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
import station_metrics as sm  # noqa: E402
from scr_arm_controller.hold_supervision import HoldSupervisor  # noqa: E402
from scr_arm_controller.visual_servo import fit_wall, plane_beams  # noqa: E402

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


BEAMS = 360
DOORS = [(9.0, 0.0)] + [(e, r) for r in (0.02, 0.03, 0.05, 0.10, 2.0)
                        for e in (0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.45)]
MOTIONS = {'held': (0.0, 0.0), 'slip 3 mm/s': (0.003, 0.0), 'turn 0.3 deg/s': (0.0, 0.3)}
DOOR_FIELDS = ('edge_m', 'recess_m', 'motion', 'fit', 'cuts', 'stopped', 'delay_median_s',
               'change_max_mm', 'change_max_deg')


def watch_door(edge, recess, slip, turn, seed, fixed=True):
    """60 s 的切割，3 s 后开始打滑 → (停下的时刻（打滑开始后，秒）或 None, 平均后的最大变化 mm、°)."""
    rng, a = np.random.default_rng(seed), -math.pi + 2.0 * math.pi / BEAMS * np.arange(BEAMS)

    def scan(d, psi):
        c = np.maximum(np.cos(a + psi), 1e-3)
        r = np.where(d * np.tan(a + psi) > edge, d + recess, d) / c
        return np.where(c > 1e-3, r, np.inf) + rng.normal(0.0, 0.01, BEAMS)
    step, s, worst = 2.0 * math.pi / BEAMS, HoldSupervisor(0.05), np.zeros(2)
    beams = plane_beams([scan(0.7, 0.0) for _ in range(5)], -math.pi, step) if fixed else None
    for k in range(600):
        t = max(0.0, 0.1 * k - 3.0)
        w = fit_wall(scan(0.7 + slip * t, math.radians(turn) * t), -math.pi, step, beams=beams)
        if w is None:                       # 执行时同样跳过没有得到拟合的帧
            continue
        s.check_wall(w['distance'], -w['yaw_error'], (0.0, 0.0, 0.0))
        if s._start is not None:
            d = np.abs(np.mean(s._unseen, axis=0) - s._start)
            worst = np.maximum(worst, (1e3 * d[0], math.degrees(d[1])))
        if s.fault:
            return 0.1 * k - 3.0, worst
    return None, worst


def run_door(job):
    """一种门扇、一种运动 → 一行；边缘靠近正前方时剩下的光束最少，底盘停住的情形多算一些."""
    (edge, recess), motion, fit = job
    n = 6 if motion != 'held' else 60 if edge <= 0.10 else 16
    seed = 1000 * DOORS.index(job[0]) + 100 * list(MOTIONS).index(motion)
    out = [watch_door(edge, recess, *MOTIONS[motion], seed + i, fit == 'fixed beams')
           for i in range(n)]
    delay = [t for t, _ in out if t is not None]
    worst = np.max([w for _, w in out], axis=0)
    return dict(zip(DOOR_FIELDS, (
        edge if edge < 1.0 else '', recess if edge < 1.0 else '', motion, fit, n, len(delay),
        round(float(np.median(delay)), 1) if delay else '', *(round(float(w), 2) for w in worst))))


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--door', action='store_true', help='旁边有门扇时的误停与漏检')
    ap.add_argument('--gazebo', action='store_true', help='由 runs/ 下已有的运行整理中止的记录')
    args = ap.parse_args()
    if args.gazebo:
        rows = [r for c in ('push_contact', 'wheels_contact')
                for p in sorted(glob.glob(os.path.join(HERE, 'runs', f'{c}_joint_s[0-9]')))
                if os.path.exists(os.path.join(p, 'summary.yaml')) for r in recorded(p)]
        for r in rows:
            print(r)
        return write('supervision_gazebo.csv', RECORDED, rows)
    with Pool(args.jobs) as pool:
        if args.door:
            kinds = [(m, 'fixed beams') for m in MOTIONS] + [('held', 'per frame')]
            rows = pool.map(run_door, [(d, *k) for k in kinds for d in DOORS], chunksize=1)
            for m, fit in kinds:
                q = [r for r in rows if (r['motion'], r['fit']) == (m, fit)]
                n, cuts = (sum(r[k] for r in q) for k in ('stopped', 'cuts'))
                print(f'{m}, {fit}: stopped {n} of {cuts}, delay',
                      sorted({r['delay_median_s'] for r in q}, key=str),
                      'largest change', max(r['change_max_mm'] for r in q),
                      max(r['change_max_deg'] for r in q))
            return write('supervision_door.csv', DOOR_FIELDS, rows)
        out = pool.map(run, [(k, s) for k in ('slip', 'push', 'rigid') for s in (1, 2)],
                       chunksize=1)
    write('supervision_check.csv', FIELDS, [r for rows in out for r in rows])


REASONS = {'被推离': 'pushed away', '打滑': 'slip', '中断': 'no data'}
RECORDED = ('run', 'station', 'attempt', 'arrival_standoff_mm', 'stopped', 'reason', 'cut', 'step',
            'step_time_s', 'tip_along_mm', 'tip_into_mm', 'heading_deg', 'tip_max_mm')


def recorded(path):
    """一次运行 → 中止过的停靠站每次到站一行；step_time_s 从这一刀接触墙面（下刀）或进给开始算起."""
    trace = sm.read_csv(os.path.join(path, 'tool_trace.csv'))
    w = sm.read_csv(os.path.join(path, 'wrench.csv'))
    t_w = [float(x['t']) for x in w]
    engaged = [any(float(x[f'expected_{k}']) for k in ('fx', 'fy', 'mz')) for x in w]
    with open(os.path.join(path, 'task_layer.log'), encoding='utf-8') as f:
        faults = [next(v for k, v in REASONS.items() if k in line)
                  for line in f if '中止切割并退刀' in line]
    rows, attempts = [], {}
    for station, group in groupby(trace, key=lambda x: int(x['station'])):
        group = list(group)
        steps = [(k, list(g)) for k, g in groupby(group, key=lambda x: x['phase'])]
        names = [k for k, _ in steps]
        if station < 0 or 'move' not in names:
            continue
        first = steps[names.index('move')][1][0]
        t = np.array([float(x['t']) for x in group])
        u, d, yaw = (np.array([float(x[k]) - float(first[k]) for x in group])
                     for k in ('base_u', 'base_d', 'base_yaw'))
        along, into = 1e3 * (u - TIP_X * yaw), -1e3 * d
        attempts[station] = attempts.get(station, 0) + 1
        row = dict(run=os.path.basename(path), station=station, attempt=attempts[station],
                   arrival_standoff_mm=round(1e3 * (float(first['base_d']) - 0.7), 2), stopped=0)
        inside = np.isin([x['phase'] for x in group], ('move', 'cut'))
        # 退刀与重新测墙期间阶段为 idle；正常结束时这一段只有一两个样本
        last = steps[-1][1]
        if names[-1] == 'idle' and float(last[-1]['t']) - float(last[0]['t']) > 1.0:
            k = len(group) - len(last)
            cuts = names.count('cut')
            step, begin = 'feed', float(steps[-2][1][0]['t'])
            if names[-2] == 'move':
                step, cuts = 'plunge', cuts + 1
                j = int(np.searchsorted(t_w, t[k]))
                while j > 0 and not engaged[j]:
                    j -= 1
                while j > 0 and engaged[j]:
                    j -= 1
                begin = t_w[j]
            row.update(stopped=1, reason=faults.pop(0), cut=cuts, step=step,
                       step_time_s=round(t[k] - begin, 1), tip_along_mm=round(along[k], 1),
                       tip_into_mm=round(into[k], 1), heading_deg=round(math.degrees(yaw[k]), 2))
            inside[:] = True
        row['tip_max_mm'] = round(float(np.hypot(along, into)[inside].max()), 1)
        rows.append(row)
    assert not faults, faults
    stopped = {r['station'] for r in rows if r['stopped']}
    return [r for r in rows if r['station'] in stopped]


def write(name, fields, rows):
    with open(os.path.join(HERE, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, restval='')
        w.writeheader()
        w.writerows(rows)


if __name__ == '__main__':
    main()
