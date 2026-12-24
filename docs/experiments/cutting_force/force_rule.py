#!/usr/bin/env python3
"""
切削力规则的两处改正，逐步对照（第 12.6、12.7、13.2 节）.

  python3 force_rule.py [--jobs 3]      # → force_rule.csv、force_rule_cuts.csv
                                        #（3 进程约 80 min；已有的行不重算）
  python3 force_rule.py --clearance     # 接触判断的余量 → contact_clearance.csv（3 进程约 6 min）

原来的规则让切削力整体随进给方向变号，而且只看刀片的速度，不看它碰没碰到材料。rule 列：
- rotation：刀片的转向在一刀之内不变，进给反向时只有径向力的进给分量换到另一侧，切向力与它的力偶
  方向不变（plant_sim.CoupledCut 的 fixed_rotation）；
- contact：再加上接触的判断（plant_sim.SlotCut），刀片退回已切出的槽内时不受力，切深与下刀速度随
  底盘离墙的距离变化。切割力插件用的是这一规则。
其余条件与 friction_limit.py、hold_baselines.py 相同：联合规划，烧结砖，每次 16 刀横槽。原规则的结果
（before_ 各列，种子 1、2）取自它们存档的 friction_replay.csv、hold_baselines.csv、hold_gains.csv 与
plunge_oscillation.csv；速度低通 velocity_tau 的两组（tau）没有存档，在这里计算。

--clearance 说明接触判断的余量怎样取：先由已有带力运行的刀尖轨迹（20 Hz）估计 Gazebo 中刀片位置的
抖动，再在离线重放（mu0.3，种子 1）的接触判断中加上同样大小的抖动，比较不同余量下的受力。余量为零时
抖动使受力断续，平均值偏低；余量太大时，受力在没有切削的地方继续推动底盘，底盘来回跳动。
"""
import argparse
import csv
import glob
import gzip
import math
from multiprocessing import Pool
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..'))

import friction_limit as fl  # noqa: E402
import incut as ic  # noqa: E402
import plant_sim as ps  # noqa: E402

METRICS = ('peak_mean_mm', 'peak_max_mm', 'rms_mm', 'after_peak_max_mm', 'failed')
KEYS = ('rule', 'group', 'case', 'hold', 'omega_o', 'k_in_ratio', 'tau_s', 'seed')
FIELDS = (*KEYS, 'plunge_mean_mm', 'plunge_max_mm', 'cut_fast_max_mm', *METRICS,
          'peak_median_mm', 'vertical_peak_max_mm', 'limited_pct', 'mu_demand_max',
          'no_contact_pct',
          *(f'before_{m}' for m in METRICS))
FRICTION = [c for c in fl.CASES if c != 'separate']
MORE_SEEDS = ('mu0.3', 'mu0.3_blind', 'mu0.3_assume0.2')     # 按种子配对比较失效的次数
TAU = ps.VELOCITY_TAU
JOBS = ([('friction', c, 'DOB+FF', 40.0, 1.0, TAU, s) for s in range(1, 6) for c in FRICTION]
        + [('friction', c, 'DOB+FF', 40.0, 1.0, TAU, s) for s in range(6, 21) for c in MORE_SEEDS]
        + [('hold', 'separate', h, 40.0, 1.0, TAU, s) for h in ('P', 'PID', 'DOB', 'DOB+FF')
           for s in (1, 2)]
        + [('gain', 'mu0.3', 'DOB+FF', 30.0, 1.0, TAU, s) for s in range(1, 6)]
        + [('gain', 'separate', 'DOB+FF', 40.0, k, TAU, s) for k in (0.85, 0.7, 0.5)
           for s in (1, 2)]
        + [('tau', 'separate', 'DOB+FF', 40.0, 1.0, t, s) for t in (0.1, 0.5) for s in (1, 2)])
JOBS = [(rule, *j) for rule in ('rotation', 'contact') for j in JOBS]


def key(job):
    rule, group, case, name, omega, k_in, tau, seed = job
    return (rule, group, case, name, str(omega) if name.startswith('DOB') else '', str(k_in),
            str(tau), str(seed))


def replay(job):
    """按改正后的规则重放一面墙，并附上原规则的结果 → (一行, 逐刀记录)."""
    label = dict(zip(KEYS, key(job)))
    new, cuts = simulate(job, job[0])
    out = dict(label, **new)
    old = archived(job)
    if not old and label['group'] == 'tau':
        old = {k: v for k, v in simulate(job, 'feed')[0].items() if k in METRICS}
    out.update({f'before_{k}': v for k, v in old.items()})
    print({k: v for k, v in out.items() if v != ''}, flush=True)
    return out, [dict(x, **label) for x in cuts]


def simulate(job, rule):
    _, _, case, name, omega, k_in, tau, seed = job
    fixed = rule != 'feed'
    mu, hold_mu, feed = fl.CASES[case]
    jobs = ps.station_jobs(ic.load_plan('joint'), feed, ramp=ic.RAMP, fixed_rotation=fixed)
    kw = {} if name in ('P', 'PID') else dict(observer_bandwidth=omega)
    if hold_mu:
        kw.update(friction_force=hold_mu * ps.M * ps.cf.G, lever=fl.LEVER)
    hold, ff = ps.make_hold(name, **kw)
    base = dict(seed=seed, odom_period=0.0, arm_radius=ps.ARM_COM_RADIUS, drive_x=ps.DRIVE_X,
                com_x=ps.BODY_COM_X, alpha_max=ps.LIMITS['raised']['alpha_max'],
                k_lin=k_in * ps.K_IN, k_ang=k_in * ps.K_IN)
    plant = ps.ForcePlant(**base) if mu is None else fl.FrictionPlant(mu, **base)
    noise = ps.PluginInhomogeneity(seed)
    cut = (ps.SlotCut(noise, tau=tau) if rule == 'contact'
           else ps.CoupledCut(noise, tau=tau, fixed_rotation=fixed))
    rows, osc = [], []
    for rec in ps.simulate_wall(jobs, hold, cut, plant, ff):
        spans = ic.cut_spans(rec)
        rows += ic.cut_rows(rec['t'], rec['along'], rec['into'], spans)
        osc += fl.oscillation(*(np.asarray(rec[k]) for k in ('t', 'along', 'fx', 'fy', 'mz')),
                              spans)
    s = fl.summary(rows)
    peaks = [float(x['peak_mm']) for x in rows if x['orientation'] == 'h']
    a, b, _ = np.array(osc).T
    out = dict(plunge_mean_mm=round(a.mean(), 2), plunge_max_mm=round(a.max(), 2),
               cut_fast_max_mm=round(b.max(), 2), failed=sum(p > fl.FAILED for p in peaks),
               peak_median_mm=round(float(np.median(peaks)), 2),
               **{k: s[k] for k in (*METRICS[:4], 'vertical_peak_max_mm')})
    if rule == 'contact':
        out['no_contact_pct'] = round(100.0 * cut.idle / cut.steps, 2)
    if mu is not None:
        out.update(limited_pct=round(100.0 * plant.limited / plant.steps, 2),
                   mu_demand_max=round(plant.demand / (ps.M * ps.cf.G), 3))
    return out, rows


def read(name):
    with open(os.path.join(HERE, name), newline='') as f:
        return list(csv.DictReader(f))


def archived(job):
    """同一条件按原规则的结果；没有算过时为空."""
    _, group, case, name, omega, k_in, tau, seed = job
    if group == 'tau' and not os.path.exists(os.path.join(HERE, 'force_rule.csv')):
        return {}                               # 从头计算：原规则的结果由 replay() 现算
    if group == 'tau':
        r = [{k: x[f'before_{k}'] for k in METRICS} for x in read('force_rule.csv')
             if x['group'] == group and float(x['tau_s']) == tau and int(x['seed']) == seed]
        n = [x['failed'] for x in r]
    elif group == 'gain' and case == 'separate':
        r = [x for x in read('hold_gains.csv') if x['hold'] == name and int(x['seed']) == seed
             and (float(x['omega_o']), int(x['delay_steps']), float(x['k_in_ratio']))
             == (omega, 1, k_in)]
        n = ['']                                    # 该文件没有存逐刀数据
    elif case == 'mu0.3' and (seed > 2 or omega != 40.0):
        r = [x for x in read('plunge_oscillation.csv') if x['source'] == 'offline'
             and x['case'] == case and int(x['seed']) == seed
             and (float(x['omega_o']), int(x['delay_steps']), float(x['dead_ms']))
             == (omega, 1, 3.0)]
        n = [int(r[0]['failed'])] if r else []
    elif group == 'hold':
        r = [x for x in read('hold_baselines.csv') if x['hold'] == name
             and int(x['seed']) == seed and x['rule'] == 'follows feed']
        n = [0]
    else:
        r = [x for x in read('friction_replay.csv') if x['case'] == case
             and int(x['seed']) == seed]
        n = [sum(float(c['peak_mm']) > fl.FAILED for c in read('friction_replay_cuts.csv')
                 if c['case'] == case and int(c['seed']) == seed and c['orientation'] == 'h')]
    if not r:
        return {}
    return dict({k: r[0][k] for k in METRICS[:4] if k in r[0]}, failed=n[0])


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--clearance', action='store_true', help='只检查接触判断的余量')
    args = ap.parse_args()
    if args.clearance:
        return clearance_check(args.jobs)
    names = ('force_rule.csv', 'force_rule_cuts.csv')
    old = [read(n) if os.path.exists(os.path.join(HERE, n)) else [] for n in names]
    done = {tuple(r[k] for k in KEYS): (r, []) for r in old[0]}
    for c in old[1]:
        done[tuple(c[k] for k in KEYS)][1].append(c)
    with Pool(args.jobs) as pool:
        for row, cuts in pool.imap_unordered(replay, [j for j in JOBS if key(j) not in done],
                                             chunksize=1):
            done[tuple(row[k] for k in KEYS)] = row, cuts
    out = [done[key(j)] for j in JOBS]
    write(names[0], [r for r, _ in out], FIELDS)
    write(names[1], [c for _, cuts in out for c in cuts], (*KEYS, *fl.CUTS[3:]))


def jitter(run):
    """刀片位置的抖动（µm，逐刀）：取与进给垂直的方向，用二阶差分去掉缓慢的运动，折算成白噪声的标准差."""
    with gzip.open(os.path.join(run, 'tool_trace.csv.gz'), 'rt', newline='') as f:
        rows = list(csv.DictReader(f))
    cut = np.array([r['phase'] == 'cut' for r in rows], dtype=int)
    u, v = (np.array([float(r[k]) for r in rows]) for k in ('u', 'v'))
    out = {'along': [], 'height': []}
    for a, b in np.where(np.diff(np.r_[0, cut, 0]))[0].reshape(-1, 2):
        a, b = a + 40, b - 41                             # 去掉两端各 2 s 的起停
        if b - a < 40:
            continue
        horizontal = abs(u[b] - u[a]) > abs(v[b] - v[a])
        d = np.diff((v if horizontal else u)[a:b], 2)
        sigma = 1.4826 * np.median(np.abs(d - np.median(d))) / math.sqrt(6.0)
        out['height' if horizontal else 'along'].append(1e6 * sigma)
    return out


class JitterCut(ps.SlotCut):
    """接触判断所用的刀片位置叠加白噪声抖动：沿墙 sigma（米），高度方向 HEIGHT·sigma."""

    HEIGHT = 2.3

    def __init__(self, noise, sigma, seed, **kw):
        super().__init__(noise, **kw)
        self.sigma, self.rng = sigma, np.random.default_rng(seed)

    def engagement(self, depth, centre, theta, plant, p, dt):
        dy, dz = self.rng.normal(0.0, self.sigma, 2)
        return super().engagement(depth, centre, theta, plant,
                                  (p[0], p[1] + dy, p[2] + self.HEIGHT * dz), dt)


def clearance_run(job):
    """沿墙余量 along（mm）、抖动 sigma（µm）下重放一面墙 → 一行：匀速进给段的受力与逐刀峰值."""
    along, sigma = job
    jobs, hold, ff, plant = fl.setup('mu0.3', 1, True)
    cut = JitterCut(ps.PluginInhomogeneity(1), 1e-6 * sigma, 1,
                    clearance=(1e-3 * along, ps.SlotCut.CLEARANCE_UP))
    rows, force, idle = [], [], []
    for rec in ps.simulate_wall(jobs, hold, cut, plant, ff):
        spans = ic.cut_spans(rec)
        rows += ic.cut_rows(rec['t'], rec['along'], rec['into'], spans)
        for _, t0, t1, _ in spans:
            f = np.hypot(rec['fx'], rec['fy'])[(rec['t'] > t0 + 4.0) & (rec['t'] < t1 - 2.0)]
            if len(f):
                force.append(f.mean())
                idle.append(100.0 * np.mean(f == 0.0))
    s = fl.summary(rows)
    row = dict(clearance_mm=along, jitter_um=sigma, force_mean_n=round(float(np.mean(force)), 2),
               idle_mean_pct=round(float(np.mean(idle)), 1), idle_max_pct=round(max(idle), 1),
               peak_mean_mm=s['peak_mean_mm'], peak_max_mm=s['peak_max_mm'], rms_mm=s['rms_mm'])
    print(row, flush=True)
    return row


def clearance_check(jobs):
    runs = sorted(glob.glob(os.path.join(HERE, 'runs', '*_f5.5_joint_s1'))
                  + glob.glob(os.path.join(HERE, 'runs', 'mu*_joint_s[12]')))
    pooled = {'along': [], 'height': []}
    for run in runs:
        for k, x in jitter(run).items():
            pooled[k] += x
    for k, x in pooled.items():
        print(f'{k}: {len(x)} cuts in {len(runs)} runs, median {np.median(x):.1f} um, '
              f'5-95 % {np.percentile(x, 5):.1f}-{np.percentile(x, 95):.1f}, max {max(x):.1f}')
    with Pool(jobs) as pool:
        rows = pool.map(clearance_run, [(c, j) for c in (0.0, 0.02, 0.03, 0.05, 0.1)
                                        for j in (0.0, 4.0, 7.0)], chunksize=1)
    write('contact_clearance.csv', rows, list(rows[0]))


def write(name, rows, fields):
    with open(os.path.join(HERE, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, restval='', extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)


if __name__ == '__main__':
    main()
