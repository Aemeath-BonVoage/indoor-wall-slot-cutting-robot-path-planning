#!/usr/bin/env python3
"""
驱动力与偏航力矩共用一个轮地摩擦上限时的整墙切割：离线重放与 Gazebo 对照（第 13 节）.

  python3 friction_limit.py --replay     # 离线重放 → friction_replay.csv、friction_replay_cuts.csv
                                         #（2 进程约 20 min）
  python3 friction_limit.py              # 汇总 Gazebo 运行并与重放对照 → friction_limit.csv、
                                         # friction_limit_cuts.csv、fig_friction_limit.png

此前的力控底盘分别限制驱动力（M·a_max）与偏航力矩（I_z·α_max），两者互不影响。实际上它们来自
同一组轮地接触：|F| + |M_z| / l ≤ μ·M·g，l = 0.386 m 为接地点到中心的距离（各向同性近似，与
cutting_force.static_margins 的 mu_locked 相同），超出时按比例缩小。底盘端对应启动参数
base_friction_mu，定点保持端对应 hold.friction_mu：控制律按同一上限缩小指令并停止积累扰动估计。

重放沿用第 12.4 节的耦合模型、实际时间表与材料不均匀性，只换底盘的限幅方式。blind 指
hold.friction_mu 不设，控制律仍按原来放宽的指令限幅工作；assume 指控制律假设的摩擦系数与地面
不同。离线结果先于 Gazebo 运行存档。
"""
import argparse
import csv
import glob
import math
from multiprocessing import Pool
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..'))

import gazebo_analysis as ga  # noqa: E402
import incut as ic  # noqa: E402
import plant_sim as ps  # noqa: E402
from plant_sim import cf  # noqa: E402

LEVER = ps.PF.contact_lever
CASES = {                    # 名称 → (底盘的 μ，保持假设的 μ，进给 m/s)；None 为不设
    'separate': (None, None, 0.0055),
    'mu0.6': (0.6, 0.6, 0.0055), 'mu0.3': (0.3, 0.3, 0.0055),
    'mu0.3_blind': (0.3, None, 0.0055), 'mu0.2': (0.2, 0.2, 0.0055),
    'mu0.6_f8.8': (0.6, 0.6, 0.0088), 'mu0.3_f8.8': (0.3, 0.3, 0.0088),
    # 摩擦系数估得不准：地面为 0.3，控制律按 0.35 / 0.4 / 0.6 工作，或保守地取 0.2
    'mu0.3_assume0.35': (0.3, 0.35, 0.0055), 'mu0.3_assume0.4': (0.3, 0.4, 0.0055),
    'mu0.3_assume0.6': (0.3, 0.6, 0.0055), 'mu0.3_assume0.2': (0.3, 0.2, 0.0055),
}
SEEDS = (1, 2)
FAILED = 100.0                           # 任一刀的峰值超过它（毫米）记为保持失效；图中截在此处
RUNS = {'separate': 'dobff_f5.5'}        # 名称 → runs/ 下的配置名；其余与名称相同（run_matrix.sh）
CUTS = ('source', 'case', 'seed', 'station', 'cut', 'orientation', 'peak_mm', 'rms_mm',
        'after_peak_mm', 'duration_s')
FIELDS = ('source', 'case', 'mu', 'hold_mu', 'feed_mm_s', 'seed', 'stations', 'cuts',
          'peak_mean_mm', 'peak_std_mm', 'peak_max_mm', 'rms_mm', 'after_peak_max_mm',
          'vertical_peak_max_mm', 'limited_pct', 'mu_demand_max', 'all_ok')


class FrictionPlant(ps.ForcePlant):
    """力控底盘，驱动力与力矩共用上限 μ·M·g（与 ScrMecanumBaseSystem 的 drive_mu 相同）."""

    def __init__(self, mu, **kw):
        super().__init__(**kw)
        self.limit = mu * ps.M * cf.G
        self.limited, self.steps, self.demand = 0, 0, 0.0

    def step(self, cmd, wrench, dt):
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        a = dt / (0.005 + dt)
        fv = [f + a * (v - f) for f, v in zip(self.fvel, self.vel)]
        f = math.hypot(ps.M * self.k_lin * (cmd[0] * c - cmd[1] * s - fv[0]),
                       ps.M * self.k_lin * (cmd[0] * s + cmd[1] * c - fv[1]))
        t = abs(ps.IZ * self.k_ang * (cmd[2] - fv[2]))
        demand = f + t / LEVER
        k = min(1.0, self.limit / max(demand, 1e-12))
        self.f_max, self.t_max = k * f, k * t
        self.steps, self.limited = self.steps + 1, self.limited + (k < 1.0)
        self.demand = max(self.demand, demand)
        super().step(cmd, wrench, dt)


def summary(rows, **label):
    """逐刀记录 → 一次运行的一行：横槽的峰值、均方根与切完 3 s 内的峰值，竖槽的最大峰值."""
    h = [x for x in rows if x['orientation'] == 'h']
    v = [float(x['peak_mm']) for x in rows if x['orientation'] == 'v']
    p = ic.pooled(h)
    return dict(label, cuts=len(h), peak_mean_mm=p['peak_mean_mm'], peak_std_mm=p['peak_std_mm'],
                peak_max_mm=round(max(float(x['peak_mm']) for x in h), 2), rms_mm=p['rms_mm'],
                after_peak_max_mm=p['after_peak_max_mm'], vertical_peak_max_mm=round(max(v), 2))


def replay(job):
    case, seed = job
    mu, hold_mu, feed = CASES[case]
    jobs = ps.station_jobs(ic.load_plan('joint'), feed, ramp=ic.RAMP)
    kw = dict(friction_force=hold_mu * ps.M * cf.G, lever=LEVER) if hold_mu else {}
    hold, ff = ps.make_hold('DOB+FF', **kw)
    base = dict(seed=seed, odom_period=0.0, arm_radius=ps.ARM_COM_RADIUS, drive_x=ps.DRIVE_X,
                com_x=ps.BODY_COM_X, alpha_max=ps.LIMITS['raised']['alpha_max'])
    plant = ps.ForcePlant(**base) if mu is None else FrictionPlant(mu, **base)
    rows = []
    cut = ps.CoupledCut(ps.PluginInhomogeneity(seed))
    for rec in ps.simulate_wall(jobs, hold, cut, plant, ff):
        rows += ic.cut_rows(rec['t'], rec['along'], rec['into'], ic.cut_spans(rec))
    out = summary(rows, source='offline', case=case, mu=mu or '', hold_mu=hold_mu or '',
                  feed_mm_s=1e3 * feed, seed=seed, stations=len(jobs))
    if mu is not None:
        out.update(limited_pct=round(100.0 * plant.limited / plant.steps, 2),
                   mu_demand_max=round(plant.demand / (ps.M * cf.G), 3))
    print(out, flush=True)
    return out, [dict(x, source='offline', case=case, seed=seed) for x in rows]


def write(name, rows, fields=FIELDS):
    with open(os.path.join(HERE, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, restval='', extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)


def read(name):
    with open(os.path.join(HERE, name), newline='') as f:
        return list(csv.DictReader(f))


def gazebo():
    """runs/ 下已有的对应运行 → (每次运行一行, 逐刀记录)；没有完成的运行只统计已切的部分."""
    rows, cuts = [], []
    for case, (mu, hold_mu, feed) in CASES.items():
        for d in sorted(glob.glob(os.path.join(HERE, 'runs',
                                               f'{RUNS.get(case, case)}_joint_s[0-9]'))):
            run = os.path.basename(d)
            if not glob.glob(os.path.join(d, 'tool_trace.csv*')):       # 还在进行的运行
                continue
            seed = ga.split_name(run)[2]
            c = [dict(x, case=case) for x in ic.gazebo_cuts(run)]
            path = os.path.join(d, 'summary.yaml')
            s = {}
            if os.path.exists(path):
                with open(path, encoding='utf-8') as f:
                    s = yaml.safe_load(f)
            rows.append(summary(c, source='gazebo', case=case, mu=mu or '', hold_mu=hold_mu or '',
                                feed_mm_s=1e3 * feed, seed=seed,
                                stations=s.get('stations_done', len({x['station'] for x in c})),
                                all_ok=int(bool(s.get('all_ok')))))
            cuts += c
    return rows, cuts


def figure(rows, cuts):
    """(a) 横槽逐刀峰值与中位数，超出的刀数写在上方；(b) 每次运行的均方根与切完后的最大瞬态."""
    import figstyle as fs
    label = {'separate': 'separate\nlimits', 'mu0.6': 'μ = 0.6', 'mu0.3': 'μ = 0.3',
             'mu0.3_assume0.2': 'μ = 0.3,\nassumed 0.2',
             'mu0.3_assume0.4': 'μ = 0.3,\nassumed 0.4', 'mu0.3_blind': 'μ = 0.3,\nunaware'}
    cases = [c for c in label if any(x['case'] == c for x in rows)]
    fig, ax = fs.subplots(1, 2, width='double', height=2.6)
    src = {'offline': (-0.17, fs.marker('alt3')), 'gazebo': (0.17, fs.marker('proposed'))}
    name = {'offline': 'offline replay', 'gazebo': 'Gazebo'}
    for j, c in enumerate(cases):
        for k, (dx, kw) in src.items():
            v = [float(x['peak_mm']) for x in cuts if x['case'] == c and x['source'] == k
                 and x['orientation'] == 'h']
            if v:
                spread = dx + np.linspace(-0.11, 0.11, len(v))
                ax[0].plot(j + spread, np.minimum(v, FAILED), label=name[k] if j == 0 else None,
                           **dict(kw, ms=2.2, mfc='none', mew=0.6))
                ax[0].plot([j + dx - 0.14, j + dx + 0.14], [np.median(v)] * 2, color=kw['color'],
                           lw=1.4)
                n = sum(x >= FAILED for x in v)
                if n:
                    ax[0].text(j + dx, 1.25 * FAILED, n, ha='center', va='bottom', fontsize=7,
                               color=kw['color'])
            sel = [x for x in rows if x['case'] == c and x['source'] == k]
            for key, filled in (('rms_mm', True), ('after_peak_max_mm', False)):
                ax[1].plot([j + dx] * len(sel), [min(float(x[key]), FAILED) for x in sel],
                           **dict(kw, ms=3.2, mfc=kw['color'] if filled else 'white'))
    for a in ax:
        a.set_yscale('log')
        fs.plain_log(a, 'y')
        a.set_xticks(range(len(cases)))
        a.set_xticklabels([label[c] for c in cases], fontsize=6.5)
        a.set_xlim(-0.5, len(cases) - 0.5)
        a.set_ylim(0.3, 2.2 * FAILED)
        a.axhline(FAILED, color=fs.color('reference'), lw=0.6, ls=':')
    ax[0].set_ylabel(fs.label('Peak tip deviation per horizontal cut', 'mm'))
    ax[0].legend(loc='lower left', ncol=2)
    ax[1].set_ylabel(fs.label('Tip deviation per run', 'mm'))
    fs.note(ax[1], 'filled: RMS in the cuts\nopen: largest within 3 s after a cut', x=0.98, y=0.16)
    fs.panel_labels(ax)
    fs.save(fig, os.path.join(HERE, 'fig_friction_limit.png'))


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--replay', action='store_true')
    ap.add_argument('--jobs', type=int, default=2)
    args = ap.parse_args()
    if args.replay:
        with Pool(args.jobs) as pool:
            out = pool.map(replay, [(c, s) for s in SEEDS for c in CASES], chunksize=1)
        order = list(CASES)
        out.sort(key=lambda x: (order.index(x[0]['case']), x[0]['seed']))
        write('friction_replay.csv', [x[0] for x in out])
        write('friction_replay_cuts.csv', [c for x in out for c in x[1]], CUTS)
        return
    rows, cuts = gazebo()
    rows = read('friction_replay.csv') + rows
    cuts = read('friction_replay_cuts.csv') + cuts
    write('friction_limit.csv', rows)
    write('friction_limit_cuts.csv', [c for c in cuts if c['source'] == 'gazebo'], CUTS)
    figure(rows, cuts)


if __name__ == '__main__':
    main()
