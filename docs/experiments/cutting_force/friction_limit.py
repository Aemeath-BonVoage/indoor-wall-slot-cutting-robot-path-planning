#!/usr/bin/env python3
"""
驱动力与偏航力矩共用一个轮地摩擦上限时的整墙切割：离线重放与 Gazebo 对照（第 13 节）.

  python3 friction_limit.py --replay     # 离线重放 → friction_replay.csv、friction_replay_cuts.csv
                                         #（2 进程约 20 min）
  python3 friction_limit.py              # 汇总 Gazebo 运行并与重放对照 → friction_limit.csv、
                                         # friction_limit_cuts.csv、fig_friction_limit.png
  python3 friction_limit.py --plunge     # 下刀末段的快振荡：Gazebo 记录与离线重放（换种子、回路延迟、
                                         # 观测器增益）→ plunge_oscillation.csv（3 进程约 4 min，
                                         # 已有的离线行不重算）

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
import station_metrics as sm  # noqa: E402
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
# 切削力规则改正之后的 Gazebo 运行（第 12.7 节）→ 对应的条件；离线结果在 force_rule.csv
CORRECTED = {'dobff_contact': 'mu0.3', 'blind_contact': 'mu0.3_blind'}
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


def setup(case, seed, fixed_rotation=False, name='DOB+FF', **gains):
    """→ (各站的机械臂任务, 控制律, 前馈, 底盘)."""
    mu, hold_mu, feed = CASES[case]
    jobs = ps.station_jobs(ic.load_plan('joint'), feed, ramp=ic.RAMP,
                           fixed_rotation=fixed_rotation)
    if hold_mu:
        gains.update(friction_force=hold_mu * ps.M * cf.G, lever=LEVER)
    hold, ff = ps.make_hold(name, **gains)
    base = dict(seed=seed, odom_period=0.0, arm_radius=ps.ARM_COM_RADIUS, drive_x=ps.DRIVE_X,
                com_x=ps.BODY_COM_X, alpha_max=ps.LIMITS['raised']['alpha_max'])
    return jobs, hold, ff, ps.ForcePlant(**base) if mu is None else FrictionPlant(mu, **base)


def replay(job):
    case, seed = job
    mu, hold_mu, feed = CASES[case]
    jobs, hold, ff, plant = setup(case, seed)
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


def oscillation(t, along, fx, fy, mz, spans):
    """
    横槽逐刀：下刀末段（进给开始前 5 s）与切割中快振荡的幅值（mm），以及下刀末段切削力要求的驱动力（N）.

    幅值取刀尖沿墙偏移减去 0.2 s 平滑值之后标准差的 √2 倍（等效正弦）。
    """
    def amplitude(a, b):
        g = np.arange(a - 0.3, b + 0.3, ic.T)
        x = np.interp(g, t, along)
        return math.sqrt(2.0) * np.std((x - ic.smooth(g, x))[(g >= a) & (g <= b)])
    need = np.hypot(fx, fy) + np.abs(mz) / LEVER
    return [(amplitude(a - 5.0, a - 0.1), amplitude(a, b),
             float(need[(t >= a - 5.0) & (t < a)].max())) for _, a, b, o in spans if o == 'h']


def oscillation_row(osc, peaks, **label):
    a, b, need = np.array(osc).T
    return dict(label, cuts=len(osc), plunge_mean_mm=round(a.mean(), 2),
                plunge_median_mm=round(float(np.median(a)), 2), plunge_max_mm=round(a.max(), 2),
                cut_mean_mm=round(b.mean(), 2), cut_max_mm=round(b.max(), 2),
                need_median_n=round(float(np.median(need)), 0), need_max_n=round(need.max(), 0),
                peak_mean_mm=round(float(np.mean(peaks)), 2), peak_max_mm=round(max(peaks), 2),
                failed=sum(p > FAILED for p in peaks))


def tip_from_wrench(run, columns=()):
    """
    一次运行的 wrench.csv → (t, 刀尖沿墙坐标 mm, 其余各列).

    位姿在世界系，采样约 50 Hz；沿墙坐标由 tool_trace.csv 的 base_u 作线性对应得到。
    """
    trace = sm.read_csv(os.path.join(run, 'tool_trace.csv'))
    w = sm.read_csv(os.path.join(run, 'wrench.csv'))
    col = {k: np.array([float(x[k]) for x in w])
           for k in ('t', 'base_x', 'base_y', 'base_yaw', *columns)}
    t = [float(x['t']) for x in trace]
    pose = np.c_[np.interp(t, col['t'], col['base_x']), np.interp(t, col['t'], col['base_y']),
                 np.ones(len(t))]
    k = np.linalg.lstsq(pose, [float(x['base_u']) for x in trace], rcond=None)[0]
    along = 1e3 * (k[0] * col['base_x'] + k[1] * col['base_y']
                   - sm.TIP_X * np.unwrap(col['base_yaw']))
    return (col['t'], along, *(col[c] for c in columns))


def plunge_gazebo():
    rows = []
    for case in (*CASES, *CORRECTED):
        for d in sorted(glob.glob(os.path.join(HERE, 'runs',
                                               f'{RUNS.get(case, case)}_joint_s[0-9]'))):
            if not glob.glob(os.path.join(d, 'tool_trace.csv*')):
                continue
            trace = sm.read_csv(os.path.join(d, 'tool_trace.csv'))
            t = [float(x['t']) for x in trace]
            spans = [(st, t[a], t[b - 1], o) for st, a, b, o in sm.cut_runs(trace)]
            run = os.path.basename(d)
            peaks = [float(x['peak_mm']) for x in ic.gazebo_cuts(run) if x['orientation'] == 'h']
            rows.append(oscillation_row(
                oscillation(*tip_from_wrench(d, ('fx', 'fy', 'mz')), spans), peaks,
                source='gazebo', case=case, seed=ga.split_name(run)[2]))
    return rows


def plunge_replay(job):
    case, seed, omega, steps, dead = job
    jobs, hold, ff, plant = setup(case, seed, observer_bandwidth=omega, delay_steps=steps)
    osc, peaks = [], []
    for rec in ps.simulate_wall(jobs, hold, ps.CoupledCut(ps.PluginInhomogeneity(seed)), plant,
                                ff, dead_time=dead * 1e-3):
        c = {k: np.asarray(rec[k]) for k in ('t', 'along', 'into', 'fx', 'fy', 'mz')}
        spans = ic.cut_spans(rec)
        osc += oscillation(c['t'], c['along'], c['fx'], c['fy'], c['mz'], spans)
        peaks += [float(x['peak_mm']) for x in ic.cut_rows(c['t'], c['along'], c['into'], spans)
                  if x['orientation'] == 'h']
    out = oscillation_row(osc, peaks, source='offline', case=case, seed=seed, omega_o=omega,
                          delay_steps=steps, dead_ms=dead)
    print(out, flush=True)
    return out


PLUNGE = ([('mu0.6', s, 40.0, 1, 3.0) for s in SEEDS]
          + [('mu0.3', s, w, n, 3.0) for w, n in ((40.0, 1), (30.0, 1), (40.0, 0), (30.0, 0))
             for s in range(1, 6)]
          + [('mu0.3', 2, w, 1, d) for w in (40.0, 30.0) for d in (2.0, 4.0)])
PLUNGE_FIELDS = ('source', 'case', 'seed', 'omega_o', 'delay_steps', 'dead_ms', 'cuts',
                 'plunge_mean_mm', 'plunge_median_mm', 'plunge_max_mm', 'cut_mean_mm',
                 'cut_max_mm', 'need_median_n', 'need_max_n', 'peak_mean_mm', 'peak_max_mm',
                 'failed')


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
    cases = {**CASES, **{k: CASES[v] for k, v in CORRECTED.items()}}
    for case, (mu, hold_mu, feed) in cases.items():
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


def figure(cuts, corrected):
    """横槽逐刀峰值与中位数，达到 FAILED 的刀数写在上方：(a) 原来的切削力规则；(b) 改正之后."""
    import figstyle as fs
    label = {'separate': 'separate\nlimits', 'mu0.6': 'μ = 0.6', 'mu0.3': 'μ = 0.3',
             **{f'mu0.3_assume{m}': f'μ = 0.3,\nassumed\n{m}' for m in (0.2, 0.35, 0.4, 0.6)},
             'mu0.3_blind': 'μ = 0.3,\nunaware', 'mu0.2': 'μ = 0.2'}
    measured = {CORRECTED.get(c['case'], c['case']) for c in cuts if c['source'] == 'gazebo'}
    old = [c for c in cuts if c['case'] in CASES]
    new = ([dict(c, source='offline') for c in corrected]
           + [dict(c, case=CORRECTED[c['case']]) for c in cuts if c['case'] in CORRECTED])
    fig, ax = fs.subplots(1, 2, width='double', height=2.7, gridspec_kw=dict(width_ratios=(5, 8)))
    src = {'offline': (-0.17, 'alt3', 'offline replay'), 'gazebo': (0.17, 'proposed', 'Gazebo')}
    for a, data, cases in ((ax[0], old, [c for c in label if c in measured]),
                           (ax[1], new, [c for c in label if c != 'separate'])):
        for k, (dx, role, name) in src.items():
            kw = fs.marker(role)
            for j, c in enumerate(cases):
                v = np.array([float(x['peak_mm']) for x in data if x['case'] == c
                              and x['source'] == k and x['orientation'] == 'h'])
                if not len(v):
                    continue
                a.plot(j + dx + np.linspace(-0.12, 0.12, len(v)), np.minimum(v, FAILED),
                       label=name, **dict(kw, ms=1.8, mfc='none', mew=0.5))
                a.plot([j + dx - 0.15, j + dx + 0.15], [np.median(v)] * 2, color=kw['color'],
                       lw=1.4)
                if (v >= FAILED).any():
                    a.text(j + dx, 1.2 * FAILED, f'{(v >= FAILED).sum()}/{len(v)}', ha='center',
                           va='bottom', fontsize=6.5, color=kw['color'])
        a.set_yscale('log')
        fs.plain_log(a, 'y')
        a.set_xticks(range(len(cases)))
        a.set_xticklabels([label[c] for c in cases], fontsize=6.5)
        a.set_xlim(-0.5, len(cases) - 0.5)
        a.set_ylim(0.8, 2.2 * FAILED)
        a.axhline(FAILED, color=fs.color('reference'), lw=0.6, ls=':')
        h = dict(zip(*a.get_legend_handles_labels()[::-1]))
        a.legend(h.values(), h.keys(), loc='upper left', bbox_to_anchor=(0.0, 0.84), fontsize=6.5)
    ax[0].set_ylabel(fs.label('Peak tip deviation per horizontal cut', 'mm'))
    fs.panel_labels(ax, ['Original force rule', 'Corrected force rule'])
    fs.save(fig, os.path.join(HERE, 'fig_friction_limit.png'))


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--replay', action='store_true')
    ap.add_argument('--plunge', action='store_true')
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
    if args.plunge:
        name, old = 'plunge_oscillation.csv', []
        if os.path.exists(os.path.join(HERE, name)):              # 已有的离线行不重算
            old = [r for r in read(name) if r['source'] == 'offline']
        done = {(r['case'], int(r['seed']), float(r['omega_o']), int(r['delay_steps']),
                 float(r['dead_ms'])) for r in old}
        with Pool(args.jobs) as pool:
            new = pool.map(plunge_replay, [p for p in PLUNGE if p not in done], chunksize=1)
        write(name, plunge_gazebo() + old + new, PLUNGE_FIELDS)
        return
    rows, cuts = gazebo()
    rows = read('friction_replay.csv') + rows
    cuts = read('friction_replay_cuts.csv') + cuts
    write('friction_limit.csv', rows)
    write('friction_limit_cuts.csv', [c for c in cuts if c['source'] == 'gazebo'], CUTS)
    figure(cuts, [c for c in read('force_rule_cuts.csv')
                  if c['rule'] == 'contact' and c['group'] == 'friction'
                  and int(c['seed']) <= 5])


if __name__ == '__main__':
    main()
