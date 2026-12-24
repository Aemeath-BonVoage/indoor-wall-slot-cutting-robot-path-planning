#!/usr/bin/env python3
"""
下刀段的自激振荡：描述函数预测，与离线重放、Gazebo 记录对照（第 12.6 节）.

  python3 limit_cycle.py [--jobs 3]     # → limit_cycle.csv、limit_cycle_traces.csv、
                                        #   fig_limit_cycle.png（3 进程约 3 min）
  python3 limit_cycle.py --gazebo       # 只重算 Gazebo 记录的部分并重画
  python3 limit_cycle.py --plot         # 只重画

下刀时沿槽线的名义进给为零，底盘的小幅摆动使刀片来回换向。原来的切削力规则让力整体随进给方向
变号，又经过 velocity_tau 的低通才跟上刀片的速度：摆动越小，等效斜率越大，回路越不稳定；摆动
增大，等效斜率下降，回路回到稳定。两者平衡处是一个稳定的极限环。刀片的转向在一刀之内不变，切向
力的方向不应随摆动反向；按转向不变计算时（fixed_rotation）受力在零进给处连续，没有极限环。

描述函数：进给为 A·sin φ 时，横向力与偏航力矩的一次谐波除以 A 就是等效斜率 N(A)，用它代替
plant_sim.force_slope 得到闭环矩阵，最大极点模 ρ(A) = 1 处的 A 即极限环的幅值，刀尖位移由该极点的
特征向量换算。下刀过程中切深与下刀速度在变，按 dA/dt = A·ln ρ(A, 切深, 下刀速度) / T 推进。
"""
import argparse
import csv
import glob
import math
from dataclasses import replace
from multiprocessing import Pool
import os
import sys

import numpy as np
from scipy.interpolate import RegularGridInterpolator
from scipy.optimize import brentq

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..'))

import friction_limit as fl  # noqa: E402
import gazebo_analysis as ga  # noqa: E402
import incut as ic  # noqa: E402
import plant_sim as ps  # noqa: E402
import station_metrics as sm  # noqa: E402
from plant_sim import cf  # noqa: E402

T = ps.T
BLADE = cf.BladeParams()
PHASE = (np.arange(240) + 0.5) * math.pi / 120
PLUNGE = 0.0025                                     # 下刀速度（m/s）
DESIGNS = {'DOB 40/1': ('DOB', dict(omega_o=40.0)), 'DOB 30/1': ('DOB', dict(omega_o=30.0)),
           'DOB 40/0': ('DOB', dict(omega_o=40.0, delay_steps=0)),
           'DOB 30/0': ('DOB', dict(omega_o=30.0, delay_steps=0)),
           'PID': ('PID', {}), 'P': ('P', {})}
GRID = np.arange(-17.0, 4.01, 0.25)                 # 相对进给开始的时刻（s）
SEEDS = (1, 2)
RULES = ('follows feed', 'fixed rotation')          # 描述函数用的切削力规则：原来的，转向不变
RECORDS = ('follows feed', 'slot contact')          # 重放与 Gazebo 的规则：原来的，两处都改正
FAST = 2.0                                          # 只看高于它的振荡模态（Hz）
FLOOR = 0.01                                        # 图 (c) 中小于它的幅值画在它上面（mm）


def wrench(feed, depth, plunge, gain=1.0, fixed_rotation=False):
    """横槽中进给为 feed（带符号，计划方向为正）时底盘受到的 (F_x, F_y, M_z)."""
    back = feed < 0.0
    blade = replace(BLADE, up_cut=False) if back and fixed_rotation else BLADE
    return np.array(cf.cut_wrench(blade, ps.PF, depth, abs(feed), 'horizontal', -1 if back else 1,
                                  plunge_rate=plunge, gain=gain).planar)


def equivalent_slope(amplitude, depth, plunge, gain=1.0, fixed_rotation=False):
    """进给为 A·sin φ 时 (F_x, F_y, M_z) 的一次谐波系数除以 A."""
    f = np.array([wrench(amplitude * math.sin(p), depth, plunge, gain, fixed_rotation)
                  for p in PHASE])
    return 2.0 / (len(PHASE) * amplitude) * (f * np.sin(PHASE)[:, None]).sum(axis=0)


def fast_pole(design, slope):
    """以给定的力斜率代入线性回路 → (快模态的极点, 刀尖位移与低通后进给的幅值比)."""
    name, kw = DESIGNS[design]
    original, ps.force_slope = ps.force_slope, lambda *a, **k: slope
    try:
        loop = ps.HoldLoop(name, feed=1e-3, **kw)
    finally:
        ps.force_slope = original
    w, v = np.linalg.eig(loop.matrix())
    k = [i for i in range(len(w)) if w[i].imag > 0 and np.angle(w[i]) > 2 * math.pi * FAST * T]
    if not k:
        return 0.0, 0.0
    i = max(k, key=lambda i: abs(w[i]))
    tip = v[0, i] + ps.PF.tool_tip(cf.SLOT_DEPTH)[0] * v[1, i]
    return w[i], abs(tip) / abs(v[ps.LIN_STATES.index('vf'), i])


def modulus(design, amplitude, depth=cf.SLOT_DEPTH, plunge=PLUNGE, gain=1.0, fixed_rotation=False):
    """进给振荡幅值为 amplitude（m/s）时快模态的极点模."""
    s = equivalent_slope(amplitude, depth, plunge, gain, fixed_rotation)
    return abs(fast_pole(design, s)[0])


def limit_cycle(design, depth, plunge=PLUNGE, gain=1.0, fixed_rotation=False):
    """稳定极限环：ρ(A) 由大于 1 穿到小于 1 处 → 幅值与频率；没有时返回 None."""
    def excess(x):
        return modulus(design, math.exp(x), depth, plunge, gain, fixed_rotation) - 1.0
    x = np.linspace(math.log(1e-5), math.log(0.2), 50)
    y = [excess(v) for v in x]
    k = [i for i in range(len(x) - 1) if y[i] > 0.0 >= y[i + 1]]
    if not k:
        return None
    a = math.exp(brentq(excess, x[k[-1]], x[k[-1] + 1]))
    z, ratio = fast_pole(design, equivalent_slope(a, depth, plunge, gain, fixed_rotation))
    return dict(feed_amplitude_mm_s=1e3 * a, tip_mm=1e3 * a * ratio,
                freq_hz=np.angle(z) / (2 * math.pi * T))


def envelope(design, gain=1.0):
    """幅值方程沿一次完整下刀的解：GRID 各时刻的刀尖振荡幅值（mm）."""
    amp = np.geomspace(2e-5, 0.3, 26)
    deps, rates = np.array([1, 4, 8, 14, 20, 25, 30, 35]) * 1e-3, np.array([0, 0.3, 1, 2.5]) * 1e-3
    rho, ratio = np.zeros((2, len(amp), len(deps), len(rates)))
    for i, a in enumerate(amp):
        for j, d in enumerate(deps):
            for k, v in enumerate(rates):
                z, r = fast_pole(design, equivalent_slope(a, d, v, gain))
                rho[i, j, k], ratio[i, j, k] = max(abs(z), 1e-3), r
    axes = (np.log(amp), deps, rates)
    growth = RegularGridInterpolator(axes, np.log(rho) / T)
    scale = RegularGridInterpolator(axes, ratio)
    job, a_cut = first_plunge()
    dt, x, out, rate = 0.02, math.log(1e-4), [], 0.0
    t = np.arange(GRID[0], GRID[-1] + dt / 2, dt)
    d = np.interp(t, np.arange(len(job.depth)) * 1e-3 - a_cut, job.depth)
    for k in range(len(t)):
        rate += dt / (ps.VELOCITY_TAU + dt) * ((d[k] - d[k - 1]) / dt if k else 0.0) \
            - dt / (ps.VELOCITY_TAU + dt) * rate
        p = (np.clip(x, *axes[0][[0, -1]]), np.clip(d[k], deps[0], deps[-1]),
             np.clip(rate, rates[0], rates[-1]))
        if d[k] > deps[0] and t[k] <= 0.0:
            x = float(np.clip(x + dt * float(growth(p)), *axes[0][[0, -1]]))
        out.append(1e3 * math.exp(x) * float(scale(p)) if d[k] > deps[0] and t[k] <= 0 else np.nan)
    return np.interp(GRID, t, out)


def first_plunge():
    """联合规划中一刀横槽的任务与进给开始时刻：各刀的下刀时间表相同."""
    job = ps.station_jobs(ic.load_plan('joint'), 0.0055, ramp=ic.RAMP)[1]
    return job, next(s.t0 for s in job.traj.segments if s.kind == 'cut')


def trace_amplitude(t, along, spans):
    """横槽各刀在 GRID 各时刻的快振荡幅值（mm）：1 s 窗内减去 0.2 s 平滑值后标准差的 √2 倍."""
    g = np.arange(t[0], t[-1], T)
    x = np.interp(g, t, along)
    fast = (x - ic.smooth(g, x)) ** 2
    c = np.insert(np.cumsum(fast), 0, 0.0)
    out = []
    for _, a, b, o in spans:
        if o != 'h':
            continue
        lo = np.searchsorted(g, a + GRID - 0.5)
        hi = np.searchsorted(g, a + GRID + 0.5)
        ok = (hi - lo) > 40
        out.append(np.where(ok, np.sqrt(2.0 * (c[hi] - c[lo]) / np.maximum(hi - lo, 1)), np.nan))
    return out


def replay(job):
    case, seed, omega, corrected = job
    jobs, hold, ff, plant = fl.setup(case, seed, corrected, observer_bandwidth=omega)
    cut = (ps.SlotCut if corrected else ps.CoupledCut)(ps.PluginInhomogeneity(seed))
    out = []
    for rec in ps.simulate_wall(jobs, hold, cut, plant, ff):
        out += trace_amplitude(rec['t'], rec['along'], ic.cut_spans(rec))
    return ('offline', RECORDS[corrected], omega), out


def gazebo():
    """扰动观测器加前馈的带力运行（摩擦上限已知或不设上限的各次）→ {(来源, 规则, ω_o): 各刀}."""
    out = {}
    for corrected, cases in ((False, ('dobff_f5.5', 'mu0.6', 'mu0.3')),
                             (True, ('dobff_contact',))):
        for c in cases:
            for d in sorted(glob.glob(os.path.join(HERE, 'runs', f'{c}_joint_s[0-9]'))):
                if not glob.glob(os.path.join(d, 'tool_trace.csv*')):
                    continue
                t, along = fl.tip_from_wrench(d)
                trace = sm.read_csv(os.path.join(d, 'tool_trace.csv'))
                tt = [float(x['t']) for x in trace]
                spans = [(st, tt[a], tt[b - 1], o) for st, a, b, o in sm.cut_runs(trace)]
                key = ('gazebo', RECORDS[corrected], 40.0)
                out.setdefault(key, []).extend(trace_amplitude(t, along, spans))
                print(ga.split_name(os.path.basename(d)), flush=True)
    return out


def write(name, rows):
    with open(os.path.join(HERE, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def predictions():
    rows = []
    grid = [(d, PLUNGE, 1.0) for d in (0.015, 0.02, 0.025, 0.03, 0.035)]
    grid += [(0.035, 0.0, 1.0)] + [(0.03, PLUNGE, g) for g in (0.75, 1.25, 1.5)]
    for design in DESIGNS:
        for fixed in (False, True):
            for depth, plunge, gain in grid:
                c = limit_cycle(design, depth, plunge, gain, fixed) or {}
                worst = max(modulus(design, a, depth, plunge, gain, fixed)
                            for a in np.geomspace(1e-5, 0.2, 25))
                rows.append(dict(rule=RULES[fixed], design=design, depth_mm=round(1e3 * depth, 1),
                                 plunge_mm_s=round(1e3 * plunge, 2), material_gain=gain,
                                 max_modulus=round(worst, 4),
                                 **{k: round(v, 2) for k, v in c.items()}))
    full = ('rule', 'design', 'depth_mm', 'plunge_mm_s', 'material_gain', 'max_modulus',
            'feed_amplitude_mm_s', 'tip_mm', 'freq_hz')
    return [{k: r.get(k, '') for k in full} for r in rows]


def study(jobs):
    """描述函数的幅值方程、离线重放与 Gazebo 记录的逐时刻振荡幅值 → limit_cycle_traces.csv."""
    runs = {}
    todo = [(case, s, w, corrected) for case, corrected, w in (
        ('mu0.6', False, 40.0), ('mu0.6', False, 30.0), ('mu0.3', True, 40.0)) for s in SEEDS]
    curves = [(w, g) for w in (40, 30) for g in (0.75, 1.0, 1.25)]
    with Pool(jobs) as pool:
        solved = pool.starmap_async(envelope, [(f'DOB {w}/1', g) for w, g in curves], chunksize=1)
        for key, amp in pool.imap(replay, todo):
            runs.setdefault(key, []).extend(amp)
        solved = solved.get()
    rows = quartiles(gazebo()) + quartiles(runs)
    for (omega, g), y in zip(curves, solved):
        rows += [dict(source='describing function', rule=RECORDS[0], omega_o=float(omega),
                      material_gain=g, cuts='', t_s=round(t, 2), q25_mm='',
                      median_mm=round(v, 3), q75_mm='') for t, v in zip(GRID, y) if np.isfinite(v)]
    return rows


def quartiles(runs):
    """{(来源, 规则, ω_o): 各刀的幅值} → 逐时刻的四分位."""
    rows = []
    for (src, rule, omega), amp in runs.items():
        q = np.nanpercentile(np.array(amp), (25, 50, 75), axis=0)
        rows += [dict(source=src, rule=rule, omega_o=omega, material_gain='', cuts=len(amp),
                      t_s=round(t, 2), q25_mm=round(q[0, i], 3), median_mm=round(q[1, i], 3),
                      q75_mm=round(q[2, i], 3)) for i, t in enumerate(GRID)
                 if np.isfinite(q[1, i])]
    return rows


def figure():
    """(a) 零进给附近的偏航力矩；(b) 快模态极点模随振荡幅值的变化；(c) 下刀过程中的振荡幅值."""
    import figstyle as fs
    fig, ax = fs.subplots(1, 3, width='double', height=2.45)
    v = np.concatenate([np.linspace(-6.0, -1e-3, 120), np.linspace(1e-3, 6.0, 120)])
    names = ('force follows the feed', 'fixed blade rotation')
    for fixed, role in ((False, 'baseline'), (True, 'proposed')):
        m = np.array([wrench(1e-3 * x, cf.SLOT_DEPTH, PLUNGE, 1.0, fixed)[2] for x in v])
        ax[0].plot(v, m, label=names[fixed], **fs.line(role))
        a = np.geomspace(0.5, 200.0, 60)
        ax[1].plot(a, [modulus('DOB 40/1', 1e-3 * x, fixed_rotation=fixed) for x in a],
                   label=names[fixed], **fs.line(role))
    c = limit_cycle('DOB 40/1', cf.SLOT_DEPTH)
    ax[1].plot(c['feed_amplitude_mm_s'], 1.0, **fs.marker('reference', ms=4))
    ax[1].annotate('limit cycle', (c['feed_amplitude_mm_s'], 1.0), xytext=(6, 8),
                   textcoords='offset points', fontsize=7)
    ax[1].axhline(1.0, color=fs.color('reference'), lw=0.6, zorder=0)
    ax[1].set_xscale('log')
    fs.plain_log(ax[1], 'x')
    ax[0].set_xlabel(fs.label('Instantaneous feed', 'mm/s'))
    ax[0].set_ylabel(fs.label('Yaw moment on the base', 'N·m'))
    ax[1].set_xlabel(fs.label('Amplitude of the feed oscillation', 'mm/s'))
    ax[1].set_ylabel('Modulus of the fast pole')
    ax[0].legend(loc='upper left')

    rows = read('limit_cycle_traces.csv')

    def series(source, rule, gain=''):
        x = [r for r in rows if r['source'] == source and r['rule'] == rule
             and float(r['omega_o']) == 40.0 and r['material_gain'] == str(gain)]
        return [np.array([float(r[k]) if r[k] else np.nan for r in x])
                for k in ('t_s', 'median_mm', 'q25_mm', 'q75_mm')]
    t, mid, _, _ = series('describing function', RECORDS[0], 1.0)
    low, high = (series('describing function', RECORDS[0], g)[1] for g in (0.75, 1.25))
    n = min(len(low), len(mid), len(high))
    ax[2].fill_between(t[:n], low[:n], high[:n], color=fs.color('reference'), alpha=0.12, lw=0)
    ax[2].plot(t, mid, label='describing function', **fs.line('reference'))
    for source, rule, role, name in (('offline', RECORDS[0], 'alt2', 'offline replay'),
                                     ('gazebo', RECORDS[0], 'baseline', 'Gazebo'),
                                     ('offline', RECORDS[1], 'alt4', 'offline, corrected'),
                                     ('gazebo', RECORDS[1], 'proposed', 'Gazebo, corrected')):
        t, mid, q1, q3 = series(source, rule)
        if not len(t):
            continue
        mid, q1, q3 = (np.maximum(q, FLOOR) for q in (mid, q1, q3))
        ax[2].plot(t, mid, label=name, **fs.line(role))
        if source == 'gazebo':
            ax[2].fill_between(t, q1, q3, color=fs.color(role), alpha=0.18, lw=0)
    ax[2].axvline(0.0, color=fs.color('reference'), lw=0.6)
    ax[2].set_yscale('log')
    ax[2].set_ylim(FLOOR / 25.0, 6.0)
    ax[2].set_yticks([0.01, 0.1, 1.0])
    fs.plain_log(ax[2], 'y')
    ax[2].minorticks_off()
    ax[2].set_xlabel(fs.label('Time relative to the start of the feed', 's'))
    ax[2].set_ylabel(fs.label('Fast oscillation of the tip', 'mm'))
    ax[2].legend(loc='lower left', fontsize=6.5)
    fs.panel_labels(ax, ['Force near zero feed', 'Loop with that force', 'Plunge and first cut'])
    fs.save(fig, os.path.join(HERE, 'fig_limit_cycle.png'))


def read(name):
    with open(os.path.join(HERE, name), newline='') as f:
        return list(csv.DictReader(f))


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--plot', action='store_true')
    ap.add_argument('--gazebo', action='store_true', help='只重算 Gazebo 记录的部分并重画')
    args = ap.parse_args()
    if args.gazebo:
        write('limit_cycle_traces.csv', quartiles(gazebo()) + [
            r for r in read('limit_cycle_traces.csv') if r['source'] != 'gazebo'])
    elif not args.plot:
        write('limit_cycle.csv', predictions())
        write('limit_cycle_traces.csv', study(args.jobs))
    figure()


if __name__ == '__main__':
    main()
