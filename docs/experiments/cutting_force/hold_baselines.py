#!/usr/bin/env python3
"""
定点保持的对照：比例、PI、PID、扰动观测器与锁住轮子（第 14 节）.

  python3 hold_baselines.py --replay     # 离线重放整面墙 → hold_baselines.csv、hold_baselines_cuts.csv
                                         #（3 进程约 10 min；已有的行不重算）
  python3 hold_baselines.py --gains      # 观测器的带宽、延迟拍数与速度环增益（第 12.3 节末）
                                         # → hold_gains.csv（3 进程约 8 min；已有的行不重算）
  python3 hold_baselines.py --materials  # 三种材料各按自己的进给上限切第一个有横槽的停靠站
                                         # → hold_materials.csv（3 进程约 0.5 min）
  python3 hold_baselines.py              # 与 Gazebo 运行对照 → hold_baselines_gazebo.csv、
                                         # hold_baselines_gazebo_cuts.csv、fig_hold_baselines.png

前五种控制律用第 12.4 节的重放（力控底盘、放宽的驱动限幅、材料不均匀性，规划 plan_joint，
烧结砖 5.5 mm/s），只换控制律。PI 与 PID 的增益按极点配置取默认值，没有为这一工况另外整定。
切削力用改正后的规则（刀片转向不变，碰到材料才有力，第 12.7 节），驱动力与偏航力矩共用 μ = 0.3 的
摩擦上限，控制律知道这一上限（第 13 节），与对应的 Gazebo 运行相同。rule 为 follows feed 的行是原来
的规则（两者各自限幅），fixed rotation 只改正转向，都留作对照；--gains 用原来的规则。

锁住轮子是另一种做法：切割时轮子不转（抱闸或驱动器的位置伺服），靠轮地静摩擦承受切削力，
没有反馈控制。力控底盘没有静摩擦，不能表示这种情况，所以另用 LockedPlant：每个轮沿辊子轴线
是一根刚度为 k 的弹簧（辊子胶面与轮地接触的切向变形），力超过 μ·N 时滑移，滑移后留下残余
位移；轮压随切削力的俯仰 / 侧倾力矩变化（竖槽的竖直分力约 16 N，对 299 N 的总重，没有计入）。
k 没有实测值，所以按 1e4–1e6 N/m 扫描。
"""
import argparse
import csv
import glob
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
from plant_sim import cf  # noqa: E402

FEED = 0.0055
SEEDS = (1, 2)
LAWS = ('P', 'PI', 'PID', 'DOB', 'DOB+FF')
STIFFNESS = (1e4, 3e4, 1e5, 1e6)         # N/m，每个轮沿辊子轴线
MU = (0.3, 0.6)
ZETA = 0.1                               # 横向平移模态的阻尼比（假设）
GAINS = ((40.0, 1), (30.0, 1), (40.0, 0), (30.0, 0))      # (ω_o rad/s, delay_steps)，首项为默认值
RULE = 'slot contact'
FIELDS = ('source', 'rule', 'hold', 'stiffness_n_m', 'mu', 'seed', 'cuts', 'peak_mean_mm',
          'peak_max_mm', 'rms_mm', 'after_peak_max_mm', 'vertical_peak_max_mm', 'slipping_pct',
          'mu_used_max')
CUTS = ('source', 'rule', 'hold', 'stiffness_n_m', 'mu', 'seed', 'station', 'cut',
        'orientation', 'peak_mm', 'rms_mm', 'after_peak_mm', 'duration_s')
GAZEBO = {'P': 'p_contact', 'PID': 'pid_contact', 'DOB': 'dob_contact', 'DOB+FF': 'dobff_contact'}


class LockedPlant:
    """轮子锁住的底盘：四个接地点各有一根沿辊子轴线的弹簧，超过 μ·N 时滑移."""

    POS, ROLLER = ps.ContactPlant.POS, ps.ContactPlant.ROLLER

    def __init__(self, k, mu, zeta=ZETA):
        self.k, self.mu = k, mu
        self.c = zeta * math.sqrt(2.0 * k * ps.M)     # 横向合刚度 2k、合阻尼 2c
        self.pose, self.vel = [0.0] * 3, [0.0] * 3
        self.odom = [0.0] * 3                         # 轮子不转，里程计没有读数
        self.z = [0.0] * 4                            # 各弹簧的变形（米）
        self.arm_pos, self.tool_z = 0.0, 0.55
        self.steps, self.slipping, self.mu_used = 0, 0, 0.0

    def step(self, cmd, wrench, dt):
        fx, fy, tz = wrench
        loads = cf.wheel_loads(cf.Wrench(fx=fx, fy=fy, mx=-self.tool_z * fy,
                                         my=self.tool_z * fx), ps.PF)
        vx, vy, wz = self.vel
        slip = False
        for i, ((px, py), (rx, ry)) in enumerate(zip(self.POS, self.ROLLER)):
            v = (vx - wz * py) * rx + (vy + wz * px) * ry
            lim = self.mu * max(loads[i], 0.0)
            z = self.z[i] + v * dt
            f = -(self.k * z + self.c * v)
            if abs(f) > lim:
                f = math.copysign(lim, f)
                z = -(f + self.c * v) / self.k        # 弹簧只留下摩擦力能维持的变形
                slip = True
            self.z[i] = z
            self.mu_used = max(self.mu_used, abs(f) / max(loads[i], 1e-9))
            fx, fy, tz = fx + f * rx, fy + f * ry, tz + f * (px * ry - py * rx)
        self.steps, self.slipping = self.steps + 1, self.slipping + slip
        self.vel = [vx + dt * fx / ps.M, vy + dt * fy / ps.M, wz + dt * tz / ps.IZ]
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        self.pose = [self.pose[0] + dt * (c * self.vel[0] - s * self.vel[1]),
                     self.pose[1] + dt * (s * self.vel[0] + c * self.vel[1]),
                     self.pose[2] + dt * self.vel[2]]


class Cut(ps.SlotCut):
    """与 SlotCut 相同，另把刀具高度告诉底盘（用来算轮压）."""

    def step(self, tool, depth, theta, plant, dt, direction=0.0):
        plant.tool_z = tool[2]
        return super().step(tool, depth, theta, plant, dt, direction)


def replay(case):
    name, k, mu, seed = case
    label = dict(source='offline', rule=RULE, hold=name, stiffness_n_m=f'{k:.0f}' if k else '',
                 mu=mu, seed=seed)
    locked = name == 'locked'
    jobs, hold, ff, plant = fl.setup('mu0.3', seed, True, 'P' if locked else name)
    cut = (Cut if locked else ps.SlotCut)(ps.PluginInhomogeneity(seed), arm_motion=not locked)
    if locked:
        plant = LockedPlant(k, mu)
    rows = []
    for rec in ps.simulate_wall(jobs, hold, cut, plant, ff):
        rows += ic.cut_rows(rec['t'], rec['along'], rec['into'], ic.cut_spans(rec))
    out = summary(rows, **label)
    if locked:
        out.update(slipping_pct=round(100.0 * plant.slipping / plant.steps, 3),
                   mu_used_max=round(plant.mu_used, 3))
    print(out, flush=True)
    return out, [dict(x, **label) for x in rows]


def gains_key(row):
    return (row['hold'], float(row['omega_o']), int(row['delay_steps']),
            float(row['k_in_ratio']), int(row['seed']))


def case_key(case):
    name, (omega_o, steps), k_in, seed = case
    return name, omega_o, steps, k_in, seed


def replay_gains(case):
    """换观测器的带宽与延迟拍数重放整面墙；k_in 为真实速度环增益与标称值之比."""
    name, (omega_o, steps), k_in, seed = case
    kw = {} if name == 'P' else dict(observer_bandwidth=omega_o, delay_steps=steps)
    hold, ff = ps.make_hold(name, **kw)
    plant = ps.gazebo_plant(seed=seed, k_lin=k_in * ps.K_IN, k_ang=k_in * ps.K_IN)
    jobs = ps.station_jobs(ic.load_plan('joint'), FEED, ramp=ic.RAMP)
    rows = []
    for rec in ps.simulate_wall(jobs, hold, ps.CoupledCut(ps.PluginInhomogeneity(seed)), plant,
                                ff):
        rows += ic.cut_rows(rec['t'], rec['along'], rec['into'], ic.cut_spans(rec))
    out = summary(rows, hold=name, omega_o=omega_o, delay_steps=steps, k_in_ratio=k_in, seed=seed)
    print(out, flush=True)
    return out


def replay_material(case):
    """一种材料按静力学进给上限（第 11 节）切一站；force_free_pct：匀速进给期间刀片不受力的时间占比."""
    material, name, k = case
    blade = cf.BladeParams.for_material(material)
    feed = cf.feed_limit(blade, power_fraction=0.67, mu=0.3, friction_margin=1.5).feed
    plunge = cf.max_plunge_rate(blade, cf.SLOT_DEPTH, 0.67 * blade.spindle_power)
    jobs = ps.station_jobs(ic.load_plan('joint'), feed, plunge=plunge, ramp=ic.RAMP,
                           fixed_rotation=True)
    job = next(j for j in jobs if any(s.kind == 'cut' and abs(s.q1[1] - s.q0[1]) > ic.MIN_LENGTH
                                      for s in j.traj.segments))
    _, hold, _, plant = fl.setup('mu0.3', 1, True, 'P' if k else name)
    cut = (Cut if k else ps.SlotCut)(ps.PluginInhomogeneity(1), blade=blade, arm_motion=not k)
    if k:
        plant = LockedPlant(k, 0.3)
    rec, = ps.simulate_wall([job], hold, cut, plant)
    spans = [sp for sp in ic.cut_spans(rec) if sp[3] == 'h']
    cuts = [x for x in ic.cut_rows(rec['t'], rec['along'], rec['into'], ic.cut_spans(rec))
            if x['orientation'] == 'h']
    steady = np.zeros(len(rec['t']), bool)
    for _, t0, t1, _ in spans:          # 去掉进给建立与减速（短的一刀各去掉四分之一）
        edge = min(1.5 * ic.RAMP, 0.25 * (t1 - t0))
        steady |= (rec['t'] > t0 + edge) & (rec['t'] < t1 - edge)
    free = (rec['fx'] == 0.0) & (rec['fy'] == 0.0)
    out = dict(material=material, feed_mm_s=round(1e3 * feed, 2),
               plunge_mm_s=round(1e3 * plunge, 2), hold=name,
               stiffness_n_m=f'{k:.0f}' if k else '', mu=0.3, seed=1, cuts=len(cuts),
               peak_max_mm=round(max(float(x['peak_mm']) for x in cuts), 2),
               rms_mm=ic.pooled(cuts)['rms_mm'],
               force_free_pct=round(100.0 * free[steady].mean(), 1),
               mz_mean_n_m=round(np.abs(rec['mz'][steady]).mean(), 2))
    print(out, flush=True)
    return out


def summary(rows, **label):
    h = [x for x in rows if x['orientation'] == 'h']
    v = [float(x['peak_mm']) for x in rows if x['orientation'] == 'v']
    p = ic.pooled(h)
    return dict(label, cuts=len(h), peak_mean_mm=p['peak_mean_mm'],
                peak_max_mm=round(max(float(x['peak_mm']) for x in h), 2), rms_mm=p['rms_mm'],
                after_peak_max_mm=p['after_peak_max_mm'], vertical_peak_max_mm=round(max(v), 2))


def gazebo():
    """runs/ 下对应的整墙运行 → (每次运行一行, 逐刀记录)."""
    rows, cuts = [], []
    for name, cfg in GAZEBO.items():
        for d in sorted(glob.glob(os.path.join(HERE, 'runs', f'{cfg}_joint_s[0-9]'))):
            if not os.path.exists(os.path.join(d, 'summary.yaml')):
                continue
            label = dict(source='gazebo', rule=RULE, hold=name, mu=0.3, seed=int(d[-1]))
            c = ic.gazebo_cuts(os.path.basename(d))
            if {x['orientation'] for x in c} != {'h', 'v'}:     # 横槽、竖槽都没有切完：不参与比较
                continue
            rows.append(summary(c, **label))
            cuts += [dict(x, **label) for x in c]
    return rows, cuts


def figure(rows, cuts):
    """(a) 五种控制律的横槽逐刀峰值；(b) 锁住轮子时的逐刀峰值随辊子刚度的变化."""
    import figstyle as fs
    fig, ax = fs.subplots(1, 2, width='double', height=2.5)
    for j, name in enumerate(LAWS):
        for src, dx, role in (('offline', -0.17, 'alt3'), ('gazebo', 0.17, 'proposed')):
            v = [float(x['peak_mm']) for x in cuts if x['source'] == src and x['hold'] == name
                 and x['orientation'] == 'h']
            if not v:
                continue
            kw = fs.marker(role)
            ax[0].plot(j + dx + np.linspace(-0.11, 0.11, len(v)), v,
                       label={'offline': 'offline replay', 'gazebo': 'Gazebo'}[src]
                       if j == 0 else None, **dict(kw, ms=2.2, mfc='none', mew=0.6))
            ax[0].plot([j + dx - 0.14, j + dx + 0.14], [np.median(v)] * 2, color=kw['color'],
                       lw=1.4)
    ax[0].set_xticks(range(len(LAWS)))
    ax[0].set_xticklabels([x.replace('+', '\n+ ') for x in LAWS])
    ax[0].set_ylabel(fs.label('Peak tip deviation per horizontal cut', 'mm'))
    ax[0].legend(loc='upper right')

    k = np.array(STIFFNESS)
    for mu, role in zip(MU, ('proposed', 'baseline')):
        v = [np.mean([float(x['peak_mean_mm']) for x in rows if x['hold'] == 'locked'
                      and float(x['mu']) == mu and float(x['stiffness_n_m']) == q]) for q in k]
        ax[1].plot(k / 1e3, v, label=f'wheels locked, friction {mu}',
                   **dict(fs.line(role), marker=fs.marker(role)['marker'], ms=3.5))
    for name, ls in (('PID', ':'), ('DOB+FF', '--')):
        v = np.mean([float(x['peak_mean_mm']) for x in rows
                     if x['hold'] == name and x['source'] == 'offline'])
        ax[1].axhline(v, color=fs.color('reference'), lw=0.8, ls=ls)
        ax[1].text(k[-1] / 1e3, 1.06 * v, {'DOB+FF': 'observer + feedforward'}.get(name, name),
                   ha='right', va='bottom', fontsize=7)
    ax[1].set_xscale('log')
    ax[1].set_xlabel(fs.label('Assumed roller stiffness per wheel', 'kN/m'))
    ax[1].set_ylabel(fs.label('Mean peak tip deviation', 'mm'))
    ax[1].legend(loc='lower left')
    for a in ax:
        a.set_yscale('log')
        fs.plain_log(a, 'y')
    ax[0].set_yticks((2, 5, 10, 20, 50))
    fs.panel_labels(ax, ['Feedback hold laws', 'Wheels locked instead (offline)'])
    fs.save(fig, os.path.join(HERE, 'fig_hold_baselines.png'))


def read(name):
    with open(os.path.join(HERE, name), encoding='utf-8') as f:
        return list(csv.DictReader(f))


def write(name, rows, fields):
    with open(os.path.join(HERE, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, restval='', extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--replay', action='store_true')
    ap.add_argument('--gains', action='store_true')
    ap.add_argument('--materials', action='store_true')
    ap.add_argument('--jobs', type=int, default=3)
    args = ap.parse_args()
    if args.gains:
        cases = [(n, g, 1.0) for n in ('DOB', 'DOB+FF') for g in GAINS]
        cases += [('DOB+FF', GAINS[0], k) for k in (0.5, 0.7, 0.85, 2.0)]
        cases += [('DOB+FF', GAINS[1], k) for k in (0.5, 0.7)] + [('P', GAINS[0], 0.5)]
        done = {}
        if os.path.exists(os.path.join(HERE, 'hold_gains.csv')):        # 已有的行不重算
            done = {gains_key(x): x for x in read('hold_gains.csv')}
        cases = [(*c, s) for c in cases for s in SEEDS]
        with Pool(args.jobs) as pool:
            new = pool.map(replay_gains, [c for c in cases if case_key(c) not in done],
                           chunksize=1)
        done.update((gains_key(x), x) for x in new)
        rows = [done[case_key(c)] for c in cases]
        write('hold_gains.csv', rows, tuple(rows[0]))
        return
    if args.materials:
        cases = [(m, n, k) for m in cf.MATERIALS
                 for n, k in (('DOB', None), *(('locked', k) for k in STIFFNESS[:3]))]
        with Pool(args.jobs) as pool:
            rows = pool.map(replay_material, cases, chunksize=1)
        write('hold_materials.csv', rows, tuple(rows[0]))
        return
    if args.replay:
        cases = [(n, None, 0.3, s) for n in LAWS for s in SEEDS]
        cases += [('locked', k, mu, s) for k in STIFFNESS for mu in MU for s in SEEDS]
        old, old_cuts = read('hold_baselines.csv'), read('hold_baselines_cuts.csv')
        done = {(x['hold'], x['stiffness_n_m'], float(x['mu']), int(x['seed']))
                for x in old if x['rule'] == RULE}
        with Pool(args.jobs) as pool:
            out = pool.map(replay, [c for c in cases if (c[0], f'{c[1]:.0f}' if c[1] else '',
                                                         *c[2:]) not in done], chunksize=1)
        write('hold_baselines.csv', old + [a for a, _ in out], FIELDS)
        write('hold_baselines_cuts.csv', old_cuts + [x for _, b in out for x in b], CUTS)
        return
    rows, cuts = gazebo()
    write('hold_baselines_gazebo.csv', rows, FIELDS)
    write('hold_baselines_gazebo_cuts.csv', cuts, CUTS)
    figure([x for x in read('hold_baselines.csv') if x['rule'] == RULE] + rows,
           [x for x in read('hold_baselines_cuts.csv') if x['rule'] == RULE] + cuts)
    for x in rows:
        print({k: x[k] for k in FIELDS if k in x})


if __name__ == '__main__':
    np.seterr(all='raise', under='ignore')
    main()
