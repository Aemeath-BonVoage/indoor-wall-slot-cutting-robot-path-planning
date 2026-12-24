#!/usr/bin/env python3
"""
切割中的定点保持：过程耦合的线性分析、与 Gazebo 记录的对照（不需要 ROS / Gazebo）.

  python3 docs/experiments/cutting_force/incut.py [--jobs 2] [--seeds 6]
      [--only timing|linear|gains|replay|period|contact|ensemble|figures]

1. timing：由 runs/step 的外力阶跃试验辨识里程计采样到指令生效的延迟 → loop_timing.csv；
2. linear：切削过程的阻尼 → incut_process.csv；刀具在墙外 / 墙内的极点、灵敏度峰值、相位与
   延迟裕度、刀尖柔度，随进给、切深、velocity_tau 与回路延迟的变化 → incut_linear.csv；
   线性模型与非线性模型的数值线性化对照 → incut_linear_check.csv；快模态频率与单刀试验的
   对照 → incut_fast_mode.csv；gains：观测器带宽、反馈增益与预测拍数的扫描 → incut_gains.csv，
   三种材料的最低稳定进给 → incut_materials.csv；
3. replay：按规划文件离线重放整面墙（plant_sim.simulate_wall），与同种子的 Gazebo 运行逐刀
   对比 → incut_cuts.csv（逐刀）、incut_replay.csv（按配置汇总）；
4. ensemble：横槽进给开始后刀尖偏移的平均响应，阻尼正弦拟合出周期与阻尼比，与线性预测
   对比 → incut_ensemble.csv、incut_ensemble_trace.csv；站轨迹时长与 Gazebo 日志的核对 →
   incut_schedule.csv；
5. period：线性模型没有计入的因素各使周期变化多少 → incut_period.csv；contact：下刀结束后刀片
   离开材料的时间，离线重放与 Gazebo 对照 → incut_contact.csv（约 1 min，3 进程）；
6. figures：fig_incut_linear、fig_incut_ensemble、fig_incut_replay（只读取上面的 CSV 与 runs/）。

模型参数全部取自运行时代码、URDF 与插件默认值；延迟由步骤 1 的阶跃试验给出。没有任何参数
用切割试验的数据调整过。全部步骤约 25 min（2 进程，其中重放占绝大部分）。
"""
import argparse
import csv
import glob
import math
import multiprocessing as mp
import os
import re
import sys

os.environ.setdefault('OMP_NUM_THREADS', '1')       # 矩阵很小，多线程 BLAS 只会更慢
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np  # noqa: E402
import yaml  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..'))

import gazebo_analysis as ga  # noqa: E402
import plant_sim as ps  # noqa: E402
import station_metrics as sm  # noqa: E402
from plant_sim import cf, T  # noqa: E402

PLANS = os.path.join(HERE, '..', 'plan_validation', 'plans')
RAMP = 2.0                  # s，整墙试验的进给建立时间
FEEDS = (0.001, 0.0025, 0.0055, 0.0088, 0.0156)     # m/s，线性分析所取的进给
FREQ = np.logspace(math.log10(2 * math.pi * 1e-3), math.log10(math.pi / T), 4000)
CONFIG = {                  # 配置名 → (控制律, 进给 m/s)
    'p_f5.5': ('P', 0.0055), 'dob_f5.5': ('DOB', 0.0055), 'dobff_f5.5': ('DOB+FF', 0.0055),
    'dob_f8.8': ('DOB', 0.0088), 'dobff_f8.8': ('DOB+FF', 0.0088),
}
# 离线重放的变体：逐项改变一处假设，说明各项的影响（base 为正文所用的模型）
FF = 'dobff_f5.5'
VARIANTS = {                # 名称 → (改动, 适用的配置)
    'base': ({}, ()),
    # 第 6、10 节的时序：测量延迟一拍 + 里程计按 20 ms 采样累加；其后把两者拆开
    'one_tick': (dict(one_tick=True, odom_period=T), ('dob_f5.5', FF)),
    'one_tick_rigid': (dict(one_tick=True, odom_period=T, arm_motion=False), ('dob_f5.5', FF)),
    'sampled_odom': (dict(odom_period=T), ('dob_f5.5', FF)),
    'dead_20ms': (dict(dead_time=T), ('dob_f5.5', FF)),
    # 切削力是时间的给定函数，不随底盘的运动变化
    'uncoupled': (dict(coupled=False), ('dob_f5.5', FF)),
    # 刀片速度不计 joint2 的弹性偏差：快模态的阻尼增大，抖动基本消失
    'rigid_arm': (dict(arm_motion=False), ('dob_f5.5', FF, 'dob_f8.8')),
    # 驱动力作用在 base_link 原点、质心也在原点（第 6、10 节的取法）
    'central_drive': (dict(central_drive=True), ('p_f5.5', 'dob_f5.5', FF)),
    'dead_0ms': (dict(dead_time=0.0), ('dob_f5.5', FF)),
    'dead_6ms': (dict(dead_time=0.006), ('dob_f5.5', FF)),
    # 前馈路径：与插件同样经 0.25 s 低通后再下发；切入时刻比前馈晚 0.1 s（一个 /clock 周期）
    'ff_lowpass': (dict(ff_filter=ps.VELOCITY_TAU), (FF,)),
    'late_100ms': (dict(engage_delay=0.1), (FF,)),
    # 不设进给缓升与接触点停顿，对应 Gazebo 的 dob_f5.5_step
    'no_ramp': (dict(ramp=0.0, split=False), ('dob_f5.5',)),
    # 改正后的切削力规则（第 12.6、12.7 节）与合并的摩擦上限（第 13 节，μ = 0.3），
    # 与 Gazebo 的 dob_contact 相同
    'contact': (dict(contact=True), ('dob_f5.5',)),
}
RESPONSES = ('base', 'rigid_arm', 'contact')    # 另存横槽平均响应的变体（ensemble 使用）
# 各变体对照的 Gazebo 配置（默认与自身同名）
COUNTERPART = {('dob_f5.5', 'no_ramp'): 'dob_f5.5_step', ('dob_f5.5', 'contact'): 'dob_contact'}


def write_csv(name, rows):
    ga.write_csv(os.path.join(HERE, name), rows)
    print(f'{name}: {len(rows)} rows', flush=True)


def read_rows(name):
    with open(os.path.join(HERE, name)) as f:
        return list(csv.DictReader(f))


def r(v, n=3):
    return '' if v is None or v != v else round(float(v), n)


# ---------------------------------------------------------------------------
# 1. 回路延迟
# ---------------------------------------------------------------------------
DEAD_GRID = (0, 1, 2, 3, 4, 5, 6, 8, 10, 14, 19)        # ms


def step_response(mode, wrench, limits, dead_ms=None):
    """外力阶跃的离线响应（1 kHz 的 t、Δx、Δy，mm）；dead_ms = None 为第 10 节的模型."""
    hold, _ = ps.make_hold(ga.MODE[mode], limits)
    lim, one_tick = ps.LIMITS[limits], dead_ms is None
    plant = ps.ForcePlant(lim['a_max'], lim['alpha_max']) if one_tick else \
        ps.gazebo_plant(a_max=lim['a_max'], alpha_max=lim['alpha_max'])
    old, prev, rows = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), []
    for k in range(int(round((1.0 + ga.DURATION + ga.TAIL) / T))):
        odom = tuple(plant.odom)
        cmd = hold.update(ps.body_deviation(prev if one_tick else odom))
        prev = odom
        for i in range(20):
            t = k * T + i * 1e-3 - 1.0
            on = 0.0 <= t < ga.DURATION
            x, y = ps.tip_deviation(plant.pose, (ga.TIP_X, 0.0))
            rows.append((t, x * 1e3, y * 1e3))
            plant.step(cmd if (one_tick or i >= dead_ms) else old,
                       wrench if on else (0.0, 0.0, 0.0), 1e-3)
        old = cmd
    return np.array(rows)


def response_error(sim, trace):
    """响应误差（占实测峰值的百分比）：均方根，外力到达时刻的偏差在 ±30 ms 内取最优."""
    m = (trace[:, 0] > -0.2) & (trace[:, 0] < ga.DURATION + ga.TAIL - 0.2)
    t, x, y = trace[m, 0], trace[m, 1] * 1e3, (trace[m, 2] + ga.TIP_X * trace[m, 3]) * 1e3
    e = [np.mean((np.interp(t - s, sim[:, 0], sim[:, 1]) - x) ** 2
                 + (np.interp(t - s, sim[:, 0], sim[:, 2]) - y) ** 2)
         for s in np.arange(-0.03, 0.031, 0.002)]
    return 100.0 * math.sqrt(min(e)) / np.hypot(x, y).max()


def _timing_case(path):
    name = os.path.basename(path)[:-4]
    mode, w, limits = ga.step_case(name)
    trace, tip = ga.load_step(path)
    old = step_response(mode, w, limits)
    sims = {d: step_response(mode, w, limits, d) for d in DEAD_GRID}
    err = {d: response_error(s, trace) for d, s in sims.items()}
    new = sims[int(round(ps.DEAD_TIME * 1e3))]
    peak = {k: 100.0 * (np.hypot(s[:, 1], s[:, 2]).max() / tip.max() - 1.0)
            for k, s in (('old', old), ('new', new))}
    return dict(case=name, peak_mm=r(tip.max(), 2), one_tick_peak_error_pct=r(peak['old'], 1),
                dead_3ms_peak_error_pct=r(peak['new'], 1),
                one_tick_response_error_pct=r(response_error(old, trace), 2),
                **{f'response_error_{d}ms_pct': r(e, 2) for d, e in err.items()},
                best_dead_time_ms=min(err, key=err.get))


def timing(pool):
    paths = [p for p in sorted(glob.glob(os.path.join(HERE, 'runs', 'step', '*.csv')))
             if not os.path.basename(p).startswith('wheels')]
    rows = pool.map(_timing_case, paths)
    num = [k for k in rows[0] if k not in ('case', 'peak_mm')]
    write_csv('loop_timing.csv', rows + [
        dict(case=label, **{k: r(fn([abs(x[k]) for x in rows]), 2) for k in num})
        for label, fn in (('mean_abs', np.mean), ('median_abs', np.median))])


# ---------------------------------------------------------------------------
# 2. 线性分析
# ---------------------------------------------------------------------------
def fast_mode(poles):
    """5 Hz 以上衰减最慢的振荡模态 (频率 Hz, 阻尼比)，没有时为 nan."""
    return next((m for m in ps.modes(poles) if m[0] > 5.0), (float('nan'),) * 2)


def loop_figures(name, dead_time=ps.DEAD_TIME, **plant):
    """一个工作点的极点、裕度与柔度；失稳时裕度没有意义，只给极点."""
    loop = ps.HoldLoop(name, dead_time, **plant)
    p = loop.poles()
    slow = next((m for m in ps.modes(p) if m[0] < 1.0), (float('nan'),) * 2)
    fast = fast_mode(p)
    real = [abs(z) for z in p if abs(z.imag) < 1e-9 and z.real > 0.5]
    out = dict(max_pole_modulus=r(max(abs(p)), 4), slow_freq_hz=r(slow[0]),
               slow_damping=r(slow[1]), slowest_real_pole_s=r(
                   -T / math.log(max(real)) if real and max(real) < 1.0 else float('nan'), 2),
               fast_freq_hz=r(fast[0], 1), fast_damping=r(fast[1]))
    if max(abs(p)) >= 1.0:
        return out
    L, G = loop.frequency(FREQ)
    S, mag = np.abs(1.0 / (1.0 + L)), np.abs(L)
    gc = np.where((mag[:-1] > 1.0) != (mag[1:] > 1.0))[0]
    # 相位裕度：各穿越频率处 L 到 −1 的夹角的最小值
    pm = min((180.0 - abs(math.degrees(np.angle(L[i]))) for i in gc), default=float('nan'))
    # 延迟裕度：再增加多少延迟线性回路失稳。快模态的阻尼比随延迟先减小后回升，没有失稳也可能
    # 接近零，所以另记总延迟不超过一拍时的最小值
    extra, weakest = 0, [(fast[1], dead_time)]
    while extra < 400:
        extra += 1
        delay = dead_time + extra * 1e-3
        q = ps.HoldLoop(name, delay, **plant).poles()
        if max(abs(q)) >= 1.0:
            break
        if delay < T + 1e-9:
            weakest.append((fast_mode(q)[1], delay))
    weakest = min([x for x in weakest if x[0] == x[0]], default=(float('nan'),) * 2)
    hz = FREQ / (2.0 * math.pi)
    at = {f: G[np.argmin(np.abs(hz - f))] for f in (0.01, 0.15, 1.0)}
    out.update(
        sensitivity_peak=r(S.max(), 2), sensitivity_peak_hz=r(hz[S.argmax()], 2),
        phase_margin_deg=r(pm, 0), crossover_hz=' '.join(f'{hz[i]:.2f}' for i in gc),
        delay_margin_ms=extra if extra < 400 else '>400',
        fast_damping_min_to_one_tick=r(weakest[0], 4),
        fast_damping_min_at_delay_ms=r(1e3 * weakest[1], 0),
        compliance_peak_mm_per_N=r(G.max(), 2), compliance_peak_hz=r(hz[G.argmax()], 2),
        compliance_peak_below_2hz_mm_per_N=r(G[hz <= 2.0].max(), 2),
        compliance_0p01hz_mm_per_N=r(at[0.01], 3), compliance_0p15hz_mm_per_N=r(at[0.15], 3),
        compliance_1hz_mm_per_N=r(at[1.0], 3))
    return out


def _linear_case(kw):
    label = dict(kw)
    name = kw.pop('name')
    return dict(controller=name, feed_mm_s=r(1e3 * kw['feed'], 1) if kw.get('feed') else 'out',
                depth_mm=r(1e3 * kw.get('depth', cf.SLOT_DEPTH), 0),
                velocity_tau_s=kw.get('tau', ps.VELOCITY_TAU),
                loop_delay_ms=r(1e3 * kw.get('dead_time', ps.DEAD_TIME), 0),
                arm_compliance=int(kw.get('arm', True)),
                process_damping_ratio=r(yaw_process_ratio(**label), 1), **loop_figures(name, **kw))


def yaw_process_ratio(feed=None, depth=cf.SLOT_DEPTH, **_):
    """切削过程的偏航阻尼 (dM_z/dv)·x_c 与速度环阻尼 I_z·k_in 之比."""
    return 0.0 if feed is None else process_damping(feed, depth)['yaw_ratio']


def process_damping(feed, depth=cf.SLOT_DEPTH):
    """横槽切削力对进给的斜率，以及折算到底盘的阻尼与速度环、轮地接触模型的阻尼之比."""
    xc = ps.PF.standoff + cf.SLOT_DEPTH - cf.BLADE_DIAMETER / 2
    _, fy, mz = np.abs(ps.force_slope(feed, depth))
    contact = 2.0 * 3000.0 * (ps.PF.half_length + ps.PF.half_width) ** 2    # c = 3000 N·s/m
    return dict(feed_mm_s=r(1e3 * feed, 1), depth_mm=r(1e3 * depth, 0),
                dFy_dv_Ns_per_m=r(fy, 0), dMz_dv_Ns=r(mz, 0), yaw_damping_Nms=r(mz * xc, 0),
                velocity_loop_yaw_Nms=r(ps.IZ * ps.K_IN, 1),
                yaw_ratio=r(mz * xc / (ps.IZ * ps.K_IN), 1),
                lateral_ratio=r(fy / (ps.M * ps.K_IN), 1),
                wheel_contact_yaw_Nms=r(contact, 0), wheel_contact_ratio=r(mz * xc / contact, 2))


def check_linear():
    """
    线性模型与非线性模型的数值线性化（plant_sim.NumericLoop）对照.

    比较回路传递函数（0.05–15 Hz）、灵敏度峰值与两个振荡模态。step_ms 为非线性模型的积分步长：
    1 ms 与 Gazebo 相同，0.1 ms 用来区分差别来自步长还是来自线性模型漏项。最后几行改变线性
    模型没有包含的两件事：刀片偏离底盘中线（取两份规划中的最大偏置）、编码器的比例误差。
    """
    plans = [load_plan(name) for name in ('joint', 'rule')]
    side = max(abs(q[1]) for plan in plans for st in plan['stations']
               for q in ps.se.station_arm_points(st, plan, ps.DRY_GAP)[0])
    base, slow_feed = dict(feed=0.0055), dict(feed=0.0025)
    cases = [('out', {}, {})] + [(f'{1e3 * v:g} mm/s', dict(feed=v), {}) for v in FEEDS]
    cases += [('5.5 mm/s, k_in x 0.5', dict(base, k_in=0.5 * ps.K_IN), {}),
              ('5.5 mm/s, material gain 1.5', dict(base, gain=1.5), {}),
              ('5.5 mm/s, velocity_tau 0.1 s', dict(base, tau=0.1), {}),
              ('5.5 mm/s, one tick', dict(base, dead_time=T), {}),
              ('2.5 mm/s, delay 14 ms', dict(slow_feed, dead_time=0.014), {})]
    cases += [(label, kw, dict(dt=1e-4)) for label, kw in (
        ('out', {}), ('1 mm/s', dict(feed=0.001)), ('2.5 mm/s', slow_feed), ('5.5 mm/s', base))]
    cases += [('5.5 mm/s, blade off the centreline', base, dict(tool_y=y)) for y in (side, -side)]
    cases += [(label + ', encoder scale errors', kw, dict(odom_scale=(0.03, 0.02)))
              for label, kw in (('2.5 mm/s', slow_feed), ('5.5 mm/s', base))]
    rows, w = [], 2 * math.pi * np.geomspace(0.05, 15.0, 60)
    for label, kw, sim in cases:
        lin, num = ps.HoldLoop('DOB', **kw), ps.NumericLoop('DOB', **kw, **sim)
        gap = np.abs(lin.frequency(w)[0] / num.frequency(w)[0] - 1.0)
        row = dict(case=label, step_ms=r(1e3 * num.dt, 1), blade_y_mm=r(1e3 * num.tool_y, 0),
                   steady_state_residual=f'{num.residual:.0e}',
                   L_difference_max_pct=r(100 * gap.max(), 1))
        for name, loop in (('model', lin), ('simulator', num)):
            p = loop.poles()
            slow = next((m for m in ps.modes(p) if m[0] < 0.6), (float('nan'),) * 2)
            fast = fast_mode(p)
            peak = np.abs(1.0 / (1.0 + loop.frequency(FREQ)[0])).max()
            row.update({f'{name}_Ms': r(peak, 2) if fast[1] > 0.0 else '',     # 失稳时没有意义
                        f'{name}_fast_hz': r(fast[0], 2), f'{name}_fast_damping': r(fast[1], 4),
                        f'{name}_slow_hz': r(slow[0]), f'{name}_slow_damping': r(slow[1])})
        rows.append(row)
    write_csv('incut_linear_check.csv', rows)


def linear(pool):
    base = dict(feed=0.0055)
    cases = []
    for name in ('P', 'DOB'):
        cases += [dict(name=name, **c) for c in (
            [{}] + [dict(feed=v) for v in FEEDS]
            + [dict(base, depth=d) for d in (0.010, 0.020)]
            + [dict(base, tau=t) for t in (0.02, 0.1, 0.5)]
            + [dict(dead_time=0.02), dict(base, dead_time=0.0), dict(base, dead_time=0.006),
               dict(base, dead_time=0.02), dict(arm=False), dict(base, arm=False)])]
    cases += [dict(name=n, **c) for n in ('PI', 'PID') for c in ({}, base)]
    write_csv('incut_linear.csv', pool.map(_linear_case, cases))
    check_linear()
    write_csv('incut_process.csv', [process_damping(v) for v in FEEDS]
              + [process_damping(0.0055, d) for d in (0.010, 0.020)])

    # 快模态：单刀试验中三个 velocity_tau 的偏航力矩主频，与线性化模型在低进给处的预测
    rows = []
    for tau in (0.1, 0.25, 0.5):
        f, std = moment_peak(os.path.join(HERE, 'runs', 'single', f'dobff_tau{tau:g}.csv'))
        pred = [next(m for m in ps.modes(ps.HoldLoop('DOB', feed=v, tau=tau).poles())
                     if m[0] > 4.0) for v in (0.001, 0.0025, 0.0055)]
        key = ('1.0mm_s', '2.5mm_s', '5.5mm_s')
        rows.append(dict(velocity_tau_s=tau, gazebo_peak_hz=r(f, 1),
                         gazebo_moment_std_Nm=r(std, 2),
                         **{f'model_{k}_hz': r(m[0], 1) for k, m in zip(key, pred)},
                         **{f'model_{k}_damping': r(m[1]) for k, m in zip(key, pred)}))
    write_csv('incut_fast_mode.csv', rows)


def _gain_case(args):
    """一组增益：刀具在墙外与切割中的裕度，以及几种偏离标称的工况下的最大极点模."""
    kp, omega_o, steps = args
    law = dict(kp=(kp * ps.KP[1] / ps.KP[2], kp), omega_o=omega_o, delay_steps=steps)
    row = dict(kp_yaw=kp, omega_o=omega_o, delay_steps=steps)
    w = FREQ
    for label, plant in (('out', {}), ('5p5', dict(feed=0.0055)), ('2p5', dict(feed=0.0025))):
        loop = ps.HoldLoop('DOB', **law, **plant)
        rho = max(abs(loop.poles()))
        row[f'{label}_pole'] = r(rho, 4)
        if rho < 1.0:
            L, G = loop.frequency(w)
            row[f'{label}_Ms'] = r(np.abs(1.0 / (1.0 + L)).max(), 2)
            row[f'{label}_compliance_mm_per_N'] = r(G.max() if label == 'out' else np.interp(
                2 * math.pi * 0.15, w, G), 2)
        else:
            row[f'{label}_Ms'] = row[f'{label}_compliance_mm_per_N'] = ''
    for label, plant in (('0p5mm_s', dict(feed=0.0005)), ('1mm_s', dict(feed=0.001)),
                         ('k_in_half', dict(feed=0.0055, k_in=0.5 * ps.K_IN)),
                         ('tau_0p1', dict(feed=0.0055, tau=0.1)),
                         ('material_1p5', dict(feed=0.0055, gain=1.5))):
        row[f'{label}_pole'] = r(max(abs(ps.HoldLoop('DOB', **law, **plant).poles())), 4)
    return row


def _material_case(args):
    """一种材料：静力学进给上限处的极点，以及使线性回路稳定的最低进给."""
    name, law, feeds = args
    gain = cf.MATERIALS[name] / cf.MATERIALS['brick']

    def rho(v):
        return max(abs(ps.HoldLoop(law, feed=v, gain=gain).poles()))
    grid = np.geomspace(1e-4, 0.06, 400)
    unstable = [v for v in grid if rho(v) >= 1.0]
    lowest = r(1e3 * max(unstable, default=0.0), 2)
    row = dict(material=name, controller=law,       # 搜索范围 0.1–60 mm/s
               lowest_stable_feed_mm_s='>60' if unstable and unstable[-1] == grid[-1] else lowest)
    for label, v in feeds.items():
        loop = ps.HoldLoop(law, feed=v, gain=gain)
        p = max(abs(loop.poles()))
        row.update({f'{label}_mm_s': r(1e3 * v, 2), f'{label}_pole': r(p, 4),
                    f'{label}_Ms': r(np.abs(1.0 / (1.0 + loop.frequency(FREQ)[0])).max(), 2)
                    if p < 1.0 else ''})
    return row


def gains(pool):
    cases = [(kp, float(w), n) for n in (1, 0) for kp in (2.0, 3.0, 4.0, 5.0, 6.0, 8.0)
             for w in (15, 20, 25, 30, 40, 60)]
    write_csv('incut_gains.csv', pool.map(_gain_case, cases, chunksize=1))
    cases = []
    for name in cf.MATERIALS:
        blade = cf.BladeParams.for_material(name)
        feeds = {k: cf.feed_limit(blade, power_fraction=0.67, mu=0.3, friction_margin=m).feed
                 for k, m in (('limit', 1.5), ('limit_without_margin', 1.0))}
        cases += [(name, law, feeds) for law in ('DOB', 'P')]
    write_csv('incut_materials.csv', pool.map(_material_case, cases, chunksize=1))


def moment_peak(path):
    """单刀试验切削期间偏航力矩去掉 0.22 s 滑动平均后的主频（4 Hz 以上）与标准差."""
    rec = sm.read_csv(path)
    t, mz = (np.array([float(x[k]) for x in rec]) for k in ('t_s', 'mz_Nm'))
    on = np.where(np.abs(mz) > 0.05)[0]
    y = (mz - np.convolve(mz, np.ones(11) / 11.0, 'same'))[on[0]:on[-1]]
    f = np.fft.rfftfreq(8192, np.median(np.diff(t)))
    a = np.abs(np.fft.rfft(y * np.hanning(len(y)), 8192))
    sel = f > 4.0
    return f[sel][a[sel].argmax()], y.std()


# ---------------------------------------------------------------------------
# 3. 整墙重放
# ---------------------------------------------------------------------------
def load_plan(name):
    with open(os.path.join(PLANS, f'plan_{name}.yaml'), encoding='utf-8') as f:
        return yaml.safe_load(f)


def smooth(t, x, width=0.2):
    """0.2 s 滑动平均：约两个快模态周期，只留下慢变部分（等间隔 50 Hz）."""
    n = int(round(width / T))
    pad = np.pad(x, (n, n), 'edge')
    c = np.cumsum(np.insert(pad, 0, 0.0))
    y = (c[n:] - c[:-n]) / n
    return y[n - n // 2:n - n // 2 + len(x)]


def cut_rows(t, along, into, spans, **label):
    """
    逐刀指标：spans 为 [(停靠站, 起, 止, 槽向)]；输入为任意采样的一段记录.

    residual_mm 为进给开始前 6–3 s（下刀末段）沿墙偏移的平均值：观测器已把里程计偏差压到
    接近零，这时剩下的主要是里程计自身的误差。
    """
    rows, size = [], np.hypot(along, into)
    for k, (st, a, b, o) in enumerate(spans):
        mag = size[(t >= a) & (t <= b)]
        after = size[(t > b) & (t <= b + 3.0)]          # 切完之后 3 s（与 station_cuts.csv 相同）
        before = along[(t >= a - 6.0) & (t <= a - 3.0)]
        g = np.arange(a - 0.3, b + 0.3, T)
        x = np.interp(g, t, along)
        s = smooth(g, x)
        i = (g >= a) & (g <= b)
        rows.append(dict(label, station=st, cut=k, orientation=o, peak_mm=r(mag.max()),
                         rms_mm=r(math.sqrt(np.mean(mag ** 2))), slow_peak_mm=r(
                             np.abs(s[i]).max()), fast_amp_mm=r(np.abs(x - s)[i].max()),
                         after_peak_mm=r(after.max() if len(after) else float('nan')),
                         residual_mm=r(before.mean() if len(before) else float('nan')),
                         duration_s=r(b - a, 2)))
    return rows


def gazebo_cuts(run):
    """一次 Gazebo 运行的逐刀指标（tool_trace，约 25 Hz）."""
    cfg, plan, seed = ga.split_name(run)
    trace = sm.read_csv(os.path.join(HERE, 'runs', run, 'tool_trace.csv'))
    dev = sm.tip_deviation(trace)
    t = np.array([float(x['t']) for x in trace])
    ok = ~np.isnan(dev[:, 0])
    spans = [(st, t[a], t[b - 1], o) for st, a, b, o in sm.cut_runs(trace)]
    return cut_rows(t[ok], dev[ok, 0], dev[ok, 1], spans, source='gazebo', config=cfg,
                    variant='', plan=plan, seed=seed)


def replay(config, plan, seed, variant='base', noise=True):
    """离线重放一次整墙运行，返回 simulate_wall 的记录."""
    name, feed = CONFIG[config]
    kw = VARIANTS[variant][0]
    if kw.get('contact'):
        import friction_limit as fl         # 它引用本文件，所以在这里引入
        jobs, hold, ff, plant = fl.setup('mu0.3', seed, True, name)
        return ps.simulate_wall(jobs, hold, ps.SlotCut(ps.PluginInhomogeneity(seed)), plant, ff)
    one_tick = kw.get('one_tick', False)
    jobs = ps.station_jobs(load_plan(plan), feed, ramp=kw.get('ramp', RAMP),
                           split=kw.get('split', True))
    hold, ff = ps.make_hold(name)
    cut = ps.CoupledCut(ps.PluginInhomogeneity(seed) if noise else None,
                        coupled=kw.get('coupled', True), arm_motion=kw.get('arm_motion', True))
    plant = ps.gazebo_plant(seed=seed, odom_period=kw.get('odom_period', 0.0),
                            **(dict(drive_x=0.0, com_x=0.0) if kw.get('central_drive') else {}))
    return ps.simulate_wall(jobs, hold, cut, plant, ff, one_tick=one_tick,
                            dead_time=kw.get('dead_time', ps.DEAD_TIME),
                            ff_filter=kw.get('ff_filter', 0.0),
                            engage_delay=kw.get('engage_delay', 0.0))


def cut_spans(rec):
    """一站记录中的切割段 [(停靠站, 起, 止, 槽向)]（与任务层发布的 'cut' 阶段相同）."""
    out = []
    for s in rec['job'].traj.segments:
        if s.kind == 'cut':
            o = 'h' if abs(s.q1[1] - s.q0[1]) > abs(s.q1[0] - s.q0[0]) else 'v'
            out.append((rec['job'].index, s.t0, s.t1, o))
    return out


def feed_response(rec, span):
    """横槽从进给开始起沿进给方向的刀尖偏移（10 Hz，20 s，之后为 nan）."""
    g = np.arange(0.0, 20.0, 0.1)
    s = np.sign(np.median(rec['exp_mz'][(rec['t'] > span[1] + 3) & (rec['t'] < span[2] - 4)]))
    x = s * np.interp(span[1] + g, rec['t'], rec['along'])
    return np.where(span[1] + g < span[2], x, np.nan)


def _replay_case(args):
    config, plan, seed, variant = args
    recs = replay(config, plan, seed, variant)
    rows, resp, n = [], [], 0
    for rec in recs:
        spans = cut_spans(rec)
        q = cut_rows(rec['t'], rec['along'], rec['into'], spans, source='offline',
                     config=config, variant=variant, plan=plan, seed=seed)
        for x in q:
            x['cut'], n = n, n + 1
            x['odom_error_mm'] = r(np.abs(rec['odom_error']).max())     # 本站内的最大值
        rows += q
        resp += [(span[2] - span[1], feed_response(rec, span))
                 for span in spans if span[3] == 'h']
    traces = []
    if variant == 'base' and seed == 1 and plan == 'joint':
        rec = recs[1]
        traces = [dict(config=config, t_s=r(t), along_mm=r(a), mz_Nm=r(m))
                  for t, a, m in zip(rec['t'], rec['along'], rec['mz'])]
    print('  replayed', *args, flush=True)
    return rows, (config, seed, variant, resp), traces


def pooled(rows):
    """逐刀记录 → 峰值 mean ± std、按时长加权的均方根、慢变部分与快模态的幅值."""
    w = np.array([float(x['duration_s']) for x in rows])
    col = {k: np.array([float(x[k]) for x in rows])
           for k in ('peak_mm', 'rms_mm', 'slow_peak_mm', 'fast_amp_mm')}
    # 空串才是缺测：完整重放时这里是数值（0.0 有效），只重算部分变体时是读回的字符串
    after, before = (np.array([float('nan' if x[k] in ('', None) else x[k]) for x in rows])
                     for k in ('after_peak_mm', 'residual_mm'))
    return dict(cuts=len(rows), peak_mean_mm=r(col['peak_mm'].mean(), 2),
                peak_std_mm=r(col['peak_mm'].std(), 2),
                rms_mm=r(math.sqrt((col['rms_mm'] ** 2 * w).sum() / w.sum()), 2),
                slow_peak_mean_mm=r(col['slow_peak_mm'].mean(), 2),
                slow_peak_std_mm=r(col['slow_peak_mm'].std(), 2),
                fast_amp_mean_mm=r(col['fast_amp_mm'].mean(), 2),
                fast_amp_max_mm=r(col['fast_amp_mm'].max(), 2),
                after_peak_mean_mm=r(np.nanmean(after), 2),
                after_peak_max_mm=r(np.nanmax(after), 2),
                residual_abs_mean_mm=r(np.nanmean(np.abs(before)), 2),
                odom_error_mean_mm=r(np.mean([float(x['odom_error_mm']) for x in rows]), 2)
                if rows[0].get('odom_error_mm') else '')


def ordered(rows):
    """固定的行顺序：来源、配置、变体、规划、种子、刀序，与重放的先后无关."""
    names = ['', *VARIANTS]
    return sorted(rows, key=lambda x: (
        x.get('source', ''), x['config'], names.index(x['variant']), x.get('plan', ''),
        int(x['seed']), int(x['cut'])))


def replay_all(pool, seeds, only=()):
    """重放全部配置与变体；only 非空时只重算这些变体，其余沿用已有的 incut_cuts.csv."""
    runs = sorted(os.path.basename(d) for d in glob.glob(os.path.join(HERE, 'runs', '*_s[0-9]')))
    runs = [x for x in runs if ga.split_name(x)[0] in (*CONFIG, *COUNTERPART.values())]
    rows = [x for q in pool.map(gazebo_cuts, runs) for x in q]
    cases = [(c, 'joint', s, 'base') for c in CONFIG for s in range(1, seeds + 1)]
    cases += [('dobff_f5.5', 'rule', s, 'base') for s in (1, 2)]
    cases += [(c, 'joint', s, v) for v, (_, configs) in VARIANTS.items() for c in configs
              for s in (range(1, seeds + 1) if v == 'contact' else (1, 2))]
    if only:
        cases = [c for c in cases if c[3] in only]
        rows += [x for x in read_rows('incut_cuts.csv')
                 if x['source'] == 'offline' and x['variant'] not in only]
    out = pool.map(_replay_case, cases, chunksize=1)
    ens = [dict(config=c, variant=var, seed=s, cut=k, duration_s=r(d, 2),
                **{f't{0.1 * i:.1f}': r(v) for i, v in enumerate(x)})
           for _, (c, s, var, resp), _ in out if var in RESPONSES and c.startswith('dob_')
           for k, (d, x) in enumerate(resp)]
    if only:
        ens += [x for x in read_rows('incut_responses.csv') if x['variant'] not in only]
        ens = [{k: x.get(k, '') for k in max(ens, key=len)} for x in ens]
    rows += [x for q, _, _ in out for x in q]
    write_csv('incut_cuts.csv', ordered(rows))
    write_csv('incut_responses.csv', ordered(ens))
    if not only or 'base' in only:
        write_csv('incut_trace.csv', [x for _, _, tr in out for x in tr])
    summarise(rows)


def summarise(rows):
    """按配置汇总，并给出同规划、同种子的逐刀相关系数与逐种子的离散."""
    def pick(source, config, variant):
        return [x for x in rows if x['orientation'] == 'h' and x['source'] == source
                and x['config'] == config and x['variant'] == variant]

    def key(x):
        return x['plan'], int(x['seed']), int(x['cut'])

    def joint_only(source, sel):
        """两份规划都有时另给只含联合规划的一行：变体只在联合规划上重放，与它对照."""
        sub = [x for x in sel if x['plan'] == 'joint']
        if len(sub) < len(sel):
            out.append(dict(config=cfg, source=f'{source} (joint)', seeds=seeds_of(sub),
                            **pooled(sub)))

    rows, out = [dict(x, seed=int(x['seed'])) for x in rows], []
    for cfg in (*CONFIG, *COUNTERPART.values()):
        gz = pick('gazebo', cfg, '')
        out.append(dict(config=cfg, source='gazebo', seeds=seeds_of(gz), **pooled(gz)))
        joint_only('gazebo', gz)
        for c, var in [(c, v) for c in CONFIG for v in VARIANTS
                       if COUNTERPART.get((c, v), c) == cfg]:
            sel, ref = pick('offline', c, var), {key(x): x for x in gz}
            pairs = [(float(x['slow_peak_mm']), float(ref[key(x)]['slow_peak_mm']))
                     for x in sel if key(x) in ref]
            paired = [x for x in sel if key(x) in ref]
            if paired:
                out.append(dict(config=cfg, source=f'offline {var} (paired)',
                                seeds=seeds_of(paired), **pooled(paired),
                                slow_peak_correlation=r(np.corrcoef(np.array(pairs).T)[0, 1], 2)))
                joint_only(f'offline {var}', paired)
            if var == 'base' and sel:
                per = [pooled([x for x in sel if x['seed'] == s and x['plan'] == 'joint'])
                       for s in sorted({x['seed'] for x in sel})]
                span = {f'{k}_seed_{n}_mm': f([p[v] for p in per]) for k, v in (
                    ('peak', 'peak_mean_mm'), ('rms', 'rms_mm')) for n, f in (
                        ('min', min), ('max', max))}
                out.append(dict(config=cfg, source='offline base (all)', seeds=seeds_of(sel),
                                **pooled(sel), **span))
    write_csv('incut_replay.csv', out)
    return out


def seeds_of(rows):
    return ' '.join(sorted({str(x['seed']) for x in rows}))


# ---------------------------------------------------------------------------
# 4. 平均响应与阻尼正弦拟合
# ---------------------------------------------------------------------------
MIN_LENGTH = 0.099          # m，参与平均的最短一刀（较短的刀在振荡衰减之前就结束）
FIT_START = 2.5             # s：进给建立（2 s）之后
FIT_STARTS = (2.0, 2.5, 3.0, 3.5, 4.0)      # 检查拟合结果对窗口起点的依赖


def gazebo_responses(run):
    """一次 Gazebo 运行中各刀横槽从进给开始起沿进给方向的刀尖偏移 [(时长, 序列)]."""
    trace = sm.read_csv(os.path.join(HERE, 'runs', run, 'tool_trace.csv'))
    dev = sm.tip_deviation(trace)
    t, u = (np.array([float(x[k]) for x in trace]) for k in ('t', 'u'))
    g, out = np.arange(0.0, 20.0, 0.1), []
    for _, a, b, o in sm.cut_runs(trace):
        if o == 'h':
            x = np.sign(u[b - 1] - u[a]) * np.interp(t[a] + g, t[a - 5:b], dev[a - 5:b, 0])
            out.append((t[b - 1] - t[a], np.where(t[a] + g < t[b - 1], x, np.nan)))
    return out


class DampedSine:
    """y = c + e^{−ζω₀t}(a·cos ω_d t + b·sin ω_d t)：对 (f₀, ζ) 网格搜索，其余参数线性最小二乘."""

    F, Z = np.arange(0.06, 0.4005, 0.002), np.arange(0.02, 0.801, 0.01)      # 搜索网格

    def __init__(self, t):
        self.f, self.z = self.F, self.Z
        self.grid = [(f, z) for f in self.f for z in self.z]
        w = np.array([[2 * math.pi * f, z] for f, z in self.grid])
        tt = t - t[0]
        e = np.exp(-(w[:, :1] * w[:, 1:]) * tt)
        ph = w[:, :1] * np.sqrt(1.0 - w[:, 1:] ** 2) * tt
        basis = np.stack([np.ones_like(e), e * np.cos(ph), e * np.sin(ph)], axis=2)
        self.q = np.linalg.qr(basis)[0]

    def fit(self, y):
        """y：(样本, m) → 每列的 (f₀, ζ, R²)."""
        y = y.reshape(len(y), -1)
        captured = (np.einsum('gtk,tm->gkm', self.q, y) ** 2).sum(axis=1)
        i = captured.argmax(axis=0)
        ss = ((y - y.mean(axis=0)) ** 2).sum(axis=0)
        res = (y ** 2).sum(axis=0) - captured.max(axis=0)
        g = np.array(self.grid)[i]
        return g[:, 0], g[:, 1], 1.0 - res / ss


def ringing_period(f0, zeta):
    """看得见的振荡周期 1 / (f₀·√(1 − ζ²))；表中的 period_s 是 1 / f₀."""
    return r(1.0 / (f0 * math.sqrt(1.0 - zeta ** 2)), 2)


def schedule_check():
    """离线生成的站轨迹时长与 Gazebo 日志（“连续轨迹：… 时长 … s”）逐站对照."""
    rows = []
    for run in ('dob_f5.5_joint_s1', 'dobff_f5.5_rule_s1', 'dob_f8.8_joint_s1'):
        cfg, plan, _ = ga.split_name(run)
        with open(os.path.join(HERE, 'runs', run, 'task_layer.log'), encoding='utf-8') as f:
            logged = [float(x) for x in re.findall(r'时长 ([\d.]+) s，起始时刻', f.read())]
        jobs = ps.station_jobs(load_plan(plan), CONFIG[cfg][1])
        for job, t in zip(jobs, logged):
            rows.append(dict(run=run, station=job.index, gazebo_s=t,
                             offline_s=r(job.traj.duration, 2),
                             difference_s=r(job.traj.duration - t, 3)))
    write_csv('incut_schedule.csv', rows)


def ensemble():
    schedule_check()
    rows, traces = [], []
    offline = {}
    for x in read_rows('incut_responses.csv'):
        y = np.array([float(v) if v else float('nan') for k, v in x.items() if k[0] == 't'])
        offline.setdefault((x['config'], x['variant'], int(x['seed'])), []).append(
            (float(x['duration_s']), y))
    g = np.arange(0.0, 20.0, 0.1)
    for cfg, base in (('dob_f5.5', 'dob_f5.5'), ('dob_f8.8', 'dob_f8.8'),
                      ('dob_contact', 'dob_f5.5')):
        feed = CONFIG[base][1]
        # 一刀时长 = 长度 / 进给 + 进给建立 + 切完等待
        need = MIN_LENGTH / feed + RAMP + 1.0
        window = (g >= FIT_START) & (g <= MIN_LENGTH / feed)
        fitter = DampedSine(g[window])
        others = [(w, DampedSine(g[w])) for w in ((g >= a) & (g <= MIN_LENGTH / feed)
                                                  for a in FIT_STARTS)]
        pred = next(m for m in ps.modes(ps.HoldLoop('DOB', feed=feed).poles()) if m[0] < 1.0)
        gz = {s: [y for d, y in gazebo_responses(f'{cfg}_joint_s{s}') if d >= need]
              for s in (1, 2)}
        off, rigid = ({s: [y for d, y in q if d >= need] for (c, v, s), q in offline.items()
                       if c == base and v == var}
                      for var in ('contact' if cfg == 'dob_contact' else 'base', 'rigid_arm'))
        sets = [('gazebo', '1', gz[1]), ('gazebo', '2', gz[2]), ('gazebo', '1 2', gz[1] + gz[2]),
                ('offline replay', '1 2', off[1] + off[2]),
                ('offline replay', ' '.join(map(str, sorted(off))), sum(off.values(), []))]
        if cfg == base:
            sets.append(('offline replay, rigid arm', '1 2', rigid[1] + rigid[2]))
        rows.append(dict(config=cfg, source='linear model', seeds='', cuts='', freq_hz=r(pred[0]),
                         period_s=r(1 / pred[0], 2), ringing_period_s=ringing_period(*pred),
                         damping=r(pred[1])))
        for src, seeds, y in sets:
            full = np.array(y)
            y = full[:, window]
            f, z, r2 = fitter.fit(y.mean(axis=0))
            alt = [fit.fit(full[:, w].mean(axis=0)) for w, fit in others]
            pick = np.random.default_rng(1).integers(0, len(y), (1000, len(y)))
            bf, bz, _ = fitter.fit(y[pick].mean(axis=1).T)
            rows.append(dict(
                config=cfg, source=src, seeds=seeds, cuts=len(y), freq_hz=r(f[0]),
                period_s=r(1 / f[0], 2), ringing_period_s=ringing_period(f[0], z[0]),
                damping=r(z[0], 2), r2=r(r2[0]),
                period_ci_s='{:.2f} {:.2f}'.format(*np.percentile(1 / bf, [2.5, 97.5])),
                damping_ci='{:.2f} {:.2f}'.format(*np.percentile(bz, [2.5, 97.5])),
                period_window_range_s='{:.2f} {:.2f}'.format(
                    min(1 / a[0][0] for a in alt), max(1 / a[0][0] for a in alt)),
                damping_window_range='{:.2f} {:.2f}'.format(
                    min(a[1][0] for a in alt), max(a[1][0] for a in alt)),
                period_error_of_linear_pct=r(100 * (f[0] / pred[0] - 1), 1),
                damping_error_of_linear_pct=r(100 * (pred[1] / z[0] - 1), 1)))
        both = np.array(gz[1] + gz[2])
        sim = np.array(off[1] + off[2])
        for i, t in enumerate(g):
            if t <= MIN_LENGTH / feed:
                traces.append(dict(config=cfg, t_s=r(t, 1), gazebo_mm=r(both[:, i].mean()),
                                   gazebo_sem_mm=r(both[:, i].std(ddof=1) / math.sqrt(len(both))),
                                   offline_mm=r(sim[:, i].mean())))
    write_csv('incut_ensemble.csv', rows)
    write_csv('incut_ensemble_trace.csv', traces)


# ---------------------------------------------------------------------------
# 5. 线性模型的周期为什么偏短：逐项加上线性模型没有计入的因素，都不含随机起伏
# ---------------------------------------------------------------------------
class FineSine(DampedSine):
    """频率步长 0.0005 Hz（周期约 0.02 s）；没有随机起伏的响应可以分辨到这一步."""

    F, Z = np.arange(0.135, 0.1655, 0.0005), np.arange(0.12, 0.40, 0.01)


def fit_window(feed):
    g = np.arange(0.0, 20.0, 0.1)
    return g, (g >= FIT_START) & (g <= MIN_LENGTH / feed)


def linear_response(blade_y, feed=0.0055, ys=(0.06, 0.03, 0.0, -0.03, -0.06)):
    """线性回路对进给建立（RAMP 秒）的刀尖偏移（mm，10 Hz）；blade_y(t)：刀片相对底盘中线的位置."""
    loops = [ps.NumericLoop('DOB', feed=feed, tool_y=y) for y in ys]
    # NumericLoop 的刀具向右（−y）进给；幅值只影响大小，不影响拟合出的周期与阻尼比
    load = np.array(cf.cut_wrench(cf.BladeParams(), ps.PF, cf.SLOT_DEPTH, feed, 'horizontal',
                                  1).planar)[1:]
    F, E, n = [h.matrix() for h in loops], [h.E for h in loops], len(loops[0].A)
    x, out = np.zeros(len(F[0])), []
    tip = np.array([1.0, ps.PF.tool_tip(cf.SLOT_DEPTH)[0]])
    for k in range(int(20.0 / T)):
        out.append(1e3 * tip @ x[:2])
        i = np.interp(-blade_y(k * T), -np.array(ys), np.arange(len(ys)))
        a = min(int(i), len(ys) - 2)
        q = i - a
        x = ((1 - q) * F[a] + q * F[a + 1]) @ x
        x[:n] += ((1 - q) * E[a] + q * E[a + 1]) @ (min(k * T / RAMP, 1.0) ** 0.75 * load)
    return np.interp(np.arange(0.0, 20.0, 0.1), np.arange(len(out)) * T, out)


def _quiet_replay(args):
    """两站横槽的重放，没有随机起伏；contact：切深随底盘的偏移变化（改正后的规则）."""
    import friction_limit as fl
    contact, ff = args
    jobs, hold, _, plant = fl.setup('mu0.3', 1, True, 'DOB')
    jobs = [j for j in jobs if any(s.kind == 'cut' and abs(s.q1[1] - s.q0[1]) > MIN_LENGTH
                                   for s in j.traj.segments)][:2]
    cut = ps.SlotCut(None) if contact else ps.CoupledCut(None, fixed_rotation=True)
    out = [feed_response(rec, sp) for rec in ps.simulate_wall(jobs, hold, cut, plant, ff)
           for sp in cut_spans(rec) if sp[3] == 'h' and sp[2] - sp[1] >= MIN_LENGTH / 0.0055 + 3.0]
    return np.mean(out, axis=0)


def period_sources(pool):
    feed = 0.0055
    g, w = fit_window(feed)
    fitter = FineSine(g[w])
    side = 0.06                         # 刀片从一侧 60 mm 走到另一侧
    cases = [('linear model, blade on the centreline', linear_response(lambda t: 0.0)),
             ('linear model, blade crossing the base',
              linear_response(lambda t: side - feed * max(t - RAMP / 2, 0.0)))]
    names = {(False, 0.0): 'replay, planned depth', (True, 0.0): 'replay, depth follows the base',
             (True, 0.95): 'replay, depth follows the base, 95 % feedforward'}
    cases += zip(names.values(), pool.map(_quiet_replay, names, chunksize=1))
    rows = []
    for name, y in cases:
        f, z, r2 = fitter.fit(y[w])
        rows.append(dict(case=name, period_s=r(1 / f[0], 2), damping=r(z[0], 2), r2=r(r2[0], 4),
                         amplitude_mm=r(np.ptp(y[w]) / 2, 2)))
        print(rows[-1], flush=True)
    write_csv('incut_period.csv', rows)


CONTACT_SPAN = (-1.2, 4.0)      # s，以进给开始为零点：下刀末段到进给建立之后


def _contact_case(args):
    """→ (各刀不受力的时间 s, 各刀 joint2 横向偏差的标准差 µm, 各长刀的平均偏移响应)."""
    source, seed = args
    free, arm, resp = [], [], []

    def add(t0, tf, force, ta, dev):
        k = (tf > t0 + CONTACT_SPAN[0]) & (tf < t0 + CONTACT_SPAN[1])
        free.append(np.diff(tf[k], append=tf[k][-1])[force[k] < 0.05].sum())
        arm.append(dev[(ta > t0 + CONTACT_SPAN[0]) & (ta < t0 + CONTACT_SPAN[1])].std())

    if source == 'gazebo':
        run = f'dob_contact_joint_s{seed}'
        trace, wrench, joints = (sm.read_csv(os.path.join(HERE, 'runs', run, f + '.csv'))
                                 for f in ('tool_trace', 'wrench', 'arm_state'))
        t, tf, fx, fy, ta, act, ref = (np.array([float(x[k]) for x in q]) for q, k in (
            (trace, 't'), (wrench, 't'), (wrench, 'fx'), (wrench, 'fy'), (joints, 't'),
            (joints, 'act_joint2'), (joints, 'ref_joint2')))
        for _, a, _, o in sm.cut_runs(trace):
            if o == 'h':
                add(t[a], tf, np.hypot(fx, fy), ta, 1e6 * (act - ref))
        resp = gazebo_responses(run)
    else:
        import friction_limit as fl
        jobs, hold, ff, plant = fl.setup('mu0.3', seed, True, 'DOB')
        cut = ps.SlotCut(ps.PluginInhomogeneity(seed), arm_motion='rigid' not in source)
        for rec in ps.simulate_wall(jobs, hold, cut, plant, ff):
            for span in cut_spans(rec):
                if span[3] == 'h':
                    add(span[1], rec['t'], np.hypot(rec['fx'], rec['fy']), rec['t'], rec['arm'])
                    resp.append((span[2] - span[1], feed_response(rec, span)))
    need = MIN_LENGTH / 0.0055 + RAMP + 1.0
    return free, arm, np.mean([y for d, y in resp if d >= need], axis=0)


def contact_loss(pool):
    cases = [(source, seed) for source in ('gazebo', 'offline replay', 'offline replay, rigid arm')
             for seed in (1, 2)]
    g, results = np.arange(0.0, 20.0, 0.1), pool.map(_contact_case, cases, chunksize=1)
    rows, k = [], (g >= 0.5) & (g <= 15.0)
    for (source, seed), (free, arm, y) in zip(cases, results):
        ref = results[seed - 1][2]                      # 同种子的 Gazebo 运行
        lags = np.arange(-1.0, 1.01, 0.05)
        rms = [math.sqrt(np.mean((np.interp(g[k] + s, g, y) - ref[k]) ** 2)) for s in lags]
        i = int(np.argmin(rms))
        rows.append(dict(source=source, seed=seed, cuts=len(free),
                         cuts_losing_contact=sum(x > 0.05 for x in free),
                         force_free_s=r(sum(free), 2), joint2_std_um=r(np.mean(arm), 1),
                         lowest_mm=r(np.nanmin(y), 2), lowest_at_s=r(g[np.nanargmin(y)], 1),
                         lag_s=r(lags[i], 2) + 0.0, rms_mm=r(rms[len(lags) // 2], 2),
                         rms_shifted_mm=r(rms[i], 2)))
        print(rows[-1], flush=True)
    write_csv('incut_contact.csv', rows)


# ---------------------------------------------------------------------------
# 6. 图
# ---------------------------------------------------------------------------
def figures():
    import figstyle as fs
    fig, ax = fs.subplots(1, 3, width='double', height=2.4)
    for name, role in (('P', 'baseline'), ('DOB', 'proposed')):
        for feed, lw, lab in ((None, 0.6, 'out of the wall'), (0.0055, 1.2, 'in the cut')):
            _, G = ps.HoldLoop(name, feed=feed).frequency(FREQ)
            ax[0].loglog(FREQ / 2 / math.pi, G, label=f'{name}, {lab}',
                         **fs.line(role if feed else ('neutral' if name == 'P' else 'alt'), lw=lw))
    fs.plain_log(ax[0])
    fs.plain_log(ax[0], 'x')
    ax[0].set_xlim(0.003, 25)
    ax[0].set_ylim(0.03, 60)
    ax[0].set_xlabel(fs.label('Frequency', 'Hz'))
    ax[0].set_ylabel(fs.label('Tool-tip compliance', 'mm/N'))
    ax[0].legend(loc='upper left')
    feeds = np.geomspace(0.0007, 0.0156, 18)
    for depth, role in ((0.035, 'proposed'), (0.020, 'alt'), (0.010, 'alt2')):
        slow, fast = [], []
        for v in feeds:
            m = ps.modes(ps.HoldLoop('DOB', feed=v, depth=depth).poles())
            slow.append(next((q[1] for q in m if q[0] < 0.6), float('nan')))
            fast.append(next((q[1] for q in m if q[0] > 5.0), float('nan')))
        ax[1].semilogx(feeds * 1e3, slow, label=f'{depth * 1e3:.0f} mm deep', **fs.line(role))
        ax[1].semilogx(feeds * 1e3, fast, **fs.line(role, lw=0.6))
    ax[1].axhline(0.0, **fs.line('reference', lw=0.6))
    fs.plain_log(ax[1], 'x')
    ax[1].set_xticks([1, 2, 5, 10])
    ax[1].set_ylim(-0.03, 0.72)
    ax[1].set_xlabel(fs.label('Feed rate', 'mm/s'))
    ax[1].set_ylabel('Damping ratio of the mode')
    ax[1].legend(loc='upper left')
    fs.note(ax[1], 'thick: 0.1–0.3 Hz mode\nthin: 6–15 Hz mode', x=0.98, y=0.98)
    taus = np.geomspace(0.08, 0.6, 14)
    for v, role in ((0.001, 'alt2'), (0.0055, 'proposed')):
        ax[2].plot(taus, [next(q[0] for q in ps.modes(ps.HoldLoop('DOB', feed=v, tau=t).poles())
                               if q[0] > 4.0) for t in taus],
                   label=f'model, {v * 1e3:g} mm/s', **fs.line(role))
    one = read_rows('incut_fast_mode.csv')
    ax[2].plot(*([float(x[k]) for x in one] for k in ('velocity_tau_s', 'gazebo_peak_hz')),
               label='Gazebo, single cuts', **fs.marker('baseline', ms=4))
    ax[2].set_ylim(0, 26)
    ax[2].set_xlabel(fs.label('Assumed velocity filter', 's'))
    ax[2].set_ylabel(fs.label('Frequency of the fast mode', 'Hz'))
    ax[2].legend(loc='lower left')
    fs.panel_labels(ax, ['Lateral force to tip deviation', 'Observer hold, damping',
                         'Fast mode vs. force-model filter'])
    fs.save(fig, os.path.join(HERE, 'fig_incut_linear.png'))

    fig, ax = fs.subplots(1, 3, width='double', height=2.3)
    trace, fits = read_rows('incut_ensemble_trace.csv'), read_rows('incut_ensemble.csv')
    for a, cfg in zip(ax, ('dob_f5.5', 'dob_f8.8', 'dob_contact')):
        q = [x for x in trace if x['config'] == cfg]
        t, y, e, s = (np.array([float(x[k]) for x in q])
                      for k in ('t_s', 'gazebo_mm', 'gazebo_sem_mm', 'offline_mm'))
        gz = next(x for x in fits if x['config'] == cfg and x['seeds'] == '1 2'
                  and x['source'] == 'gazebo')
        lin = next(x for x in fits if x['config'] == cfg and x['source'] == 'linear model')
        a.fill_between(t, y - e, y + e, color=fs.LIGHT, lw=0)
        a.plot(t, y, label=f"Gazebo, mean of {gz['cuts']} cuts",
               **fs.line('reference', lw=1.0, ls='-'))
        a.plot(t, s, label='offline replay, same seeds', **fs.line('proposed'))
        m = t >= FIT_START
        a.plot(t[m], linear_curve(t[m], y[m], lin), label='linear model, period and damping',
               **fs.line('baseline'))
        a.axhline(0.0, color=fs.GREY, lw=0.4)
        a.set_xlabel(fs.label('Time since feed start', 's'))
        a.set_ylim(-7.5, 9.0)
        a.legend(loc='upper right')
    ax[0].set_ylabel(fs.label('Tip deviation along the feed', 'mm'))
    fs.panel_labels(ax, ['Observer, 5.5 mm/s', 'Observer, 8.8 mm/s',
                         'Observer, 5.5 mm/s, corrected force'])
    fs.save(fig, os.path.join(HERE, 'fig_incut_ensemble.png'))
    replay_figure(fs)


def linear_curve(t, y, lin):
    """线性预测的频率与阻尼比下的阻尼正弦；幅值、相位与偏置取最小二乘（线性预测不给出它们）."""
    w, z = 2 * math.pi * float(lin['freq_hz']), float(lin['damping'])
    e, ph = np.exp(-z * w * (t - t[0])), w * math.sqrt(1 - z * z) * (t - t[0])
    A = np.column_stack([np.ones_like(t), e * np.cos(ph), e * np.sin(ph)])
    return A @ np.linalg.lstsq(A, y, rcond=None)[0]


def replay_figure(fs):
    rows, trace = read_rows('incut_replay.csv'), read_rows('incut_trace.csv')
    fig, ax = fs.subplots(1, 4, width='double', height=2.4,
                          gridspec_kw=dict(width_ratios=[1, 1, 1, 1.25]))
    for a, cfg in zip(ax, ('p_f5.5', 'dob_f5.5', 'dobff_f5.5')):
        run = os.path.join(HERE, 'runs', f'{cfg}_joint_s1')
        tr = sm.read_csv(os.path.join(run, 'tool_trace.csv'))
        dev = sm.tip_deviation(tr)
        idx = [k for k, x in enumerate(tr) if int(x['station']) == 1
               and x['phase'] in ('move', 'cut')]
        t = np.array([float(tr[k]['t']) for k in idx])
        t0 = t[[tr[k]['phase'] == 'cut' for k in idx]][0]
        a.plot(t - t0, dev[idx, 0], label='Gazebo', **fs.line('reference', ls='-', lw=1.0))
        q = [x for x in trace if x['config'] == cfg]
        ts, y = (np.array([float(x[k]) for x in q]) for k in ('t_s', 'along_mm'))
        a.plot(ts - station_cut_start(), y, label='offline', **fs.line('proposed', lw=0.7))
        a.set_xlim(-3, 25.5)
        a.set_ylim(*((-70, 12) if cfg[0] == 'p' else (-8, 8)))
        a.set_xlabel(fs.label('Time since feed start', 's'))
        a.set_xticks([0, 10, 20])
    ax[0].set_ylabel(fs.label('Along-wall tip deviation', 'mm'))
    ax[0].legend(loc='upper right')
    cfgs = [('dob_f5.5', 'DOB\n5.5'), ('dobff_f5.5', 'DOB+FF\n5.5'), ('dob_f8.8', 'DOB\n8.8'),
            ('dobff_f8.8', 'DOB+FF\n8.8')]
    for dx, src, role, lab in ((-0.27, 'gazebo', 'neutral', 'Gazebo'),
                               (0.0, 'offline base (paired)', 'proposed', 'offline'),
                               (0.27, 'offline one_tick (paired)', 'baseline',
                                'offline, old timing')):
        q = [(i, x) for i, (c, _) in enumerate(cfgs) for x in rows
             if x['config'] == c and x['source'] == src]
        ax[3].bar([i + dx for i, _ in q], [float(x['rms_mm']) for _, x in q], 0.25,
                  label=lab, **fs.bar(role))
    ax[3].set_xticks(range(len(cfgs)))
    ax[3].set_xticklabels([c[1] for c in cfgs], fontsize=7)
    ax[3].set_ylim(0, 5.3)
    ax[3].set_xlabel(fs.label('Hold law, feed rate', 'mm/s'))
    ax[3].set_ylabel(fs.label('RMS in horizontal cuts', 'mm'))
    ax[3].legend(loc='upper left')
    fs.panel_labels(ax, ['P', 'DOB', 'DOB + FF', 'All horizontal cuts'])
    fs.save(fig, os.path.join(HERE, 'fig_incut_replay.png'))


def station_cut_start():
    """联合规划第 1 站的进给开始时刻（自轨迹起点，5.5 mm/s）."""
    job = ps.station_jobs(load_plan('joint'), 0.0055)[1]
    return next(s.t0 for s in job.traj.segments if s.kind == 'cut')


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--only', default='',
                    help='timing | linear | gains | replay | period | contact | ensemble |'
                         ' figures')
    ap.add_argument('--jobs', type=int, default=2)
    ap.add_argument('--seeds', type=int, default=6, help='离线重放的种子数（1、2 与 Gazebo 配对）')
    ap.add_argument('--variants', nargs='*', default=[], help='只重放这些变体（与 --only replay 合用）')
    args = ap.parse_args()
    with mp.Pool(args.jobs) as pool:
        if args.only in ('', 'timing'):
            timing(pool)
        if args.only in ('', 'linear'):
            linear(pool)
        if args.only in ('', 'gains'):
            gains(pool)
        if args.only in ('', 'replay'):
            replay_all(pool, args.seeds, args.variants)
        if args.only in ('', 'period'):
            period_sources(pool)
        if args.only in ('', 'contact'):
            contact_loss(pool)
    if args.only in ('', 'ensemble'):
        ensemble()
    if args.only in ('', 'figures'):
        figures()


if __name__ == '__main__':
    main()
