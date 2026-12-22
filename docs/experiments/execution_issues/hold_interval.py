#!/usr/bin/env python3
"""
里程计变慢或丢帧时三种定点保持做法的离线对照（第 6.7 节）.

  per_frame  每帧里程计推进一个设计周期（20 ms），不看实际间隔
  fallback   间隔的中位数偏离设计周期一半以上时退回比例控制并清空观测器（第 6.6 节的做法）
  interval   按时间戳之差推进：预测走过全部周期，校正增益按该间隔重新计算（现行做法）

对象为单轴速度环 k_in = 20 /s 的积分模型（三轴各一个，参数与 cutting_force/plant_sim.py 相同），
指令生效延迟 3 ms，仿真步长 1 ms。扰动取两种：机械臂空载运动的反作用力，和一刀切割的稳态
载荷（1 s 起 2 s 内加满，9 s 起 1 s 内撤除）。输出 hold_interval.csv、hold_interval_radius.csv
与 fig_hold_interval.png；约半分钟。

  python3 hold_interval.py
"""
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..'))
import figstyle as fs  # noqa: E402

from scr_arm_controller import disturbance_observer as do  # noqa: E402

T, H = 0.02, 0.001                       # 设计周期、仿真步长（秒）
K_IN, MASS, INERTIA = 20.0, 30.5, 0.92   # 速度环增益（1/s）、质量（kg）、转动惯量（kg·m²）
LATENCY = 0.003                          # 里程计时间戳到指令生效（秒）
LEVER_TIP = 0.735                        # 刀尖在 base_link 前方的距离（米）
LOAD = (-14.0, 15.9, 11.0)               # 一刀稳态切割的 F_x、F_y（N）与 M_z（N·m）
LAWS = ('per_frame', 'fallback', 'interval')


class Fallback:
    """间隔中位数偏离设计周期一半以上时退回比例控制，恢复后观测器从零开始."""

    def __init__(self, limits):
        self.dob, self.p = do.PlanarHold('dob', limits=limits), do.PlanarHold('p', limits=limits)
        self.intervals, self.ok = [], True

    def update(self, dev, interval):
        self.intervals = (self.intervals + [interval])[-10:]
        ok = (len(self.intervals) < 3
              or abs(float(np.median(self.intervals)) - T) <= 0.5 * T)
        if ok and not self.ok:
            self.dob.reset()
        self.ok = ok
        return (self.dob if ok else self.p).update(dev, None)


def make_law(name, limits):
    """→ f(偏差, 距上一帧的秒数) → 三轴速度指令."""
    if name == 'fallback':
        return Fallback(limits).update
    hold = do.PlanarHold('dob', limits=limits)
    if name == 'per_frame':
        return lambda dev, interval: hold.update(dev, None)
    return lambda dev, interval: hold.update(dev, None, steps=max(1, round(interval / T)))


def arm_reaction(t):
    """机械臂往复运动的反作用力与力矩（3–9 s），量级取自多站空切."""
    if not 3.0 <= t < 9.0:
        return 0.0, 0.0, 0.0
    s = t % 3.0
    a = 1.0 if s < 0.25 else (-1.0 if 0.4 <= s < 0.65 else 0.0)
    if int(t / 3.0) % 2:
        a = -a
    return 0.0, -1.9 * a, -1.9 * a * 0.462


def cutting_load(t):
    r = min(1.0, max(0.0, (t - 1.0) / 2.0)) - min(1.0, max(0.0, t - 9.0))
    return tuple(r * w for w in LOAD)


def simulate(name, stamps, wrench, limits, t_end):
    """给定里程计时间戳序列 → 刀尖处的沿墙位移（毫米，每 1 ms 一点）."""
    law = make_law(name, limits)
    p, v, cmd = [0.0] * 3, [0.0] * 3, (0.0,) * 3
    pending, out, i, last = [], [], 0, None
    for k in range(int(round(t_end / H))):
        t = k * H
        if i < len(stamps) and t >= stamps[i] - 1e-9:
            u = law(tuple(p), T if last is None else stamps[i] - last)
            pending.append((t + LATENCY, u))
            last, i = stamps[i], i + 1
        while pending and t >= pending[0][0]:
            cmd = pending.pop(0)[1]
        w = wrench(t)
        for j, m in enumerate((MASS, MASS, INERTIA)):
            v[j] += H * (K_IN * (cmd[j] - v[j]) + w[j] / m)
            p[j] += H * v[j]
        out.append((p[1] + LEVER_TIP * p[2]) * 1e3)
    return np.array(out)


def regular(period, slow_from, t_end):
    """slow_from 秒之前 50 Hz，之后每 period 秒一帧."""
    fast = [round(T * (k + 1), 6) for k in range(int(round(slow_from / T)))]
    n = int((t_end - slow_from) / period + 1e-9)
    return fast + [round(slow_from + period * (k + 1), 6) for k in range(n)]


def dropped(share, slow_from, t_end, rng):
    """slow_from 秒之后每帧以概率 share 丢失."""
    return [t for t in regular(T, slow_from, t_end) if t < slow_from or rng.random() >= share]


def spectral_radius(name, n):
    """每 n 个设计周期一帧时闭环一步映射的谱半径（偏航轴，k_p = 6 /s）."""
    model, wide = do.AxisModel(K_IN, T), do.AxisModel(K_IN, n * T)
    gain = np.asarray(do.bandwidth_gain(model if name == 'per_frame' else wide, 40.0))
    advance = 1 if name == 'per_frame' else n

    def plant(x, u, h):
        a = math.exp(-K_IN * h)
        g = (1.0 - a) / K_IN
        return np.array([x[0] + g * x[1] + (h - g) * u, a * x[1] + (1.0 - a) * u])

    def step(s):
        x, xh, old, new = s[:2], s[2:5].copy(), s[5], s[6]
        x = plant(plant(x, old, LATENCY), new, n * T - LATENCY)
        for i in range(advance):
            xh = model.Aa @ xh + model.Ba * (old if i == 0 else new)
        xh = xh + gain * (x[0] - xh[0])
        ahead = model.Aa @ xh + model.Ba * new
        return np.concatenate([x, xh, [new, -6.0 * ahead[0] - ahead[2]]])
    m = np.column_stack([step(np.eye(7)[:, j]) for j in range(7)])
    return float(np.abs(np.linalg.eigvals(m)).max())


def study():
    """两种扰动 × 间隔 / 丢帧比例 × 三种做法 → 结果行."""
    cases = [('50 Hz', lambda t0, end, rng: regular(T, t0, end))]
    cases += [(f'{ms} ms', lambda t0, end, rng, p=ms / 1e3: regular(p, t0, end))
              for ms in (40, 100, 200)]
    cases += [(f'{int(100 * s)} % lost', lambda t0, end, rng, s=s: dropped(s, t0, end, rng))
              for s in (0.5, 0.8)]
    rows = []
    for case, stamps in cases:
        for name in LAWS:
            rng = np.random.default_rng(5)
            peak, rest = [], []
            for _ in range(8):                      # 变慢的起点随机
                y = np.abs(simulate(name, stamps(3.0 + 3.0 * rng.random(), 12.0, rng),
                                    arm_reaction, (0.1, 0.1, 0.5), 12.0))
                peak.append(y.max())
                rest.append(y[-1000:].max())
            y = np.abs(simulate(name, stamps(5.0, 14.0, np.random.default_rng(5)),
                                cutting_load, (0.25, 0.25, 4.0), 14.0))
            rows.append({
                'odometry': case, 'law': name,
                'air_peak_median_mm': round(float(np.median(peak)), 2),
                'air_peak_max_mm': round(max(peak), 2), 'air_rest_max_mm': round(max(rest), 2),
                'load_steady_max_mm': round(float(y[7000:9000].max()), 2),
                'load_end_peak_mm': round(float(y[9000:].max()), 2),
                'load_rest_mm': round(float(y[-1000:].max()), 2)})
            print(rows[-1], flush=True)
    return rows


def write_csv(name, rows):
    with open(os.path.join(HERE, name), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def figure(radius):
    fig, (ax, bx) = fs.subplots(1, 2, width='double', height=2.3)
    style = {'per_frame': 'alt', 'fallback': 'baseline', 'interval': 'proposed'}
    text = {'per_frame': 'One design step per frame', 'fallback': 'Fallback to proportional',
            'interval': 'Interval-aware observer'}
    ms = [1e3 * T * r['frames'] for r in radius]
    for name in ('per_frame', 'interval'):
        ax.plot(ms, [r[name] for r in radius], **fs.line(style[name], marker=True),
                label=text[name])
    ax.axhline(1.0, color=fs.color('reference'), lw=0.6, ls=':')
    ax.set_xlabel(fs.label('Odometry interval', 'ms'))
    ax.set_ylabel('Closed-loop spectral radius')
    ax.set_xticks([20, 60, 100, 140, 180])
    ax.legend(loc='upper left')
    stamps = regular(0.1, 5.0, 14.0)
    t = np.arange(14000) * H
    for name in LAWS:
        y = simulate(name, stamps, cutting_load, (0.25, 0.25, 4.0), 14.0)
        bx.plot(t[::10], y[::10], **fs.line(style[name]), label=text[name])
    bx.plot([5.0, 5.0], [-30.0, 170.0], color=fs.color('reference'), lw=0.6, ls=':')
    bx.text(5.2, 170.0, 'Odometry at 10 Hz', ha='left', va='top')
    bx.set_xlabel(fs.label('Time', 's'))
    bx.set_ylabel(fs.label('Tool-tip displacement', 'mm'))
    bx.legend(loc='lower left')
    for a, letter in ((ax, 'a'), (bx, 'b')):
        fs.light_grid(a)
        fs.panel_label(a, letter)
    fs.save(fig, os.path.join(HERE, 'fig_hold_interval.png'))


if __name__ == '__main__':
    table = [{'frames': n, 'per_frame': round(spectral_radius('per_frame', n), 3),
              'interval': round(spectral_radius('interval', n), 3)} for n in range(1, 11)]
    print(table)
    write_csv('hold_interval_radius.csv', table)
    write_csv('hold_interval.csv', study())
    figure(table)
