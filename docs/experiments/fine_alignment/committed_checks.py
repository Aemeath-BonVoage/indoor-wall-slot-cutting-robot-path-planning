#!/usr/bin/env python3
"""
由仓库中已有的 Gazebo 记录核对两件事（不需要 ROS / Gazebo）.

  python3 docs/experiments/fine_alignment/committed_checks.py

1. 墙面闭环的实际控制周期：各次整墙运行的 ekf_trace.csv（每个控制周期一行，t 为仿真时间）在
   同一阶段内相邻两行的间隔，以及精对位对比实验 traces.csv 的间隔。/clock 为 10 Hz 的运行间隔
   都是 0.1 s 的整数倍 → loop_period.csv；/clock 改为 100 Hz 之后的运行（按数据区分：两成以上的
   间隔不是 0.1 s 的整数倍）另列分位数 → loop_period_clock100.csv，其中人为加重负载的短任务、
   技能服务器的矩阵运算改为单线程之后的运行（ONE_THREAD）各列一行；这组短任务中 /clock 为 10 Hz
   的那一版不是整墙运行，两张表都不计；
2. 编码器里程计下的精对位误差：execution_issues/runs/ 中 hold_align_*（/clock 10 Hz，3 个种子 ×
   4 个起点 × 2 种保持律）与 clock100_align_s*（/clock 100 Hz，另外 3 个种子 × 同样 4 个起点，
   扰动观测器保持）的 align_trials.csv → encoder_odometry.csv。
"""
import collections
import csv
import glob
import gzip
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EXPERIMENTS = os.path.join(HERE, '..')
TIP_REACH = 0.69        # m，刀尖在底盘前方的距离（精对位时）
# 单线程之后的运行：execution_issues/runs/blas1_* 与 other_walls/runs_height/ 的种子 54–56
ONE_THREAD = re.compile(r'blas1_|strafe_(low|high)_s5[4-6]$')


def read(path):
    op = gzip.open if path.endswith('.gz') else open
    with op(path, 'rt') as f:
        return list(csv.DictReader(f))


def write(name, rows):
    with open(os.path.join(HERE, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    for x in rows:
        print('  '.join(f'{k}={v}' for k, v in x.items()))


def period(dt):
    """间隔归到最近的 0.1 s 整数倍（容差 5 ms），不在容差内时返回 None."""
    k = round(dt, 1)
    return k if abs(dt - k) < 0.005 else None


def intervals(path):
    """一次整墙运行中，同一段闭环内相邻两个控制周期的间隔（s）."""
    r = read(path)
    dt = [float(b['t']) - float(a['t']) for a, b in zip(r[:-1], r[1:])
          if a['phase'] == b['phase']]
    return [x for x in dt if x < 0.6]                           # 更长的间隔是两段闭环之间


def loop_period():
    rows, total = [], collections.Counter()
    files = sorted(glob.glob(os.path.join(EXPERIMENTS, '**', 'ekf_trace.csv*'), recursive=True))
    topics, fast = collections.defaultdict(list), collections.defaultdict(list)
    for f in files:
        dt = intervals(f)
        if not dt:                                              # 一站都没有完成的启动
            continue
        parts = os.path.relpath(f, EXPERIMENTS).split(os.sep)
        if sum(period(x) is None for x in dt) > 0.2 * len(dt):  # /clock 为 100 Hz
            note = (' (extra load)' if 'intake' in parts else
                    ' (one BLAS thread)' if ONE_THREAD.match(parts[-2]) else '')
            fast[parts[0] + note].append(dt)
        elif 'intake' not in parts:
            topics[parts[0]].append(dt)
    for topic, runs in sorted(topics.items()):
        n = collections.Counter(period(x) for dt in runs for x in dt)
        total.update(n)
        rows.append(row(topic, len(runs), n))
    rows.append(row('all whole-wall runs', sum(map(len, topics.values())), total))
    # 精对位对比实验的估计历程（单独的一组试验，rtf := 2.5）
    r, n = read(os.path.join(EXPERIMENTS, 'alignment_robustness', 'traces.csv')), \
        collections.Counter()
    for a, b in zip(r[:-1], r[1:]):
        if (a['condition'], a['trial']) == (b['condition'], b['trial']):
            n[period(float(b['t']) - float(a['t']))] += 1
    rows.append(row('alignment_robustness (traces.csv)', len({(x['condition'], x['trial'])
                                                              for x in r}), n))
    write('loop_period.csv', rows)
    if fast:
        write('loop_period_clock100.csv', [quantiles(k, v) for k, v in sorted(fast.items())])


def quantiles(topic, runs):
    x = 1e3 * np.concatenate(runs)
    return dict(experiment=topic, runs=len(runs), intervals=len(x),
                median_ms=round(float(np.median(x))),
                p5_ms=round(float(np.percentile(x, 5))), p95_ms=round(float(np.percentile(x, 95))),
                max_ms=round(float(x.max())))


def row(topic, runs, n):
    m = sum(n.values())
    return dict(experiment=topic, runs=runs, intervals=m,
                period_0ms=n[0.0], period_100ms=n[0.1], period_200ms=n[0.2],
                other=m - n[0.0] - n[0.1] - n[0.2],
                share_100ms_pct=round(100.0 * n[0.1] / m, 1))


def encoder_odometry():
    runs = os.path.join(EXPERIMENTS, 'execution_issues', 'runs')
    trials = []
    for f in sorted(glob.glob(os.path.join(runs, 'hold_align_*', 'align_trials.csv'))):
        hold = os.path.basename(os.path.dirname(f)).split('_')[2]
        trials += [dict(x, hold=hold) for x in read(f)]
    clock100 = [x for f in sorted(glob.glob(os.path.join(runs, 'clock100_align_s*',
                                                         'align_trials.csv'))) for x in read(f)]
    rows = []
    for name, sel in (('p', [x for x in trials if x['hold'] == 'p']),
                      ('dob', [x for x in trials if x['hold'] == 'dob']), ('both', trials),
                      ('dob, clock 100 Hz', clock100)):
        if not sel:
            continue
        d, u, psi = (np.array([float(x[k]) for x in sel]) for k in (
            'normal_err_mm', 'lateral_err_mm', 'yaw_err_deg'))
        e = np.hypot(d, u)
        aim = np.abs(u - 1e3 * TIP_REACH * np.radians(psi))
        rows.append(dict(
            hold=name, trials=len(sel), success=sum(x['success'] == 'True' for x in sel),
            error_mean_mm=round(e.mean(), 2), error_std_mm=round(e.std(), 2),
            error_max_mm=round(e.max(), 2), above_1mm=int(np.sum(e > 1.0)),
            normal_abs_mean_mm=round(np.abs(d).mean(), 2),
            lateral_abs_mean_mm=round(np.abs(u).mean(), 2),
            lateral_yaw_correlation=round(float(np.corrcoef(u, psi)[0, 1]), 3),
            aim_error_mean_mm=round(aim.mean(), 2), aim_error_max_mm=round(aim.max(), 2)))
    write('encoder_odometry.csv', rows)


if __name__ == '__main__':
    loop_period()
    encoder_odometry()
