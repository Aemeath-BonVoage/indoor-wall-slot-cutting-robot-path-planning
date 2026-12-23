#!/usr/bin/env python3
"""
处理器繁忙时传感器数据接入的对照（第 11 节）：同一短任务在同样的额外负载下反复启动.

  bash run_intake.sh 2 0 9 before=~/scr_before_ws after=~/colcon_ws one_thread=~/scr_one_thread_ws
  python3 intake_load.py --summary runs/intake     # → intake_load.csv、fig_intake_load.{png,pdf}

三个版本：before 修正前的代码（只在日志中加了一行滞后统计）；after 当前代码；one_thread 当前
代码，只把里程计、激光、图像与 TF 的接收放回技能节点的执行器、里程计队列深度改回 50。各自编译
在单独的工作空间；run_intake.sh 按启动序号轮换先后，机器状态的慢变化均摊到各版本。

每次启动：整套无界面仿真 → 任务层就绪后开 --burn 个占满一个核的忙循环 → 执行联合规划的前
--stations 个停靠站（导航 → 精对位 → 逐站横移与空切）→ 结束。里程计打滑种子按启动序号取
--seed0、--seed0 + 1 …，各版本用同一组。--burn 的取值由只用 before 版本的预备试验定下（README）。

每次启动记录一行：
  outcome          complete 全部完成 / partial 中途失败 / none 一站都没有完成 / time_limit 超过
                   墙钟时限（记下此前完成的站数）/ not_ready 任务层没有就绪；
  max_lag_ms       技能服务器日志中里程计历史相对仿真时钟的最大滞后（精对位与各段横移）；
  wall_rate_hz     闭环期间每秒被采用的激光帧数（激光为 10 Hz）；
  stale_stops、stale_aborts、recoveries   因数据过期停车与中止的次数、行为树的恢复次数；
  failure          没有完成时，任务层日志中的最后一条错误。
主要指标为 max_lag_ms 与 wall_rate_hz（两两 Mann–Whitney 检验），其次为没有完成的比例（Fisher
精确检验）。max_est_err_mm 与 blind_cycles（横移中墙面估计与真值之差的最大值、相差超过 20 mm
的周期数）由记录器按到达时刻配对，记录器自己也会因负载而滞后，只作参考。
"""
import argparse
import csv
from itertools import combinations
from math import comb
import os
import re
import shutil
import signal
import statistics
import subprocess
import sys
import time

from scipy.stats import mannwhitneyu
import yaml

import sim_session as ss

PLAN = os.path.join(ss.REPO, 'docs', 'experiments', 'plan_validation', 'plans',
                    'plan_joint.yaml')
LAG = re.compile(r'里程计滞后：(\d+) 个周期，超过 100 ms 的 (\d+) 个，最大 (\d+) ms；'
                 r'墙面更新 (\d+) 次，历时 ([\d.]+) s')
STATION = re.compile(r'\[slot_plan_recorder\]: S(\d+)/\d+ (MoveToStation|RetractAtEnd)')
FIELDS = ('label', 'start', 'seed', 'burn', 'workspace', 'outcome', 'stations',
          'stations_done', 'recoveries', 'max_lag_ms', 'late_cycles', 'cycles', 'wall_rate_hz',
          'servo_time_s', 'stale_stops', 'stale_aborts', 'max_est_err_mm', 'blind_cycles',
          'attempts', 'load_before', 'swap_before_mb', 'real_time_factor', 'wall_time_s',
          'failure')
KEEP = ('meta.yaml', 'command.txt', 'run.log', 'task_layer.log', 'stations.csv', 'summary.yaml',
        'ekf_trace.csv')


def short_plan(path, n):
    with open(PLAN, encoding='utf-8') as f:
        plan = yaml.safe_load(f)
    plan['stations'] = plan['stations'][:n]
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(plan, f, allow_unicode=True, sort_keys=False)
    return path


def burners(n):
    return [subprocess.Popen([sys.executable, '-c', 'while True: pass'],
                             start_new_session=True) for _ in range(n)]


def swap_mb():
    with open('/proc/meminfo') as f:
        m = {k: int(v.split()[0]) for k, v in (x.split(':') for x in f)}
    return round((m['SwapTotal'] - m['SwapFree']) / 1024.0)


def workspace():
    """当前环境中 scr_arm_controller 所在工作空间的目录名（被测代码的来源）."""
    from ament_index_python.packages import get_package_prefix
    return os.path.basename(os.path.dirname(os.path.dirname(
        os.path.realpath(get_package_prefix('scr_arm_controller')))))


def record(args, s, out, plan):
    """执行任务，返回 (记录器退出码, 是否超过墙钟时限)."""
    with open(os.path.join(out, 'run.log'), 'w') as log:
        rec = subprocess.Popen(
            ['ros2', 'run', 'scr_planner', 'execute_slot_plan.py', plan, out,
             '--dry-run-gap=0.01'], env=s.env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        try:
            return rec.wait(timeout=args.timeout), False
        except subprocess.TimeoutExpired:
            os.killpg(rec.pid, signal.SIGINT)
        try:
            return rec.wait(timeout=30), True
        except subprocess.TimeoutExpired:
            os.killpg(rec.pid, signal.SIGKILL)
            return rec.wait(), True


def one_start(args, k, attempt):
    out = os.path.join(os.path.abspath(args.out), f'{args.label}_{k:02d}')
    shutil.rmtree(out, ignore_errors=True)      # 任务层没有就绪的上一次尝试
    os.makedirs(out)
    seed = args.seed0 + k
    meta = {'label': args.label, 'start': k, 'seed': seed, 'burn': args.burn,
            'workspace': workspace(), 'stations': args.stations,
            'attempts': attempt, 'ready': False}
    launch = [f'odom_seed:={seed}'] + args.launch
    plan = short_plan(os.path.join(out, 'plan.yaml'), args.stations)
    with open(os.path.join(out, 'command.txt'), 'w') as f:
        f.write('intake_load.py ' + ' '.join(sys.argv[1:]) + f'  # start {k}, seed {seed}\n')
    t0 = time.time()
    with ss.Session(out, launch) as s:
        meta['ready'], dt = s.wait_ready(240.0)
        if meta['ready']:
            meta.update(load_before=round(os.getloadavg()[0], 2), swap_before_mb=swap_mb())
            load = burners(args.burn)
            try:
                meta['exit_code'], meta['timed_out'] = record(args, s, out, plan)
            finally:
                for p in load:
                    p.kill()
                    p.wait()
        text = s.log_text()
    with open(os.path.join(out, 'task_layer.log'), 'w') as g:
        g.writelines(x + '\n' for x in text.split('\n')
                     if '[task_skill' in x or '[task_executor' in x)
    for fn in os.listdir(out):
        if fn not in KEEP:
            os.remove(os.path.join(out, fn))
    meta['wall_time_s'] = round(time.time() - t0, 1)
    with open(os.path.join(out, 'meta.yaml'), 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    print(row(out), flush=True)
    return meta['ready']


def last_error(text):
    found = re.findall(r'\[(?:ERROR|FATAL)\] \[[\d.]+\] \[[\w.]+\]: ([^\n]+)', text)
    return found[-1].strip()[:80] if found else ''


def finished_stations(d):
    """没有结果文件时，由记录器的反馈日志得到已完成的站数：下一站开始移动即上一站完成."""
    path = os.path.join(d, 'run.log')
    if not os.path.exists(path):
        return 0
    with open(path, encoding='utf-8', errors='replace') as f:
        seen = STATION.findall(f.read())
    return max((int(i) + (phase == 'RetractAtEnd') for i, phase in seen), default=0)


def row(d):
    with open(os.path.join(d, 'meta.yaml')) as f:
        r = yaml.safe_load(f)
    y = {}
    if os.path.exists(os.path.join(d, 'summary.yaml')):
        with open(os.path.join(d, 'summary.yaml')) as f:
            y = yaml.safe_load(f)
    r['stations_done'] = y.get('stations_done', finished_stations(d))
    r['recoveries'] = y.get('recoveries', '')
    if y.get('wall_time_s'):
        r['real_time_factor'] = round(y['sim_time_s'] / y['wall_time_s'], 2)
    r['outcome'] = ('not_ready' if not r['ready'] else
                    'complete' if r['stations_done'] == r['stations'] else
                    'time_limit' if r.get('timed_out') else
                    'partial' if r['stations_done'] else 'none')
    with open(os.path.join(d, 'task_layer.log'), encoding='utf-8', errors='replace') as f:
        text = f.read()
    lags = [m for m in LAG.findall(text) if int(m[0])]
    if lags:
        t = sum(float(m[4]) for m in lags)
        r.update(cycles=sum(int(m[0]) for m in lags), late_cycles=sum(int(m[1]) for m in lags),
                 max_lag_ms=max(int(m[2]) for m in lags), servo_time_s=round(t, 1),
                 wall_rate_hz=round(sum(int(m[3]) for m in lags) / t, 2) if t else '')
    r['stale_stops'] = len(re.findall(r'，停车等待$', text, re.M))
    r['stale_aborts'] = len(re.findall(r'，持续 [\d.]+ s，中止', text))
    r['failure'] = '' if r['outcome'] == 'complete' else last_error(text)
    p = os.path.join(d, 'ekf_trace.csv')
    if os.path.exists(p):
        with open(p) as f:
            e = [abs(float(x['u']) - float(x['true_u'])) * 1e3 for x in csv.DictReader(f)
                 if x['phase'] == 'move' and x['true_u'] not in ('', 'nan')]
        r['max_est_err_mm'] = round(max(e), 1) if e else ''
        r['blind_cycles'] = sum(v > 20.0 for v in e)
    return {k: r.get(k, '') for k in FIELDS}


def fisher(a, n, b, m):
    """2 × 2 表的 Fisher 精确检验（双侧）：a / n 与 b / m."""
    def p(x):
        return comb(n, x) * comb(m, a + b - x) / comb(n + m, a + b)
    lo, hi = max(0, a + b - m), min(n, a + b)
    return sum(p(x) for x in range(lo, hi + 1) if p(x) <= p(a) * (1 + 1e-9))


def figure(rows, labels, out):
    sys.path.insert(0, os.path.join(ss.REPO, 'docs'))
    import figstyle as fs
    names = {'before': 'before', 'one_thread': 'after, sensors on\nthe skill executor',
             'after': 'after'}
    role = {'before': 'baseline', 'after': 'proposed', 'one_thread': 'alt'}
    fig, ax = fs.subplots(1, 2, width='double', height=2.3)
    for j, label in enumerate(labels):
        g = [r for r in rows if r['label'] == label and r['max_lag_ms'] != '']
        for a, key in zip(ax, ('max_lag_ms', 'wall_rate_hz')):
            v = [float(r[key]) for r in g]
            done = [r['outcome'] == 'complete' for r in g]
            kw = fs.marker(role.get(label, 'alt2'), ms=3.8)
            for i, (x, ok) in enumerate(zip(v, done)):
                dx = 0.36 * (i / max(len(v) - 1, 1) - 0.5)
                a.plot(j + dx, x, **dict(kw, mfc=kw['color'] if ok else 'white'))
            if v:
                a.plot([j - 0.26, j + 0.26], [statistics.median(v)] * 2, color=fs.BLACK, lw=0.8)
    ax[0].set_yscale('log')
    fs.plain_log(ax[0], 'y')
    ax[0].axhline(600, color=fs.color('reference'), lw=0.6, ls=':')
    ax[0].set_ylabel(fs.label('Largest odometry lag', 'ms'))
    ax[1].set_ylabel(fs.label('LiDAR updates used', '1/s'))
    ax[1].set_ylim(0, 10.5)
    for a in ax:
        a.set_xticks(range(len(labels)))
        a.set_xticklabels([names.get(x, x) for x in labels])
        a.set_xlim(-0.5, len(labels) - 0.5)
    fs.note(ax[1], 'open: task not completed', x=0.98, y=0.04, va='bottom')
    fs.panel_labels(ax)
    fs.save(fig, out)


def summary(root):
    rows = [row(os.path.join(root, d)) for d in sorted(os.listdir(root))
            if os.path.exists(os.path.join(root, d, 'meta.yaml'))]
    with open(os.path.join(ss.HERE, 'intake_load.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    labels = [x for x in ('before', 'one_thread', 'after') if any(r['label'] == x for r in rows)]
    done, values = {}, {}
    for label in labels:
        g = [r for r in rows if r['label'] == label]
        done[label] = (sum(r['outcome'] != 'complete' for r in g), len(g))
        lag = [r['max_lag_ms'] for r in g if r['max_lag_ms'] != '']
        rate = [r['wall_rate_hz'] for r in g if r['wall_rate_hz'] != '']
        values[label] = (lag, rate)
        print(f'{label}: {len(g)} 次启动，'
              + '、'.join(f'{o} {n}' for o in ('complete', 'partial', 'none', 'time_limit',
                                              'not_ready')
                         if (n := sum(r['outcome'] == o for r in g))))
        print(f'  最大滞后（每次启动）中位数 {statistics.median(lag):.0f} ms，范围 {min(lag)}–'
              f'{max(lag)} ms；采用的激光帧中位数 {statistics.median(rate):.2f}，范围 '
              f'{min(rate):.2f}–{max(rate):.2f} /s；停车 {sum(r["stale_stops"] for r in g)}，中止 '
              f'{sum(r["stale_aborts"] for r in g)}，恢复 '
              f'{sum(int(r["recoveries"] or 0) for r in g)}')
    for a, b in combinations(labels, 2):
        p = [mannwhitneyu(x, y, alternative='two-sided', method='exact').pvalue
             for x, y in zip(values[a], values[b])]
        print(f'{a} 对 {b}：最大滞后 p = {p[0]:.2g}，采用的激光帧 p = {p[1]:.2g}（Mann–Whitney）；'
              f'没有完成 {done[a][0]}/{done[a][1]} 对 {done[b][0]}/{done[b][1]}，'
              f'p = {fisher(*done[a], *done[b]):.3f}（Fisher）')
    figure(rows, labels, os.path.join(ss.HERE, 'fig_intake_load.png'))


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--label', default='after')
    ap.add_argument('--workspace', default='', help='被测工作空间的目录名；与当前环境不符时退出')
    ap.add_argument('--burn', type=int, default=2)
    ap.add_argument('--starts', type=int, default=10)
    ap.add_argument('--first', type=int, default=0, help='起始序号（续跑用）')
    ap.add_argument('--stations', type=int, default=4)
    ap.add_argument('--seed0', type=int, default=21)
    ap.add_argument('--timeout', type=float, default=1200.0, help='执行任务的墙钟时限（秒）')
    ap.add_argument('--launch', action='append', default=[], metavar='KEY:=VALUE')
    ap.add_argument('--out', default=os.path.join(ss.HERE, 'runs', 'intake'))
    ap.add_argument('--summary', metavar='DIR')
    args = ap.parse_args()
    if args.summary:
        return summary(args.summary)
    if args.workspace and workspace() != args.workspace:
        sys.exit(f'当前环境的 scr_arm_controller 来自 {workspace()}，不是 {args.workspace}')
    for k in range(args.first, args.starts):
        for attempt in range(1, 4):
            if one_start(args, k, attempt):
                break


if __name__ == '__main__':
    main()
