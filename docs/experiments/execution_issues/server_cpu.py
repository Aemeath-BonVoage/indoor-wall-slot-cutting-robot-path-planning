#!/usr/bin/env python3
"""
任务技能服务器占用的处理器时间：等进程出现，每 2 s 读一次 /proc，进程结束后写一行（第 12 节）.

  python3 server_cpu.py <标签> [次数]     # 与 Gazebo 运行同时启动，默认记录 1 次
  python3 server_cpu.py --solve           # 解 2 × 2 方程组时 BLAS 用几个线程、一次求解要等多久
                                          # （机器空闲时运行，约 35 s）

NumPy 装入时 OpenBLAS 随即创建工作线程，所以进程启动 0.5 s 之内出现的线程（主线程除外）按 BLAS
线程计。结果追加到 server_cpu.csv：标签、存活时间（墙钟）、处理器时间合计、其中 BLAS 线程的部分、
平均占用的核数。--solve 之外只用标准库。
"""
import csv
import glob
import multiprocessing
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'server_cpu.csv')
TICK = os.sysconf('SC_CLK_TCK')


def pid():
    p = subprocess.run(['pgrep', '-f', 'lib/scr_arm_controller/task_skill_server'],
                       capture_output=True, text=True).stdout.split()
    return int(p[0]) if p else None


def threads(p):
    """{线程号: (处理器时间, 启动时刻)}，单位 s；进程已结束时为空."""
    out = {}
    for f in glob.glob(f'/proc/{p}/task/*/stat'):
        try:
            with open(f, encoding='utf-8') as g:
                a = g.read().rsplit(')', 1)[1].split()
        except OSError:
            continue
        out[int(f.split('/')[4])] = ((int(a[11]) + int(a[12])) / TICK, int(a[19]) / TICK)
    return out


def record(label):
    while (p := pid()) is None:
        time.sleep(2.0)
    last = {}
    while (now := threads(p)):
        last.update(now)
        with open('/proc/uptime', encoding='utf-8') as f:
            end = float(f.read().split()[0])
        time.sleep(2.0)
    start = last[p][1]
    wall = end - start
    blas = [c for t, (c, s) in last.items() if t != p and s - start < 0.5]
    total = sum(c for c, _ in last.values())
    row = dict(label=label, wall_s=round(wall, 1), cpu_s=round(total, 1),
               blas_threads=len(blas), blas_cpu_s=round(sum(blas), 1),
               mean_cores=round(total / wall, 2))
    new = not os.path.exists(OUT)
    with open(OUT, 'a', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)
    print('  '.join(f'{k}={v}' for k, v in row.items()), flush=True)


def spin():
    while True:
        pass


def wait():
    """以每秒 15 次的频率调用时一次求解的耗时（右端 6 列）；线程数由环境变量给出."""
    import numpy as np
    a, b, ms = np.array([[2.0, 0.3], [0.3, 1.0]]), np.ones((2, 6)), []
    for _ in range(90):
        t = time.perf_counter()
        np.linalg.solve(a, b)
        ms.append(1000 * (time.perf_counter() - t))
        time.sleep(1.0 / 15)
    print(f'平均 {np.mean(ms):.2f} ms，95 % 分位 {np.percentile(ms, 95):.2f} ms', flush=True)


def solve():
    """按右端的列数测 np.linalg.solve 占用的核数，再测机器空闲与繁忙时一次求解的耗时."""
    import numpy as np
    a = np.array([[2.0, 0.3], [0.3, 1.0]])
    for columns, rate in ((1, 0), (2, 0), (4, 0), (6, 0), (9, 0), (6, 15)):
        b = np.ones((2, columns))
        time.sleep(0.5)                     # 等上一项的工作线程休眠
        cpu, wall, n = time.process_time(), time.perf_counter(), 0
        while time.perf_counter() - wall < (1.0 if rate else 0.3):
            np.linalg.solve(a, b)
            n += 1
            if rate:
                time.sleep(1.0 / rate)
        cpu, wall = time.process_time() - cpu, time.perf_counter() - wall
        print(f'2 x 2 方程，右端 {columns} 列，每秒 {n / wall:6.0f} 次：占用 {cpu / wall:.1f} 个核')
    cores = os.cpu_count()
    for busy in (0, cores - 1):
        load = [multiprocessing.Process(target=spin, daemon=True) for _ in range(busy)]
        for p in load:
            p.start()
        for n in (1, cores):
            print(f'另有 {busy} 个核被占用，BLAS {n} 个线程：', end='', flush=True)
            subprocess.run([sys.executable, __file__, '--wait'],
                           env=dict(os.environ, OPENBLAS_NUM_THREADS=str(n)), check=True)
        for p in load:
            p.terminate()


if __name__ == '__main__':
    if sys.argv[1] in ('--solve', '--wait'):
        solve() if sys.argv[1] == '--solve' else wait()
        sys.exit()
    for _ in range(int(sys.argv[2]) if len(sys.argv) > 2 else 1):
        record(sys.argv[1])
