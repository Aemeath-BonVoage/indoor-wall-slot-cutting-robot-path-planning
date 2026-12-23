#!/usr/bin/env python3
"""
里程计间隔来回变化时定点保持的线性稳定性（第 6.7 节）.

观测器按实际间隔推进并重新计算校正增益，每种间隔对应闭环的一个一步映射；间隔来回变化时是
这些映射的切换系统，每个间隔单独稳定不能推出切换时稳定。这里计算刀具在墙外、以及切割中
（烧结砖，进给 5.5 mm/s，用 cutting_force/plant_sim.py 的线性化）三种情形：

  constant     间隔固定为 1–10 个设计周期（20 ms）
  pattern      由 20 / 40 / 60 / 100 / 200 ms 组成、长度不超过 5 帧的全部循环
  random_loss  每帧以给定概率丢失（长序列的平均增长率）

并求出间隔固定时速度环增益最多可以比标称值大多少倍。没有计入限幅。
输出 hold_switching.csv 与 hold_switching_patterns.csv；约半分钟。

  python3 hold_switching.py
"""
import csv
import itertools
import math
import os
import sys

os.environ.setdefault('OMP_NUM_THREADS', '1')       # 矩阵很小，多线程 BLAS 只会更慢
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cutting_force'))
import plant_sim as ps  # noqa: E402

from scr_arm_controller import disturbance_observer as do  # noqa: E402

T, OMEGA_O, DELAY_STEPS = ps.T, 40.0, 1
PLANTS = {'outside': {}, 'cut_5.5mm_s': {'feed': 0.0055}}
INTERVALS = (1, 2, 3, 5, 10)            # 循环中的间隔（设计周期数）
MAX_FACTOR = 20.0                       # 速度环增益倍数的搜索上限


def law_map(law, n):
    """update(y, steps=n) 的线性映射：状态⁺ = F·状态 + b·y."""
    m = len(law.get_state())
    out = np.zeros((m, m + 1))
    for j in range(m + 1):
        law.set_state(np.eye(m + 1)[j, :m])
        law.unseen = 0
        law.update(float(j == m), steps=n)
        out[:, j] = law.get_state()
    return out[:, :m], out[:, m]


def one_step(n, k_factor=1.0, **plant):
    """间隔 n 个设计周期的一帧：对象、两轴控制律的状态 → 下一帧的状态."""
    A, B, _ = ps.linear_plant(k_in=k_factor * ps.K_IN, **plant)
    C = ps.measurement()
    model = do.AxisModel(ps.K_IN, T)
    laws = [do.AxisDOB(model, kp, 0.0, delay_steps=DELAY_STEPS,
                       gain=lambda k=1: do.bandwidth_gain(do.AxisModel(ps.K_IN, k * T), OMEGA_O))
            for kp in ps.KP[1:]]
    nx, m = len(A), len(laws[0].get_state())
    size = nx + 2 * m
    old, new = np.zeros((2, size)), np.zeros((2, size))
    for i in range(2):                  # 控制律状态的最后两个是上一条与最新一条指令
        old[i, nx + i * m + m - 2] = new[i, nx + i * m + m - 1] = 1.0
    A1, B1 = ps.zoh(A, B, ps.DEAD_TIME)             # 新指令生效之前
    A2, B2 = ps.zoh(A, B, n * T - ps.DEAD_TIME)
    G = np.zeros((size, size))
    G[:nx] = A2 @ (A1 @ np.eye(size)[:nx] + B1 @ old) + B2 @ new
    for i, law in enumerate(laws):
        k = slice(nx + i * m, nx + (i + 1) * m)
        F, b = law_map(law, n)
        G[k] = np.outer(b, C[i] @ G[:nx])
        G[k, k] += F
    return G


def radius(M):
    return float(np.abs(np.linalg.eigvals(M)).max())


def cycles(longest):
    """由 INTERVALS 组成的循环，轮换相同的只留一个，不含间隔不变的."""
    seen = set()
    for k in range(2, longest + 1):
        for p in itertools.product(INTERVALS, repeat=k):
            q = min(p[i:] + p[:i] for i in range(k))
            if q not in seen and len(set(q)) > 1:
                seen.add(q)
                yield q


def random_loss(G, share, rng, frames=20000):
    """每帧以概率 share 丢失时状态范数的平均增长率（1/s）."""
    v, s, t = rng.normal(size=len(G[1])), 0.0, 0
    for _ in range(frames):
        n = 1
        while n < 10 and rng.random() < share:
            n += 1
        v = G[n] @ v
        a = float(np.linalg.norm(v))
        v, s, t = v / a, s + math.log(a), t + n
    return s / (t * T)


def largest_factor(n):
    """间隔 n 个周期、刀具在墙外时，使闭环稳定的最大速度环增益倍数."""
    lo, hi = 1.0, MAX_FACTOR
    if radius(one_step(n, hi)) < 1.0:
        return f'>{hi:.0f}'
    for _ in range(20):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if radius(one_step(n, mid)) < 1.0 else (lo, mid)
    return f'{lo:.1f}'


def write_csv(name, rows):
    with open(os.path.join(HERE, name), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main():
    rows, worst = [], []
    for name, plant in PLANTS.items():
        G = {n: one_step(n, **plant) for n in range(1, 11)}
        for n, M in G.items():
            rows.append(dict(plant=name, case='constant', interval_ms=round(1e3 * n * T),
                             lost_share='', spectral_radius=round(radius(M), 3),
                             growth_per_s=round(math.log(radius(M)) / (n * T), 2),
                             velocity_gain_factor=largest_factor(n) if not plant else ''))
        found = []
        for q in cycles(5):
            M = np.eye(len(G[1]))
            for n in q:
                M = G[n] @ M
            found.append((radius(M), q))
        unstable = sum(r >= 1.0 for r, _ in found)
        print(f'{name}: {unstable} / {len(found)} 种循环发散')
        for r, q in sorted(found, reverse=True)[:max(unstable, 3)]:
            worst.append(dict(plant=name, patterns_checked=len(found), patterns_unstable=unstable,
                              intervals_ms='/'.join(str(round(1e3 * n * T)) for n in q),
                              cycle_ms=round(1e3 * T * sum(q)), factor_per_cycle=round(r, 3)))
        rng = np.random.default_rng(1)
        for share in (0.2, 0.5, 0.8):
            rows.append(dict(plant=name, case='random_loss', interval_ms='', lost_share=share,
                             spectral_radius='',
                             growth_per_s=round(random_loss(G, share, rng), 2),
                             velocity_gain_factor=''))
    write_csv('hold_switching.csv', rows)
    write_csv('hold_switching_patterns.csv', worst)
    for x in rows + worst:
        print('  '.join(f'{k}={v}' for k, v in x.items() if v != ''))


if __name__ == '__main__':
    main()
