#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""停靠站 DP 的“共用窗口边界”前提损失多少（离线，不需要 ROS / Gazebo）.

slot_plan.partition_dp 对给定槽线求精确最优划分，但窗口边界是所有槽共用的：一站切 [lo, hi) 内的
全部槽线。如果允许每条槽在相邻两站的重叠范围内各自选分界点，可能更省。本脚本固定槽线，求后一种
划分方式下的精确最优（separate_optimum），与 DP 的结果比较。只需检查联合规划没有达到下界的墙：
下界不依赖共用边界，已经达到下界的方案在任何划分方式下都不能再省。

  python3 src/scr_planner/scripts/shared_window_check.py <results.csv> <out.csv>
      [--time-model=traj_v1] [--jobs=2]

results.csv 为 task_planning_benchmark.py 的输出，只用它挑出有差距的墙（方案重新规划）。
输出每面墙一行：两种划分方式的预测时间与站数、下界；能更省的墙另列各站窗口左端（厘米栅格列）。
"""
import csv
import functools
import math
import multiprocessing as mp
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import task_planning_benchmark as tb  # noqa: E402  同时把 python/ 加入搜索路径
import slot_plan as sp  # noqa: E402
import task_plan as tp  # noqa: E402


def slot_spans(slots):
    """全部槽线直线段在列方向的投影 → (横段 [(a, b)]，a < b；竖段所在的列 [x])."""
    runs, verts = [], []
    for s in slots:
        c = tp.path_cells(s)
        for (x0, y0), (x1, y1) in zip(c[:-1], c[1:]):
            if x0 == x1:
                verts.append(x0)
            else:
                runs.append((min(x0, x1), max(x0, x1)))
    return runs, verts


def pieces_needed(wins, runs, verts, w):
    """给定各站窗口左端时，每段各自用最少的窗口 [L, L + w] 覆盖的小段总数；盖不住返回 None."""
    if any(not any(lo <= x <= lo + w for lo in wins) for x in verts):
        return None
    n = len(verts)
    for a, b in runs:
        pos = a
        while pos < b:
            ok = [lo for lo in wins if lo <= pos < lo + w]
            if not ok:
                return None
            n, pos = n + 1, max(ok) + w
    return n


def separate_optimum(runs, verts, w, t_station, t_piece, travel):
    """固定槽线、每条横段各自选分界点时的最短时间 → (时间, 各站窗口左端).

    时间 = 站数 × t_station + 小段数 × t_piece + travel(最左窗口左端, 最右窗口左端)。窗口为闭区间
    [L, L + w]；travel 随第一个参数增大、第二个参数减小而不增。

    给定各站位置后，每条横段用尽量少的站覆盖：从左端起，每次用“左端不超过当前位置的最靠右的
    站”。所以从左到右放站时，状态只需要（最后一站的位置 L，已开始未切完的横段各自切到哪里）：
    下一站放在 M 时，当前位置 < M 的横段必须用 L 这一站切到 L + w，其余的可以等下一站。下一站
    不能越过任何还没切的位置。第一站取最左端：再往左不会更省。
    只考虑整数位置不损失最优性：站位只受“窗口左端 ≤ 某个端点、或前面某一站的左端 + w”与“窗口
    右端 ≥ 某个端点”的约束，端点与 w 都是整数格；组合方式固定后时间只随首末两站的位置单调
    变化，取到边界上必为整数。全部槽线放得进一站时，站位在可行范围内滑动由 travel 处理。
    """
    xs = [x for r in runs for x in r] + list(verts)
    lo, hi = min(xs), max(xs)
    if hi - lo <= w:
        return t_station + t_piece * (len(runs) + len(verts)) + travel(lo, hi - w), [lo]
    best, end = math.inf, None
    layers, back = {lo: {(): 0.0}}, {}
    for left in range(lo, hi + 1):
        right = left + w
        ahead = min([x for x in verts if x > right] + [a for a, _ in runs if a >= right],
                    default=None)
        fresh = [(k, a) for k, (a, _) in enumerate(runs) if left <= a < right]
        for state, cost in layers.pop(left, {}).items():
            cost += t_station
            live = list(state) + fresh
            beyond = any(runs[k][1] > right for k, _ in live)
            if ahead is None and not beyond:                    # 剩下的都由这一站切完
                t = cost + t_piece * len(live) + travel(lo, left)
                if t < best:
                    best, end = t, (left, state)
                continue
            nexts = set(range(left + 1, (right if ahead is None else min(right, ahead)) + 1))
            if not beyond:                                      # 中间有空档：跳到下一处槽线，
                nexts |= {ahead} | set(range(max(right + 1, hi - w), ahead))   # 或作为末站靠左停
            for m in nexts:
                c, keep = cost, []
                for k, pos in live:
                    if pos < m:
                        c += t_piece
                        if runs[k][1] > right:
                            keep.append((k, right))
                    elif pos > runs[k][0]:
                        keep.append((k, pos))                   # 未开始的横段不必记
                s = tuple(sorted(keep))
                layer = layers.setdefault(m, {})
                if c < layer.get(s, math.inf) - 1e-12:
                    layer[s], back[m, s] = c, (left, state)
    wins, node = [], end
    while node is not None:
        wins.append(node[0])
        node = back.get(node)
    return best + t_piece * len(verts), wins[::-1]


def check_wall(seed, ref, tm):
    """重新规划一面墙，返回两种划分方式的比较（一行）."""
    planner, robot = tb._G['planner'], tb._G['robot']
    scene, meta, su = tb.make_scene(seed)
    slots, plan = tp.joint_routes(scene, tb.WALL, robot, planner, tm, su)
    t_dp = tb.exact_time(plan, tm)
    assert abs(t_dp - ref['t_joint']) < 1e-3, seed
    w = tp.window_cells(robot)
    off = robot.y_range[1] - robot.margin + sp.RES / 2          # 站中心 = 窗口左端 + off

    def travel(first, last):
        return sp.sweep_travel(first * sp.RES + off, last * sp.RES + off, su) / tm.v_strafe

    runs, verts = slot_spans(slots)
    cut = plan.length * tm.t_per_metre
    t, wins = separate_optimum(runs, verts, w, tm.t_settle, 4 * tm.t_point, travel)
    n = pieces_needed(wins, runs, verts, w)                     # 按站位重新计时，核对搜索结果
    assert abs(len(wins) * tm.t_settle + 4 * tm.t_point * n + travel(wins[0], wins[-1]) - t) < 1e-6
    t += cut
    assert ref['lower_bound'] - 1e-3 < t < t_dp + 1e-3, seed
    row = dict(seed=seed, slots=meta['n_slots'], t_dp=round(t_dp, 3), t_separate=round(t, 3),
               saving_s=round(max(t_dp - t, 0.0), 3), lower_bound=round(ref['lower_bound'], 3),
               stations_dp=len(plan.stations), stations_separate=len(wins))
    row['windows_separate'] = ' '.join(map(str, wins)) if row['saving_s'] > 0 else ''
    return row


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    kw = dict(a[2:].split('=', 1) for a in sys.argv[1:] if a.startswith('--') and '=' in a)
    if len(args) < 2:
        print(__doc__)
        sys.exit(1)
    tm = sp.TimeModel.preset(kw.get('time-model', 'traj_v1'))
    ref = {}
    with open(args[0], encoding='utf-8') as f:
        for r in csv.DictReader(f):
            if r['method'] in ('joint', 'lower_bound') and r['feasible'] == '1':
                key = 't_joint' if r['method'] == 'joint' else 'lower_bound'
                ref.setdefault(int(r['seed']), {})[key] = float(r['t_exact'])
    solved = [s for s, v in ref.items() if 't_joint' in v]
    todo = [s for s in sorted(solved) if ref[s]['t_joint'] - ref[s]['lower_bound'] > 0.01]
    rows = []
    with mp.Pool(min(int(kw.get('jobs', 2)), 2), initializer=tb._init) as pool:
        for r in pool.imap(functools.partial(_check, ref=ref, tm=tm), todo):
            rows.append(r)
            print(r, flush=True)
    tb.write(args[1], rows)
    won = [r for r in rows if r['saving_s'] > 0.05]
    print(f'{len(solved)} 面有方案的墙中 {len(rows)} 面没有达到下界；各槽分界点可以不同时，其中 '
          f'{len(won)} 面能省时间：' + '，'.join(
              f'{r["seed"]}（−{r["saving_s"]:.1f} s，'
              f'{"达到" if r["t_separate"] - r["lower_bound"] <= 0.01 else "仍高于"}下界）'
              for r in won))


def _check(seed, ref, tm):
    return check_wall(seed, ref[seed], tm)


if __name__ == '__main__':
    main()
