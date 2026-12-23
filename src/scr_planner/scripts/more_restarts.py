#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""协商式布线多重启几次，还能解出多少“未知”的墙（离线，不需要 ROS / Gazebo）.

取基准结果中既没有找到方案、也没有证明无解的墙，用同样的算法与参数（multi_route.Negotiation 的
默认值）从默认重启次数之后接着重启，每面墙做到第一次得到合规方案为止。重启序号就是随机数种子，
所以这与把默认重启次数直接调大等价。

  python3 src/scr_planner/scripts/more_restarts.py [--total 16] [--jobs 2]
      [--results docs/experiments/task_planning/two_stage/traj_v1/data/results.csv]
      [--out docs/experiments/task_planning/two_stage/more_restarts.csv]

--total 是连同默认次数在内的总重启次数。输出每面墙一行：结论、解出它的是第几次重启（从 1 起，含
默认的几次）、这里用掉的重启数与轮数、独立检查器的违规数、耗时。
"""
import argparse
import csv
import functools
import multiprocessing as mp
import os
import sys
import time
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import task_planning_benchmark as tb  # noqa: E402  同时把 python/ 加入搜索路径
import multi_route as mr  # noqa: E402
import task_plan as tp  # noqa: E402

TWO_STAGE = os.path.join(tb.REPO, 'docs', 'experiments', 'task_planning', 'two_stage')


def run(seed, total):
    """从第 Negotiation.restarts + 1 次重启开始，到解出或第 total 次为止."""
    planner, robot = tb._G['planner'], tb._G['robot']
    scene, meta, _ = tb.make_scene(seed)
    st, slots, index = {}, None, None
    t0 = time.perf_counter()
    for index in range(mr.Negotiation().restarts, total):
        slots = mr.negotiated_routes(scene, robot, planner, restarts=(index,), stats=st)
        if slots is not None:
            break
    row = dict(seed=seed, slots=meta['n_slots'], outcome='unknown' if slots is None else 'solved',
               solved_at_restart='' if slots is None else index + 1,
               extra_restarts=st['restarts'], iterations=st['iterations'],
               violations='' if slots is None
               else sum(tp.plan_violations(scene, slots, robot).values()))
    row['time_s'] = round(time.perf_counter() - t0, 1)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--results', default=os.path.join(TWO_STAGE, 'traj_v1', 'data', 'results.csv'))
    ap.add_argument('--out', default=os.path.join(TWO_STAGE, 'more_restarts.csv'))
    ap.add_argument('--total', type=int, default=16)
    ap.add_argument('--jobs', type=int, default=2)
    args = ap.parse_args()
    with open(args.results, encoding='utf-8') as f:
        seeds = [int(r['seed']) for r in csv.DictReader(f)
                 if r['method'] == 'joint' and r['verdict'] == 'unknown']
    rows = []
    with mp.Pool(min(args.jobs, 2), initializer=tb._init) as pool:
        for r in pool.imap(functools.partial(run, total=args.total), sorted(seeds)):
            rows.append(r)
            print(r, flush=True)
    tb.write(args.out, rows)
    won = [r for r in rows if r['outcome'] == 'solved']
    walls = Counter(r['slots'] for r in rows)
    print(f'{len(rows)} 面未知的墙，第 {mr.Negotiation().restarts + 1}–{args.total} 次重启再解出 '
          f'{len(won)} 面：' + '，'.join(f'{r["seed"]}（第 {r["solved_at_restart"]} 次）' for r in won))
    by_slots = '，'.join(f'{k} 条槽 {sum(r["slots"] == k for r in won)} / {n}'
                        for k, n in sorted(walls.items()))
    print(f'  按槽数：{by_slots}；违规合计 {sum(r["violations"] for r in won)}')


if __name__ == '__main__':
    main()
