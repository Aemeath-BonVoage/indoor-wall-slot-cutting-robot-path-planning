#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用扩展后的检查器复核房间级规划报告中已有的方案（离线，不需要 ROS / Gazebo）.

docs/experiments/room_planning/data/ 中的 200 个房间与 106 面墙的替代方案由逐条规划得到，当时的
检查器不检查同一条槽的自交（task_plan.self_conflicts）。本脚本
  1. 按原来的设置（关闭协商式布线，即 --no-negotiate）重新规划，除耗时外逐列与提交的 CSV 比较；
  2. 列出现在的检查器报出违规的墙与替代方案；
  3. 用当前的默认设置（协商式布线开启，不接受自交的槽线）重新规划这些墙。

  python3 src/scr_planner/scripts/self_crossing_recheck.py [--jobs 2]

输出 docs/experiments/room_planning/self_crossing_recheck.csv，每个有违规的方案一行；提交的
data/ 不改动。
"""
import argparse
import csv
import io
import multiprocessing as mp
import os
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import infeasible_walls_benchmark as ib  # noqa: E402  同时把 python/ 加入搜索路径
import room_planning_benchmark as rb  # noqa: E402
import plan_alternatives as pa  # noqa: E402
import room_gen as rg  # noqa: E402
import room_plan as rp  # noqa: E402
import task_plan as tp  # noqa: E402
import wall_gen as wg  # noqa: E402

ROOMS = os.path.join(rb.REPO, 'docs', 'experiments', 'room_planning')
TIME_COLUMNS = ('plan_s', 'diag_s', 'alt_s', 'gen_s', 'link_s', 'walls_s', 'instance_s')
VIOLATION_COLUMNS = ('violations', 'viol+', 'viol-')


def read(name):
    with open(os.path.join(ROOMS, 'data', name), encoding='utf-8') as f:
        return list(csv.DictReader(f))


def as_text(rows, fields):
    """按 CSV 的写法转成字符串，便于与读回的提交数据比较."""
    f = io.StringIO()
    w = csv.DictWriter(f, fieldnames=fields)
    w.writeheader()
    w.writerows(rows)
    f.seek(0)
    return list(csv.DictReader(f))


def compare(name, rows):
    """→ 除耗时与违规外不同的单元格数；行数或列不一致直接报错."""
    old = read(name)
    fields = list(old[0])
    extra = {k for r in rows for k in r} - set(fields)
    assert len(old) == len(rows) and not extra, (name, len(old), len(rows), extra)
    columns = [k for k in fields if k not in TIME_COLUMNS + VIOLATION_COLUMNS and k[:3] != 'ms_']
    diff = Counter(k for a, b in zip(old, as_text(rows, fields)) for k in columns if a[k] != b[k])
    was = sum(float(r[k] or 0) for r in old for k in VIOLATION_COLUMNS if k in fields)
    print(f'{name}：{len(rows)} 行 × {len(columns)} 列，不同 {sum(diff.values())} 处 {dict(diff)}；'
          f'提交数据中的违规合计 {was:g}', flush=True)
    return sum(diff.values())


def room_wall(seed, name, negotiate):
    """重新规划一个房间中的一面墙 → (状态, 预测作业时间, 各项违规)."""
    tp.NEGOTIATE = negotiate
    pl, robot, tm = rb._G['planner'], rb._G['robot'], rb._G['tm']
    room = rg.residential_room(seed, routable=tp.standalone_routable(pl, robot))
    floor = rp.FloorMap(room.boundary, room.floor_obstacles)
    walls, fixed, protected, _ = rp.apply_links(room, robot, pl)
    i = [w.name for w in walls].index(name)
    r = rp.plan_wall(i, walls[i], floor, robot, pl, tm, fixed[i], protected[i])
    return r.status, r.options['+'].service, r.violations(robot, '+')


def alternative(seed, tier, negotiate):
    """重新求一面墙某一级排序第一的替代方案 → (状态, 预测时间, 各项违规)."""
    tp.NEGOTIATE = negotiate
    pl, robot, tm = ib._G['planner'], ib._G['robot'], ib._G['tm']
    scene, _ = wg.residential_wall(seed, routable=tp.standalone_routable(pl, robot))
    alt = next(a for a in pa.alternatives(scene, robot, pl) if pa.TIERS[a.tier] == tier)
    plan = pa.finalize(alt, ib.WALL, robot, pl, tm)
    return plan.status, plan.prediction['t_total'], pa.check(alt, scene, robot)


def replan(kind, seed, name, slots, first_ranked):
    """同一面墙在两种设置下各规划一次 → 输出的一行."""
    fn = room_wall if kind == 'room' else alternative
    row = dict(source=kind, seed=seed, name=name, slots=slots, first_ranked=first_ranked)
    for tag, negotiate in (('', False), ('_default', True)):
        status, t, v = fn(seed, name, negotiate)
        row.update({f'status{tag}': status, f't_pred{tag}': round(t, 1),
                    f'self_cross{tag}': v['self_cross'],
                    f'other_violations{tag}': sum(v.values()) - v['self_cross']})
    print(row, flush=True)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=2)
    ap.add_argument('--out', default=os.path.join(ROOMS, 'self_crossing_recheck.csv'))
    args = ap.parse_args()
    jobs, setup = min(args.jobs, 2), ('traj_v1', False)

    with mp.Pool(jobs, initializer=rb._init, initargs=setup) as pool:
        done = pool.map(rb.run, [int(r['seed']) for r in read('rooms.csv')], chunksize=1)
    walls = [w for _, ws in done for w in ws]
    n_diff = compare('rooms.csv', [r for r, _ in done]) + compare('walls.csv', walls)
    planned = [w for w in walls if 'viol+' in w]
    bad = [('room', w['seed'], w['wall'], w['slots'], '') for w in planned
           if w['viol+'] or w['viol-']]
    print(f'  有方案的墙 {len(planned)} 面 {dict(Counter(w["status"] for w in planned))}，'
          f'其中有违规的 {len(bad)} 面', flush=True)

    with mp.Pool(jobs, initializer=ib._init, initargs=setup) as pool:
        seeds = [int(r['seed']) for r in read('infeasible_walls.csv')]
        done = pool.map(ib.run, seeds, chunksize=1)
    alts = [r for _, rs in done for r in rs]
    n_diff += compare('infeasible_walls.csv', [w for w, _ in done])
    n_diff += compare('infeasible_alternatives.csv', alts)
    first = {w['seed']: w['best_tier'] for w, _ in done}
    feasible = [r for r in alts if r['feasible']]
    bad_alt = [('alternative', r['seed'], r['tier'], r['slots'],
                int(first[r['seed']] == r['tier'])) for r in feasible if r['violations']]
    print(f'  可行的替代方案 {len(feasible)} 个（{sum(map(bool, first.values()))} 面墙），其中有违规的 '
          f'{len(bad_alt)} 个，属于排序第一的 {sum(b[-1] for b in bad_alt)} 个', flush=True)

    rb._init(*setup)
    ib._init(*setup)
    rows = [replan(*b) for b in bad + bad_alt]
    rb.write(args.out, rows)
    print(f'与提交数据不同的单元格合计 {n_diff}；默认设置下重新规划后仍有违规的 '
          f'{sum(r["self_cross_default"] + r["other_violations_default"] > 0 for r in rows)} 个')


if __name__ == '__main__':
    main()
