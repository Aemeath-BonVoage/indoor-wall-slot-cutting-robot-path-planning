#!/usr/bin/env python3
"""400 面墙基准的适用范围：站位离墙端的距离、无解结论对高度带的依赖、合规路线的弯数.

1. 基准只检查槽线，不检查底盘能否站进墙角；这里按槽的端点算出站位离墙端的最大可能距离。
   端点处的站位必须让机械臂够到该端点，所以这个距离与停靠站怎样划分无关。
2. 对已证明无解的墙去掉机械臂可切的高度带（槽线可走整面墙高），用第二阶段重新求解。

    nice python3 docs/experiments/task_planning/scope_checks.py [--jobs 3]

输出 scope_checks.csv（每面墙一行），并打印汇总。
"""
import argparse
import csv
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'scr_planner', 'python'))
import multi_route as mr  # noqa: E402
import slot_plan as sp  # noqa: E402
import task_plan as tp  # noqa: E402
import wall_gen as wg  # noqa: E402
from scr_planner_py import OrientedAStar  # noqa: E402

RESULTS = os.path.join(HERE, 'two_stage', 'traj_v1', 'data', 'results.csv')
SINGLE = os.path.join(HERE, '..', 'cpp_planner', 'wall_results.csv')
CLEAR_M = 0.45                  # 底盘中心到阴角的最小距离，与换墙面试验、房间级规划相同


def end_clearance(scene, robot):
    """各端点处站位离较近墙端的最大可能距离中最小的一个，米."""
    lo, hi = robot.y_range
    lo, hi = lo + robot.margin, hi - robot.margin      # u - u_c = -y，u_c ∈ [u + lo, u + hi]
    width, best = scene.width * 0.01, []
    for start, goal, _, _ in sp.scene_tasks(scene):
        for cell in (start, goal):
            u = (cell[0] + 0.5) * 0.01
            a, b = u + lo, u + hi
            mid = min(max(width / 2, a), b)            # 可选范围内离两端都最远的位置
            best.append(min(mid, width - mid))
    return min(best)


def check(job):
    seed, verdict = job
    robot, planner = sp.RobotModel(), OrientedAStar()
    scene, _ = wg.residential_wall(seed, routable=tp.standalone_routable(planner, robot))
    row = dict(seed=seed, load_bearing=int(scene.load_bearing), slots=len(scene.tasks),
               width_cm=scene.width, verdict=verdict,
               station_to_end_m=round(end_clearance(scene, robot), 3), without_band='')
    if verdict == 'infeasible':
        assert mr.RouteClasses(scene, robot, True).infeasible
        slots, row['without_band'] = mr.solve(scene, robot, planner, restrict_to_reach=False)
        if slots is not None:
            found = tp.plan_violations(scene, slots, robot, restrict_to_reach=False)
            assert not any(found.values()), (seed, found)
    return row


def verdicts():
    out = {}
    with open(RESULTS, encoding='utf-8') as f:
        for r in csv.DictReader(f):
            if r['method'] == 'joint':
                out[int(r['seed'])] = 'solved' if r['feasible'] == '1' else r['verdict']
    return sorted(out.items())


def bends():
    with open(SINGLE, encoding='utf-8') as f:
        n = [int(float(r['turns'])) for r in csv.DictReader(f)
             if r['method'] == 'cpp_rules' and r['wall'] == 'partition' and r['found'] == '1']
    print(f'单槽基准，非承重墙的合规路线 {len(n)} 条：平均 {sum(n) / len(n):.1f} 个弯，'
          f'多于两个弯的 {sum(v > 2 for v in n)} 条，最多 {max(n)} 个')


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--jobs', type=int, default=3)
    jobs = ap.parse_args().jobs
    with ProcessPoolExecutor(jobs) as ex:
        rows = list(ex.map(check, verdicts(), chunksize=4))
    with open(os.path.join(HERE, 'scope_checks.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, rows[0].keys(), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    solved = [r for r in rows if r['verdict'] == 'solved']
    near = [r for r in solved if r['station_to_end_m'] < CLEAR_M]
    proof = [r for r in rows if r['verdict'] == 'infeasible']
    print(f'有方案的墙 {len(solved)} 面，其中 {len(near)} 面至少有一站离墙端不足 {CLEAR_M} m')
    n = {v: sum(r['without_band'] == v for r in proof)
         for v in ('solved', 'infeasible', 'unknown')}
    print(f'已证明无解 {len(proof)} 面；去掉高度带后 {n["solved"]} 面有合规路线，'
          f'{n["infeasible"]} 面仍证明无解，{n["unknown"]} 面未知')
    bends()


if __name__ == '__main__':
    main()
