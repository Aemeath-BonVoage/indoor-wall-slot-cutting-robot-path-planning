#!/usr/bin/env python3
"""400 面墙基准的适用范围：站位离墙端的距离、无解结论对高度带与栅格的依赖、合规路线的弯数.

1. 基准只检查槽线，不检查底盘能否站进墙角；这里按槽的端点算出站位离墙端的最大可能距离。
   端点处的站位必须让机械臂够到该端点，所以这个距离与停靠站怎样划分无关。
2. 对已证明无解的墙去掉机械臂可切的高度带（槽线可走整面墙高），用第二阶段重新求解。
3. 规划器的槽线走 1 cm 栅格，无解证明也只对栅格上的槽线成立。--any-position 在放宽的条件下重做证明，涵盖
   任意位置的直角折线（AnyPosition），并核对两个不在栅格上的方案（OFF_GRID）。

    nice python3 docs/experiments/task_planning/scope_checks.py [--jobs 3]
    nice python3 docs/experiments/task_planning/scope_checks.py --any-position [--solved]

输出 scope_checks.csv（每面墙一行）与 scope_any_position.csv，并打印汇总。--solved 对有方案的墙也做一遍
放宽的检查：它们都不应被判为无解。
"""
import argparse
import csv
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'scr_planner', 'python'))
import multi_route as mr  # noqa: E402
import slot_plan as sp  # noqa: E402
import task_plan as tp  # noqa: E402
import wall_gen as wg  # noqa: E402
import wall_rules as wr  # noqa: E402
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


PITCH = 2                       # AnyPosition 的格点：每厘米 2 个，间隔 0.5 cm


class AnyPosition(mr.RouteClasses):
    """对任意位置的直角折线重做无解证明；mr.RouteClasses 只涵盖 1 cm 栅格上的槽线.

    把一条合规槽线各拐点的坐标舍入到最近的格点。线盒中心与障碍外扩后的各边本来就在格点上，舍入
    又不改变坐标的大小次序，所以直线段仍在净距之外，从哪一侧绕过其他线盒也不变，类别因此不变。
    其余条件最多差一格：横槽不超过 50.5 cm；两个弯之间不短于 23.5 cm（这里取 23 cm）；圆弧随拐点平移不超过
    半格，离散化再差不超过半格，按净距少一格检查。于是任意位置的合规走法能取到的类别，格点上都能取到；
    格点上找不到相容的类别组合，这面墙在任意位置上都没有合规方案。反过来不成立。
    """

    def __init__(self, scene, robot):
        tasks = sp.scene_tasks(scene)
        self.scene, self.K, n = scene, len(tasks), PITCH
        self.tasks = [tuple((n * x + n // 2, n * y + n // 2) for x, y in t[:2]) for t in tasks]
        self.params = dict(scene.params(), bend_radius=n * int(wr.BEND_RADIUS) - 1)
        if self.params.get('max_run_x'):
            self.params['max_run_x'] = n * wr.H_RUN_MAX + 1
        exact, loose = ([self._free(k, robot, slack) for k in range(self.K)] for slack in (0, 1))
        for k, g in enumerate(exact):       # 在 1 cm 栅格的格心处应与规划栅格一致
            assert (g[n // 2::n, n // 2::n] == (sp.route_grid(scene, k, [], robot) < 253)).all()
        rows = np.flatnonzero(np.logical_or.reduce([g.any(axis=1) for g in loose]))
        ys = [y for t in self.tasks for _, y in t] + [int(y) for y in rows]
        self.lo, hi = min(ys), max(ys)
        self.grids, self.loose = ([g[self.lo:hi + 1] for g in gs] for gs in (exact, loose))
        self.land = {(k, i): (t[i][0], -t[i][1]) for k, t in enumerate(self.tasks) for i in (0, 1)}
        self.others = [[j for j in range(self.K) if j != k] for k in range(self.K)]
        self.masks = []
        for self.k in range(self.K):
            self.masks.append(self._reach(self.k))

    def _free(self, k, robot, slack):
        """槽 k 的中心线可以经过的格点；slack 为净距放宽的格数."""
        scene, n, e = self.scene, PITCH, wr.EDGE_MARGIN
        g = np.zeros((n * scene.height + 1, n * scene.width + 1), dtype=bool)
        lo, hi = (round(v * 100 * n) for v in robot.reach_band)
        lo, hi = max(lo, n * e), min(hi, n * (scene.height - e))
        g[lo - slack:hi + slack + 1, n * e - slack:n * (scene.width - e) + slack + 1] = True
        boxes = [b for j, pair in enumerate(scene.task_boxes) if j != k for b in pair]
        for o in scene.obstacles + boxes:
            r = o.grown(scene.margin_of(o, scene.circuit_of(k)))
            g[max(0, n * r.y + 1 + slack):max(0, n * (r.y + r.h) - slack),
              max(0, n * r.x + 1 + slack):max(0, n * (r.x + r.w) - slack)] = False
        return g

    def _arc_free(self, free, a, b, r):
        """圆弧按实际半径、放宽一格的净距检查."""
        return mr.RouteClasses._arc_free(self.loose[self.k], a, b, PITCH * int(wr.BEND_RADIUS))


# 不在 1 cm 栅格上的合规方案，拐角坐标为厘米：1023 在栅格上已证明无解；1052 在栅格上的联合规划达到下界，
# 把第一条槽的两段横槽降低 8 mm 后更短，停靠站与小段都不变。其余拐角在格心（.5）
OFF_GRID = {
    1023: [[(370.5, 30.5), (400.5, 30.5), (400.5, 68.5), (424.5, 68.5)],
           [(339.5, 30.5), (339.5, 79.9), (365.5, 79.9), (365.5, 50.0), (392.0, 50.0),
            (392.0, 79.9), (439.9, 79.9), (439.9, 30.5), (415.5, 30.5)],
           [(72.5, 30.5), (93.5, 30.5), (93.5, 68.5), (116.5, 68.5)],
           [(105.5, 30.5), (135.5, 30.5), (135.5, 79.5), (85.5, 79.5), (85.5, 55.0),
            (47.5, 55.0), (47.5, 30.5)]],
    1052: [[(198.5, 30.5), (198.5, 43.7), (234.5, 43.7), (234.5, 67.7), (284.5, 67.7),
            (284.5, 55.5)],
           [(134.5, 30.5), (89.5, 30.5), (89.5, 54.5), (42.5, 54.5), (42.5, 30.5),
            (20.5, 30.5)]],
}
RULES = ('BOX_MARGIN', 'OPENING_MARGIN', 'BEAM_MARGIN', 'EDGE_MARGIN', 'WEAK_CURRENT_SPACING',
         'SLOT_SPACING', 'BEND_RADIUS', 'H_RUN_MAX')


def violations_mm(scene, routes, robot):
    """在 1 mm 栅格上用 task_plan.plan_violations 检查一组槽线：场景与规则常量都放大 10 倍."""
    def big(o):
        return wr.Rect(10 * o.x, 10 * o.y, 10 * o.w, 10 * o.h, o.kind, o.label)

    fine = wr.WallScene(10 * scene.width, 10 * scene.height, scene.load_bearing,
                        [big(o) for o in scene.obstacles])
    fine.circuits = list(scene.circuits)
    fine.task_boxes = [tuple(map(big, pair)) for pair in scene.task_boxes]
    fine.tasks = [((10 * a[0] + 5, 10 * a[1] + 5), (10 * b[0] + 5, 10 * b[1] + 5), la, lb)
                  for a, b, la, lb in sp.scene_tasks(scene)]
    slots = []
    for k, route in enumerate(routes):
        cells = [(round(10 * x), round(10 * y)) for x, y in route]
        assert (cells[0], cells[-1]) == fine.tasks[k][:2], (k, cells, fine.tasks[k])
        slots.append(sp.Slot(f'S{k}', 'success', circuit=fine.circuit_of(k)))
        slots[-1].cut_path = [((x + 0.5) * 0.001, (y + 0.5) * 0.001) for x, y in cells]
    keep, res = {name: getattr(wr, name) for name in RULES}, sp.RES
    try:
        sp.RES = 0.001
        for name, v in keep.items():
            setattr(wr, name, 10 * v)
        return tp.plan_violations(fine, slots, robot)
    finally:
        sp.RES = res
        for name, v in keep.items():
            setattr(wr, name, v)


def check_any_position(job):
    seed, verdict = job
    robot, planner = sp.RobotModel(), OrientedAStar()
    scene, _ = wg.residential_wall(seed, routable=tp.standalone_routable(planner, robot))
    row = dict(seed=seed, load_bearing=int(scene.load_bearing), slots=len(scene.tasks),
               on_grid=verdict, any_position='', length_m='', violations='')
    if AnyPosition(scene, robot).infeasible:
        row['any_position'] = 'infeasible'
    if seed in OFF_GRID:
        found = violations_mm(scene, OFF_GRID[seed], robot)
        row['violations'] = sum(found.values())
        row['any_position'] = row['any_position'] or 'solved'
        row['length_m'] = round(sum(abs(b[0] - a[0]) + abs(b[1] - a[1]) for r in OFF_GRID[seed]
                                    for a, b in zip(r[:-1], r[1:])) / 100, 3)
    return row


def any_position(jobs, solved):
    todo = [v for v in verdicts() if v[1] == 'infeasible' or v[0] in OFF_GRID
            or solved and v[1] == 'solved']
    with ProcessPoolExecutor(jobs) as ex:
        rows = list(ex.map(check_any_position, todo))
    proof = [r for r in rows if r['on_grid'] == 'infeasible']
    wrong = [r['seed'] for r in rows
             if r['on_grid'] == 'solved' and r['any_position'] == 'infeasible']
    print(f'1 cm 栅格上已证明无解 {len(proof)} 面；任意位置仍证明无解 '
          f'{sum(r["any_position"] == "infeasible" for r in proof)} 面')
    for r in rows:
        if r['seed'] in OFF_GRID:
            print(f'种子 {r["seed"]}：栅格外的方案违规 {r["violations"]} 项，槽长 {r["length_m"]} m')
    if solved:
        print(f'有方案的墙 {sum(r["on_grid"] == "solved" for r in rows)} 面，误判为无解 {len(wrong)} 面')
    assert not wrong and all(r['violations'] in ('', 0) for r in rows), (wrong, rows)
    with open(os.path.join(HERE, 'scope_any_position.csv'), 'w', newline='',
              encoding='utf-8') as f:
        w = csv.DictWriter(f, rows[0].keys(), lineterminator='\n')
        w.writeheader()
        w.writerows(r for r in rows if r['on_grid'] == 'infeasible' or r['seed'] in OFF_GRID)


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
    ap.add_argument('--any-position', action='store_true', help='离开 1 cm 栅格后的无解证明')
    ap.add_argument('--solved', action='store_true', help='同时检查有方案的墙（约 20 min）')
    args = ap.parse_args()
    jobs = args.jobs
    if args.any_position:
        any_position(jobs, args.solved)
        return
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
