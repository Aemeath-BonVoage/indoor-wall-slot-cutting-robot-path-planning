#!/usr/bin/env python3
"""
换墙面验证：按固定规则选出 6 面随机墙并规划，结果在运行 Gazebo 之前存档.

  python3 select_walls.py                  # 约 10 min（单进程），不需要 ROS

此前的整墙运行都在同一份示例任务上。这里用 wall_gen.residential_wall 生成与 room3 南墙同宽
（4.85 m）的随机墙，种子从 SEED0 起逐个递增，任何实验都没有用过这一段种子。

一面墙可用的条件（全部与执行有关，不看预测的好坏）：
  1. 联合规划（traj_v1）有合规方案，独立检查 0 违规；
  2. 每个停靠站离墙角不小于 CORNER_M；
  3. 预测的各站耗时之和不超过 T_MAX（只为控制仿真时间）。
定位标记（tag36h11，0 / 2 / 4 号）与黄色方块作为障碍加入墙面，槽线不能切到它们；任务的线盒
与它们重叠时由生成器重新布局。

六个角色按 ROLES 的顺序各取一面：从 SEED0 开始找第一面满足条件、且还没有被前面的角色选中的墙。
输出：
  selection.csv     检查过的每个种子：是否可用、原因、满足哪些角色、被哪个角色选中
  walls/<角色>.yaml  任务文件（plan_wall_slots.py 可直接读取）
  plans/<角色>.yaml  规划结果（执行器读取的文件，含预测时间）
"""
import argparse
import csv
import os
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'scr_planner', 'python'))
import slot_plan as sp  # noqa: E402
import task_plan as tp  # noqa: E402
import wall_gen as wg  # noqa: E402
import wall_rules as wr  # noqa: E402
from scr_planner_py import OrientedAStar  # noqa: E402

SEED0, SEED_MAX = 50000, 50400
WIDTH = 485                         # cm，room3 南墙内表面长度
LEFT_END = (9.925, -3.925)          # map 系；面对南墙时左端是 x 大的一端
RIGHT_END = (5.075, -3.925)
MARKER_U = 1.505                    # m，参考标记（ID 0）的沿墙位置，执行时先对位到它
TAG_U = (1.505, 2.105, 2.705)       # m，标记地图中的 0 / 2 / 4 号
CORNER_M = 0.45
T_MAX = 300.0                       # s
TIME_MODEL = 'traj_v1'

# 标记外框 0.10 m 加白边；黄色方块与示例任务文件中的障碍相同（u, v, w, h，米）
MARKERS = [('黄色定位标记', 1.480, 0.575, 0.05, 0.05)] + [
    (f'AprilTag {i}', u - 0.06, 0.64, 0.12, 0.12) for i, u in zip((0, 2, 4), TAG_U)]


def marker_rects():
    cm = lambda v: int(round(v * 100))  # noqa: E731
    return [wr.Rect(cm(u), cm(v), cm(w), cm(h), 'box', lab) for lab, u, v, w, h in MARKERS]


def features(scene, plan, stats):
    """规划的特征，角色条件据此判断."""
    us = [s.u_c for s in plan.stations]
    hops = [abs(b - a) for a, b in zip(us, us[1:])]
    return dict(
        slots=len(scene.tasks), load_bearing=bool(scene.load_bearing), stations=len(us),
        u_min=round(min(us), 3), u_max=round(max(us), 3),
        direction='left' if us[-1] < us[0] else 'right', max_strafe=round(max(hops, default=0), 3),
        outside=round(max(TAG_U[0] - min(us), max(us) - TAG_U[-1], 0.0), 3),
        source=stats.get('source', ''), t_pred=round(plan.prediction['t_total'], 1))


ROLES = [
    ('left', '扫掠方向向左，且最左一站在参考标记左侧 1 m 以外（只有左侧没有标记可看）',
     lambda f: f['direction'] == 'left' and MARKER_U - f['u_min'] >= 1.0),
    ('strafe', '有一次相邻两站之间的横移大于 1 m', lambda f: f['max_strafe'] > 1.0),
    ('bearing', '承重墙，2 条槽以上', lambda f: f['load_bearing'] and f['slots'] >= 2),
    ('dense', '非承重墙，4 条槽', lambda f: not f['load_bearing'] and f['slots'] == 4),
    ('outside', '有停靠站在标记范围之外 0.8 m 以上', lambda f: f['outside'] >= 0.8),
    ('negotiated', '逐条规划无解、由协商式布线解出', lambda f: f['source'].startswith('negotiated')),
]


def make_scene(seed, planner, robot):
    marks = marker_rects()
    base = tp.standalone_routable(planner, robot)

    def with_marks(scene):
        s = wr.WallScene(scene.width, scene.height, scene.load_bearing,
                         list(scene.obstacles) + marks)
        s.tasks, s.circuits, s.task_boxes = scene.tasks, scene.circuits, scene.task_boxes
        s.start, s.goal, s.start_label, s.goal_label = s.tasks[0]
        return s

    def clear(scene):
        gap = wr.BOX_MARGIN
        return all(b.x + b.w + gap <= m.x or m.x + m.w + gap <= b.x
                   or b.y + b.h + gap <= m.y or m.y + m.h + gap <= b.y
                   for bs in scene.task_boxes for b in bs for m in marks)

    scene, meta = wg.residential_wall(
        seed, width=WIDTH, routable=lambda s, k: base(with_marks(s), k), accept=clear)
    return with_marks(scene), meta


def config(scene):
    cfg = wg.scene_to_config(scene, left_end=LEFT_END)
    cfg['wall']['right_end'] = list(RIGHT_END)
    cfg['options'] = dict(restrict_to_reach=True, retract_between_turns=True, duration=2.0,
                          partition='dp', order='sweep', routes='joint', time_model=TIME_MODEL)
    return cfg


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--seed-max', type=int, default=SEED_MAX)
    args = ap.parse_args()
    robot, planner = sp.RobotModel(), OrientedAStar()
    tm = sp.TimeModel.preset(TIME_MODEL)
    pending, rows = [r[0] for r in ROLES], []
    for d in ('walls', 'plans'):
        os.makedirs(os.path.join(HERE, d), exist_ok=True)
    for seed in range(SEED0, args.seed_max):
        t0 = time.time()
        row = dict(seed=seed, usable='no', reason='', roles='', chosen='')
        rows.append(row)
        try:
            scene, _ = make_scene(seed, planner, robot)
        except RuntimeError:
            row['reason'] = '放不下任务'
            continue
        cfg = config(scene)                       # 经任务文件往返一次，保证存档的文件能重现规划
        scene, wall = sp.scene_from_config(cfg)
        st = {}
        slots, plan = tp.joint_routes(scene, wall, robot, planner, tm, MARKER_U, stats=st)
        row['verdict'] = st['verdict']
        if plan is None:
            row['reason'] = '没有方案'
        else:
            f = features(scene, plan, st)
            row.update(f)
            bad = {k: v for k, v in tp.plan_violations(scene, slots, robot).items() if v}
            if bad:
                row['reason'] = f'违规 {bad}'
            elif f['u_min'] < CORNER_M or f['u_max'] > WIDTH / 100 - CORNER_M:
                row['reason'] = '停靠站离墙角太近'
            elif f['t_pred'] > T_MAX:
                row['reason'] = '预测时间超过上限'
            else:
                row['usable'] = 'yes'
                hit = [name for name, _, cond in ROLES if cond(f)]
                row['roles'] = ' '.join(hit)
                pick = next((r for r in pending if r in hit), None)
                if pick:
                    pending.remove(pick)
                    row['chosen'] = pick
                    plan.routes = 'joint'
                    head = (f'# 换墙面验证：{pick}（{dict((r[0], r[1]) for r in ROLES)[pick]}）\n'
                            f'# 由 select_walls.py 生成，种子 {seed}\n')
                    with open(os.path.join(HERE, 'walls', pick + '.yaml'), 'w') as g:
                        g.write(head)
                        yaml.safe_dump(cfg, g, allow_unicode=True, sort_keys=False)
                    d = sp.plan_to_dict(plan, wall, robot, 2.0, scene=scene, marker_u=MARKER_U)
                    with open(os.path.join(HERE, 'plans', pick + '.yaml'), 'w') as g:
                        yaml.safe_dump(d, g, allow_unicode=True, sort_keys=False)
        print(f"{seed}: {row['usable']} {row['reason']} {row['roles']} → {row['chosen'] or '-'}"
              f' ({time.time() - t0:.1f} s)', flush=True)
        if not pending:
            break
    cols = ['seed', 'usable', 'reason', 'verdict', 'source', 'slots', 'load_bearing', 'stations',
            'u_min', 'u_max', 'direction', 'max_strafe', 'outside', 't_pred', 'roles', 'chosen']
    with open(os.path.join(HERE, 'selection.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols, restval='')
        w.writeheader()
        w.writerows(rows)
    print(f'检查了 {len(rows)} 个种子，可用 {sum(r["usable"] == "yes" for r in rows)}；'
          + (f'没有选到：{pending}' if pending else '六个角色都已选到'))


if __name__ == '__main__':
    main()
