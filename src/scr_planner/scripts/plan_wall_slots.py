#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线开槽规划（不需要 ROS）：墙面任务 YAML → 规划结果 YAML（执行器只读这个文件）.

  python3 src/scr_planner/scripts/plan_wall_slots.py <task.yaml> <plan.yaml>
      [--routes=rule|joint] [--partition=dp|cover|greedy|per_slot] [--order=sweep|slot_by_slot]
      [--time-model=traj_v1|traj_v2|cut_brick_v1|align_v3|align_v2|align_v1] [--no-negotiate]

--routes=rule（默认）：逐条槽按开槽规范代价选线，再划分停靠站；
--routes=joint：槽线与停靠站联合规划，最小化预测执行时间（task_plan.py，
docs/experiments/task_planning）。两者输出格式相同，执行器无需区分。逐条规划互相堵死时自动
转入协商式布线（multi_route.py）；--no-negotiate（或任务文件 options.negotiate: false）关闭它。
--time-model：时间模型预设（slot_plan.TIME_MODELS），默认为当前默认执行路径（机械臂连续
轨迹）的标定 traj_v1；align_v1 / align_v2 / align_v3 对应机械臂逐点执行，用于复现此前
执行路径下的报告数字。

规划后打印独立检查器（task_plan.plan_violations）的结果；规则路线不检查自交，报出 self_cross
时改用 --routes=joint。

规划结果包含：每条槽的正交折线、停靠站（按执行顺序）、每站底盘位姿与机械臂切割点、
预测执行时间。参考原点是 Gazebo 中的黄色定位标记（执行时先对位到它）。
"""
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
for d in (os.path.join(HERE, '..', 'python'),                       # 源码树
          os.path.join(HERE, '..', '..', 'share', 'scr_planner', 'python')):  # 安装树
    if os.path.isdir(d):
        sys.path.insert(0, d)

import slot_plan as sp  # noqa: E402
import task_plan as tp  # noqa: E402
from scr_planner_py import OrientedAStar  # noqa: E402

# Gazebo room.world 中黄色定位标记（与 NavigationCuttingTask.marker_position 一致）
MARKER_XY = (8.42, -3.9245)


def plan_file(task_file, partition=None, order=None, routes=None, time_model=None,
              negotiate=None):
    with open(task_file, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    scene, wall = sp.scene_from_config(cfg)
    robot = sp.RobotModel()
    opt = cfg.get('options', {})
    import numpy as np
    marker_u = float((np.array(MARKER_XY) - wall.p0) @ wall.t)
    plan = sp.plan_task(scene, wall, robot, OrientedAStar(),
                        restrict_to_reach=opt.get('restrict_to_reach', True),
                        retract_between_turns=opt.get('retract_between_turns', True),
                        partition=partition or opt.get('partition', 'dp'),
                        order=order or opt.get('order', 'sweep'), start_u=marker_u,
                        routes=routes or opt.get('routes', 'rule'),
                        negotiate=opt.get('negotiate') if negotiate is None else negotiate,
                        tm=sp.TimeModel.preset(time_model or opt.get('time_model', 'traj_v1')))
    return sp.plan_to_dict(plan, wall, robot, opt.get('duration', 2.0), scene=scene,
                           marker_u=marker_u), plan


def violations(task_file, plan):
    """规划结果的独立合规检查（task_plan.plan_violations）→ 不为 0 的分项."""
    with open(task_file, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    scene, _ = sp.scene_from_config(cfg)
    v = tp.plan_violations(scene, plan.slots, sp.RobotModel(),
                           cfg.get('options', {}).get('restrict_to_reach', True))
    return {k: n for k, n in v.items() if n}


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if len(args) < 2:
        print(__doc__)
        sys.exit(1)
    kw = dict(a[2:].split('=', 1) for a in sys.argv[1:] if a.startswith('--') and '=' in a)
    d, plan = plan_file(args[0], kw.get('partition'), kw.get('order'), kw.get('routes'),
                        kw.get('time-model'), False if '--no-negotiate' in sys.argv else None)
    with open(args[1], 'w', encoding='utf-8') as f:
        yaml.safe_dump(d, f, allow_unicode=True, sort_keys=False)
    print(f"{d['status']}: {len(d['slots'])} 条槽 {d['length']:.3f} m，{len(d['stations'])} 个停靠站 "
          f"({d['routes']} / {d['partition']} / {d['order']})，预测 {d['prediction']}")
    if d['status'] == 'success':
        bad = violations(args[0], plan)
        print('独立合规检查：' + (f'有违规 {bad}' if bad else '0 违规'))
    elif plan.verdict:
        why = '已证明在可切高度带内无解' if plan.verdict == 'infeasible' else '未找到，也未证明无解'
        print(f'没有合规方案：{why}；可改用替代方案（plan_alternatives，见 '
              'docs/experiments/room_planning）')
    sys.exit(0 if d['status'] == 'success' else 2)


if __name__ == '__main__':
    main()
