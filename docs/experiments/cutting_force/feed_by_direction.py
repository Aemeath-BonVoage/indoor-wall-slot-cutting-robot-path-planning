#!/usr/bin/env python3
"""
每一刀按槽向取各自的进给上限时，切割段能省多少时间（第 11.1 节的估算，规划与执行都没有实现）.

  python3 docs/experiments/cutting_force/feed_by_direction.py      # 约 1 s → feed_by_direction.csv

现在的进给上限（cutting_force.feed_limit）按横槽、刀具在最不利位置求出，竖槽也用这个值。这里用同样的
三个数（主轴功率 67 %、μ = 0.3、安全系数 1.5）单独求竖槽的上限，再按已有规划中横、竖切割的长度
比较两种取法的切割时间。下刀、停顿与横移不变，没有计入。
"""
import csv
from dataclasses import replace
import glob
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from plant_sim import cf  # noqa: E402

POWER, MU, MARGIN = 0.67, 0.3, 1.5
PLANS = [os.path.join(HERE, '..', 'plan_validation', 'plans', f'plan_{x}.yaml')
         for x in ('joint', 'rule')] + \
    sorted(glob.glob(os.path.join(HERE, '..', 'other_walls', 'plans', '*.yaml')))


def vertical_limit(blade):
    """竖槽的进给上限（m/s）与所取约束；刀具位置取工作窗口内使所需摩擦最大的一处."""
    pf = cf.Platform()
    power = cf.max_feed_rate(blade, cf.SLOT_DEPTH, POWER * blade.spindle_power)
    spots = [replace(pf, tool_z=z, tool_y=y) for z in (0.1, 0.3, 0.5, 0.7, cf.WORST_TOOL_Z)
             for y in (-cf.WORST_TOOL_Y, 0.0, cf.WORST_TOOL_Y)]

    def grip(v):
        return MARGIN * max(
            cf.static_margins(cf.cut_wrench(blade, p, cf.SLOT_DEPTH, v, 'vertical', s),
                              p).mu_mecanum for p in spots for s in (1, -1)) <= MU
    if grip(power):
        return power, 'power'
    return cf._bisect_feed(grip, power), 'friction'


def lengths(path):
    """规划文件 → 横、竖切割长度（m）."""
    with open(path, encoding='utf-8') as f:
        plan = yaml.safe_load(f)
    h = v = 0.0
    for slot in plan['slots']:
        q = slot.get('cut_path') or []
        for (u0, v0), (u1, v1) in zip(q, q[1:]):
            h, v = h + abs(u1 - u0), v + abs(v1 - v0)
    return h, v


def main():
    blade = cf.BladeParams.for_material('brick')
    v_h = cf.feed_limit(blade, power_fraction=POWER, mu=MU, friction_margin=MARGIN).feed
    v_v, binding = vertical_limit(blade)
    print(f'烧结砖：横槽 {1e3 * v_h:.2f} mm/s，竖槽 {1e3 * v_v:.2f} mm/s（由 {binding} 决定）')
    rows = []
    for path in PLANS:
        h, v = lengths(path)
        now, each = (h + v) / v_h, h / v_h + v / v_v
        rows.append(dict(plan=os.path.splitext(os.path.basename(path))[0],
                         horizontal_m=round(h, 3), vertical_m=round(v, 3),
                         one_limit_s=round(now, 1), per_direction_s=round(each, 1),
                         change_pct=round(100 * (each / now - 1), 1)))
        print('  '.join(f'{k}={x}' for k, x in rows[-1].items()))
    with open(os.path.join(HERE, 'feed_by_direction.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


if __name__ == '__main__':
    main()
