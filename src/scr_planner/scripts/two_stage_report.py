#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""两阶段联合规划（逐条规划 → 协商式布线 / 无解证明）与已发表基线的统计和作图.

  python3 src/scr_planner/scripts/two_stage_report.py [out_dir] [--verify-proof]

out_dir 默认 docs/experiments/task_planning/two_stage，读取其下由 task_planning_benchmark.py 写的
  traj_v1/data、align_v3/data、cut_brick_v1/data   400 面墙（种子 1000–1399），随机引线点
  traj_v2/data                                    同样的墙，重新标定的时间模型
  nearest_feed/data                               同样的墙，就近引线（traj_v1）
并与引入第二阶段之前提交的 results.csv 逐列比较（COMMITTED）。

输出（out_dir 下）：
  identity.csv      逐条规划阶段与此前结果是否逐列相同，第二阶段改动了哪些墙
  solved.csv        各槽数：逐条规划 / 协商 / 已证明无解 / 未知
  second_stage.csv  逐条规划无解的每面墙一行：结论、耗时、绕行、与替代方案的比较
  planning_time.csv 规划耗时，按结论分组（traj_v1）
  waterfall.csv     逐槽划分 → 集合覆盖 → DP → 联合规划 → 下界，四个时间模型
  certificates.csv  已证明最优的比例，按总体（task_planning_report.certificates）
  recalibration.csv 换成重新标定的时间模型后方案有变化的墙（traj_v1 → traj_v2）
  fig_two_stage、fig_waterfall、fig_second_stage_example（PNG 与 PDF，样式见 docs/figstyle）
--verify-proof：在全部有方案的多槽非承重墙上重新规划，核对方案满足无解证明所用的条件（该条件是
必要条件，任何一个反例都说明证明有错），约 5 min。

以及 docs/experiments/room_planning/second_stage_recheck.csv（此前诊断的归类 × 本次结论）。
"""
import csv
import os
import sys
from collections import Counter

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from task_planning_report import (BY_CONSTRUCTION, CERT, REPO, boot_ci, by_seed,  # noqa: E402
                                  certificates, load, print_certificates, setup_mpl, write_csv)

DOCS = os.path.join(REPO, 'docs', 'experiments')
COMMITTED = {'traj_v1': os.path.join(DOCS, 'arm_trajectory', 'benchmark', 'data'),
             'align_v3': os.path.join(DOCS, 'task_planning', 'align_v3', 'data'),
             'cut_brick_v1': os.path.join(DOCS, 'cutting_force', 'benchmark', 'data')}
MODEL_EN = {'align_v3': 'Point to point\n(align_v3)', 'traj_v1': 'Continuous, 50 mm/s\n(traj_v1)',
            'cut_brick_v1': 'Brick, 5.5 mm/s\n(cut_brick_v1)'}
STEPS = ('per_slot', 'set_cover', 'current', 'joint', 'lower_bound')
STEP_EN = {'per_slot': 'Per-slot partition', 'set_cover': 'Minimum set cover + sweep',
           'current': 'Segment-aware DP + sweep', 'joint': 'Joint route choice',
           'lower_bound': 'Lower bound (largest possible saving)'}
STEP_ROLE = {'per_slot': 'neutral', 'set_cover': 'alt2', 'current': 'baseline',
             'joint': 'proposed', 'lower_bound': 'reference'}
SAME = ('feasible', 't_exact', 'stations', 'points', 'travel_m', 'length_m', 'turns', 'searches',
        'evaluations', 'source')
OUTCOMES = ('sequential', 'negotiated', 'infeasible', 'unknown')
OUTCOME_EN = {'sequential': 'Solved, sequential', 'negotiated': 'Solved, negotiated',
              'infeasible': 'Proven infeasible', 'unknown': 'Unknown'}
OUTCOME_ROLE = {'sequential': 'proposed', 'negotiated': 'alt', 'infeasible': 'baseline',
                'unknown': 'neutral'}


def read(path):
    """results.csv → {种子: {方法: 行}}；source、verdict、routes 保持字符串."""
    with open(os.path.join(path, 'results.csv'), encoding='utf-8') as f:
        raw = list(csv.DictReader(f))
    rows = load(os.path.join(path, 'results.csv')) if 'routes' not in raw[0] else None
    if rows is None:
        text = ('method', 'source', 'model', 'verdict', 'routes')
        rows = [{k: (float(v) if v not in ('', None) and k not in text else v)
                 for k, v in r.items()} for r in raw]
    return by_seed(rows)


def compliant(row):
    return row['feasible'] == 1 and not row['violations']


def outcome(m):
    """一面墙的结论：逐条规划已合规 / 协商得到 / 已证明无解 / 未知."""
    if compliant(m['joint_seq']):
        return 'sequential'
    if compliant(m['joint']):
        return 'negotiated'
    return m['joint']['verdict']


# ---------------------------------------------------------------------------
# 与引入第二阶段之前的结果对照
# ---------------------------------------------------------------------------
def identity(model, S):
    old = read(COMMITTED[model])
    diff = {k: 0 for k in SAME}
    for s in S:
        for m, m_old in (('per_slot', 'per_slot'), ('current', 'current'), ('joint_seq', 'joint')):
            for k in SAME:
                diff[k] += S[s][m].get(k) != old[s][m_old].get(k)
    seq = [s for s in S if S[s]['joint_seq']['feasible'] == 1]
    clean = [s for s in seq if compliant(S[s]['joint_seq'])]
    same = [s for s in clean if S[s]['joint']['routes'] == S[s]['joint_seq']['routes'] and
            S[s]['joint']['t_exact'] == S[s]['joint_seq']['t_exact']]
    crossed = [s for s in seq if s not in clean]
    row = dict(time_model=model, walls=len(S), columns_compared=len(SAME),
               rows_differing_from_committed=sum(diff.values()), solved_sequential=len(seq),
               compliant_extended_check=len(clean), identical_with_second_stage=len(same),
               self_crossing_walls=' '.join(map(str, crossed)),
               self_crossing_now=' '.join(
                   f"{s}:{S[s]['joint_seq']['t_exact']:.1f}->{S[s]['joint']['t_exact']:.1f}"
                   for s in crossed if S[s]['joint']['feasible'] == 1))
    print(f'  {model}: {row}')
    return row


# ---------------------------------------------------------------------------
# 解出的墙数
# ---------------------------------------------------------------------------
def solved_table(S, feeds):
    rows = []
    for k in (1, 2, 3, 4, 'all'):
        c = Counter(outcome(S[s]) for s in S if k in ('all', int(S[s]['joint']['slots'])))
        n = sum(c.values())
        rows.append(dict(feeds=feeds, slots=k, walls=n, **{o: c[o] for o in OUTCOMES},
                         solved=c['sequential'] + c['negotiated'],
                         solved_pct=round(100 * (c['sequential'] + c['negotiated']) / n, 1)))
    print(f'  {feeds}: {rows[-1]}')
    return rows


def timing(S, out):
    """规划耗时（秒）：逐条规划解出的墙、协商解出的墙、无方案的墙."""
    groups = {o: [S[s]['joint']['plan_ms'] / 1000 for s in S if outcome(S[s]) == o]
              for o in OUTCOMES}
    rows = [dict(outcome=o, walls=len(v), median_s=round(float(np.median(v)), 2),
                 p95_s=round(float(np.percentile(v, 95)), 1), max_s=round(max(v), 1))
            for o, v in groups.items() if v]
    write_csv(os.path.join(out, 'planning_time.csv'), rows)
    for r in rows:
        print('  ', r)
    return groups


def second_stage(S):
    """逐条规划没有合规方案的每面墙：结论、绕行，与此前替代方案的比较.

    此前的替代方案（room_planning 报告 A 节）以最左端点为起点计时，这里改用与基准相同的起点
    （随机的定位标记位置）重新求它的预测时间，才能与协商方案比较。
    """
    import multi_route as mr
    import plan_alternatives as pa
    import slot_plan as sp
    import task_plan as tp
    import task_planning_benchmark as tb
    tb._init()
    pl, robot = tb._G['planner'], tb._G['robot']
    with open(os.path.join(DOCS, 'room_planning', 'data', 'infeasible_walls.csv'),
              encoding='utf-8') as f:
        diag = {int(r['seed']): r for r in csv.DictReader(f)}
    rows = []
    for s in sorted(S):
        o = outcome(S[s])
        if o == 'sequential':
            continue
        j, lb = S[s]['joint'], S[s]['lower_bound']
        r = dict(seed=s, slots=int(j['slots']), outcome=o, restarts=int(j['restarts']),
                 iterations=int(j['iterations']), plan_s=round(j['plan_ms'] / 1000, 2),
                 lower_bound=round(lb['t_exact'], 1))
        scene, _, su = tb.make_scene(s)
        if o == 'negotiated':
            # 每条槽单独（没有其他槽）时规则路线的长度与弯数，作为绕行的参照
            alone = [pl.plan(sp.route_grid(scene, k, [], robot), a, b, **scene.params())
                     for k, (a, b, _, _) in enumerate(scene.tasks)]
            length = sum(abs(q[0] - p[0]) + abs(q[1] - p[1]) for x in alone
                         for p, q in zip(x['corners'][:-1], x['corners'][1:])) / 100
            r.update(t_pred=round(j['t_exact'], 1),
                     gap_pct=round(100 * (j['t_exact'] / lb['t_exact'] - 1), 1),
                     length_m=round(j['length_m'], 2),
                     length_ratio=round(j['length_m'] / length, 3),
                     turns=int(j['turns']), turns_alone=sum(x['turns'] for x in alone),
                     arc_two_sided=int(j['arc_two_sided']))
        if o == 'infeasible':
            # 去掉横槽长度与弯曲半径两条规则后仍然无解 → 只由线盒位置、间距与高度带决定
            free = dict(scene.params(), max_run_x=0, bend_radius=0)
            r['proof'] = ('crossing' if mr.RouteClasses(scene, robot, params=free).infeasible
                          else 'rules')
        d = diag.get(s)
        if d:
            r.update(diagnosed_cause=d['cause'], min_remove=int(d['min_remove']),
                     alternative=d['best_tier'], alternative_cost=d['best_cost'])
        if d and o == 'negotiated' and d['best_tier']:
            tm = sp.TimeModel.preset('traj_v1')
            tp.NEGOTIATE = False                     # 与得到替代方案时的规划器相同
            alt = pa.alternatives(scene, robot, pl)[0]
            assert pa.TIERS[alt.tier] == d['best_tier'], s
            plan = pa.finalize(alt, tb.WALL, robot, pl, tm, su)
            tp.NEGOTIATE = True
            r['alternative_t_pred'] = round(tb.exact_time(plan, tm), 1)
        rows.append(r)
    return rows


def verify_proof(S):
    """有合规方案的墙不应被证明无解，且方案的类别必须在可达集合里并两两相容."""
    import itertools

    import multi_route as mr
    import slot_plan as sp
    import task_plan as tp
    import task_planning_benchmark as tb
    pl, robot, tm = tb._G['planner'], tb._G['robot'], sp.TimeModel.preset('traj_v1')
    n = 0
    for s in sorted(S):
        j = S[s]['joint']
        if j['load_bearing'] or j['slots'] < 2 or not compliant(j):
            continue
        scene, _, su = tb.make_scene(s)
        slots, _ = tp.joint_routes(scene, tb.WALL, robot, pl, tm, su, phases=(0,), passes=0)
        if slots is None:                     # 只在其他窗口相位上才有解
            slots, _ = tp.joint_routes(scene, tb.WALL, robot, pl, tm, su, passes=0)
        rc = mr.RouteClasses(scene, robot)
        cls = [rc.route_class(k, tp.path_cells(x)) for k, x in enumerate(slots)]
        assert not rc.infeasible, s
        assert all(rc.masks[k] >> c & 1 for k, c in enumerate(cls)), s
        assert all(rc.compatible(a, cls[a], b, cls[b])
                   for a, b in itertools.combinations(range(rc.K), 2)), s
        n += 1
    print(f'无解证明的必要条件：{n} 面有方案的多槽非承重墙全部满足')


def recheck(rows, out):
    """此前按“单独放松哪条规则就可行”给出的归类 × 本次结论."""
    causes = ('staircase_in_band', 'band_only', 'strong_weak_spacing', 'unresolved')
    table = []
    for c in causes + ('all',):
        rs = [r for r in rows if 'diagnosed_cause' in r and c in ('all', r['diagnosed_cause'])]
        n = Counter(r['outcome'] for r in rs)
        table.append(dict(diagnosed_cause=c, walls=len(rs), solved=n['negotiated'],
                          proven_infeasible=n['infeasible'],
                          crossing=sum(r.get('proof') == 'crossing' for r in rs),
                          unknown=n['unknown'],
                          had_alternative=sum(bool(r['alternative']) for r in rs),
                          solved_with_alternative=sum(bool(r['alternative']) and
                                                      r['outcome'] == 'negotiated' for r in rs)))
        print('  ', table[-1])
    write_csv(os.path.join(out, 'second_stage_recheck.csv'), table)
    ours = [r for r in rows if r['outcome'] == 'negotiated' and r.get('alternative')]
    d = np.array([r['t_pred'] - r['alternative_t_pred'] for r in ours])
    rel = np.array([100 * (r['t_pred'] / r['alternative_t_pred'] - 1) for r in ours])
    print(f'  协商解出且此前有替代方案的 {len(ours)} 面：协商方案的预测时间比替代方案'
          f'多 {np.median(d):.1f} s（中位，{np.median(rel):.1f} %；均值 {d.mean():.1f} s），更长 '
          f'{int((d > 0).sum())} 面、更短 {int((d < 0).sum())} 面；替代方案级别 '
          f'{Counter(r["alternative"] for r in ours)}')
    for key in ('gap_pct', 'length_ratio', 'turns', 'turns_alone', 'iterations'):
        v = [r[key] for r in rows if r['outcome'] == 'negotiated']
        print(f'  {key}: 中位 {np.median(v):.3g}，最大 {max(v):.3g}')
    neg = [r for r in rows if r['outcome'] == 'negotiated']
    print(f'  圆弧双向都净空的 {sum(r["arc_two_sided"] == 0 for r in neg)} / {len(neg)} 面；'
          f'第一次重启解出 {sum(r["restarts"] == 1 for r in neg)} 面')
    print('  不在此前名单中的墙', [r['seed'] for r in rows if 'diagnosed_cause' not in r])


# ---------------------------------------------------------------------------
# 基线瀑布与证书
# ---------------------------------------------------------------------------
def waterfall(model, S):
    rows = []
    paired = [s for s in S if all(compliant(S[s][m]) for m in STEPS[:-1])]
    for group, seeds in (('all', paired),
                         ('partition', [s for s in paired if not S[s]['joint']['load_bearing']]),
                         ('partition_multi', [s for s in paired if S[s]['joint']['slots'] >= 2 and
                                              not S[s]['joint']['load_bearing']])):
        T = {m: np.array([S[s][m]['t_exact'] for s in seeds]) for m in STEPS}
        prev = None
        for m in STEPS:
            r = dict(time_model=model, group=group, n=len(seeds), method=m,
                     t_mean=round(float(T[m].mean()), 2),
                     stations_mean=round(float(np.mean([S[s][m]['stations'] for s in seeds])), 2),
                     points_mean=round(float(np.mean([S[s][m]['points'] for s in seeds])), 2))
            for ref, tag in ((prev, 'step'), ('per_slot', 'vs_per_slot'),
                             ('set_cover', 'vs_set_cover')):
                if ref is None or ref == m or STEPS.index(ref) > STEPS.index(m):
                    continue
                d = T[ref] - T[m]
                rel = 100 * d / T[ref]
                lo, hi = boot_ci(rel, np.mean)
                r.update({f'{tag}_s': round(float(d.mean()), 2),
                          f'{tag}_pct': round(float(rel.mean()), 2),
                          f'{tag}_lo': round(lo, 2), f'{tag}_hi': round(hi, 2),
                          f'{tag}_slower': int((d < -0.05).sum())})
                if (ref, m) in BY_CONSTRUCTION:     # 容差 1 ms：窗口右边界相差 1e-6 m
                    assert (d > -1e-3).all(), (model, ref, m)
            rows.append(r)
            prev = m
        by = {r['method']: r for r in rows if r['group'] == group}
        for m in STEPS[1:]:                         # 占联合规划全部节省的比例
            by[m]['share_of_joint_pct'] = round(
                100 * by[m]['vs_per_slot_pct'] / by['joint']['vs_per_slot_pct'], 1)
        print(f"  {model} [{group}, n = {len(seeds)}] 相对逐槽划分：" + '，'.join(
            f"{m} −{by[m]['vs_per_slot_pct']:.2f} %" for m in STEPS[1:]) +
            f"；集合覆盖占联合规划节省的 {by['set_cover']['share_of_joint_pct']} %"
            f"；联合规划相对集合覆盖 −{by['joint']['vs_set_cover_pct']:.2f} % "
            f"[{by['joint']['vs_set_cover_lo']:.2f}, {by['joint']['vs_set_cover_hi']:.2f}]")
    return rows


def recalibration(a, b):
    """两个时间模型下的联合规划：槽线、停靠站完全相同的墙数；其余的墙逐面一行."""
    keys = ('stations', 'points', 'travel_m', 'length_m', 'turns')
    assert all(outcome(a[s]) == outcome(b[s]) for s in a)
    both = [s for s in a if compliant(a[s]['joint'])]
    rows = []
    for s in both:
        x, y = a[s]['joint'], b[s]['joint']
        if x['routes'] == y['routes'] and all(x[k] == y[k] for k in keys):
            continue
        rows.append(dict(seed=s, **{f'{k}_{m}': f'{r[k]:g}' for k in keys
                                    for m, r in (('traj_v1', x), ('traj_v2', y))},
                         equal_time=int(all(x[k] == y[k] for k in keys[:3]) and
                                        abs(x['length_m'] - y['length_m']) < 0.02)))
    print(f'traj_v1 → traj_v2：有方案的 {len(both)} 面中 {len(both) - len(rows)} 面方案完全相同，'
          f"{sum(r['equal_time'] for r in rows)} 面换成站数、点数与横移都相同的另一条路线，"
          f"{sum(not r['equal_time'] for r in rows)} 面不同")
    return rows


# ---------------------------------------------------------------------------
# 图
# ---------------------------------------------------------------------------
def plot_two_stage(solved, S, groups, out):
    fs = setup_mpl()
    fig, axs = fs.subplots(1, 3, width='double', height=2.6)
    for ax, feeds, letter, name in ((axs[0], 'random', 'a', 'Random feed points'),
                                    (axs[1], 'nearest', 'b', 'Nearest feed points')):
        rows = [r for r in solved if r['feeds'] == feeds and r['slots'] != 'all']
        bottom = np.zeros(4)
        for o in OUTCOMES:
            h = np.array([r[o] for r in rows], float)
            ax.bar(range(4), h, 0.7, bottom=bottom, label=OUTCOME_EN[o], **fs.bar(OUTCOME_ROLE[o]))
            bottom += h
        for i, r in enumerate(rows):
            ax.text(i, bottom[i] + 1.5, f"{r['solved']}/{r['walls']}", ha='center', va='bottom',
                    fontsize=7)
        ax.set_xticks(range(4), ['1', '2', '3', '4'])
        ax.set_xlabel('Slots per wall')
        ax.set_ylabel('Walls')
        ax.set_ylim(0, max(r['walls'] for r in rows) * 1.2)
        fs.panel_label(ax, letter, name)
    ax = axs[2]
    rng = np.random.default_rng(0)
    for i, o in enumerate(OUTCOMES):
        v = np.array(groups[o])
        if not len(v):
            continue
        ax.plot(i + rng.uniform(-0.25, 0.25, len(v)), v, alpha=0.6, rasterized=True,
                **fs.marker(OUTCOME_ROLE[o], ms=2.2))
        ax.plot([i - 0.32, i + 0.32], [np.median(v)] * 2, color=fs.BLACK, lw=1.2)
    ax.set_yscale('log')
    fs.plain_log(ax)
    ax.set_xticks(range(4), ['Seq.', 'Nego-\ntiated', 'Infea-\nsible', 'Un-\nknown'])
    ax.set_ylabel(fs.label('Planning time per wall', 's'))
    fs.panel_label(ax, 'c', 'Planning time (random feeds)')
    h, lab = axs[0].get_legend_handles_labels()
    fig.legend(h, lab, loc='outside lower center', ncol=4)
    print('已保存', fs.save(fig, os.path.join(out, 'fig_two_stage.png')))


def plot_waterfall(rows, out):
    """相对逐槽划分的平均节省（纵轴从 0 起），误差线为 95 % 置信区间."""
    fs = setup_mpl()
    fig, axs = fs.subplots(1, 2, width='double', height=2.7, sharey=True)
    models = ('align_v3', 'traj_v1', 'cut_brick_v1')
    for ax, group, letter, name in ((axs[0], 'all', 'a', 'All paired walls'),
                                    (axs[1], 'partition', 'b', 'Partition walls')):
        n = {r['n'] for r in rows if r['group'] == group}
        for i, model in enumerate(models):
            by = {r['method']: r for r in rows if r['time_model'] == model and r['group'] == group}
            for j, m in enumerate(STEPS[1:]):
                v, lo, hi = (by[m][f'vs_per_slot_{k}'] for k in ('pct', 'lo', 'hi'))
                x = i + (j - 1.5) * 0.2
                kw = fs.bar(STEP_ROLE[m])
                if m == 'lower_bound':
                    kw.update(color='white', edgecolor=fs.BLACK)
                ax.bar(x, v, 0.18, label=STEP_EN[m] if i == 0 else None, **kw)
                ax.errorbar(x, v, yerr=[[v - lo], [hi - v]], color=fs.BLACK, lw=0.7, capsize=1.5)
                ax.text(x, hi + 0.25, f'{v:.1f}', ha='center', va='bottom', fontsize=7)
        ax.set_xticks(range(3), [MODEL_EN[m] for m in models])
        ax.set_ylim(0, 15)
        fs.panel_label(ax, letter, f'{name} (n = {"/".join(map(str, sorted(n)))})')
    axs[0].set_ylabel(fs.label('Saving over per-slot partition', '%'))
    h, lab = axs[0].get_legend_handles_labels()
    fig.legend(h, lab, loc='outside lower center', ncol=4)
    print('已保存', fs.save(fig, os.path.join(out, 'fig_waterfall.png')))


def plot_example(rows, out):
    """(a) 逐条规划无解的一面墙，每条槽单独规划；(b) 协商方案；(c) 可证明无解的一面墙."""
    import multi_route as mr
    import slot_plan as sp
    import task_plan as tp
    import task_planning_benchmark as tb
    from room_planning_report import draw_wall
    fs = setup_mpl()
    pl, robot = tb._G['planner'], tb._G['robot']
    tm = sp.TimeModel.preset('traj_v1')
    neg = [r for r in rows if r['outcome'] == 'negotiated' and
           r.get('diagnosed_cause') == 'staircase_in_band' and r['slots'] == 2]
    pick = sorted(neg, key=lambda r: r['gap_pct'])[len(neg) // 2]['seed']
    bad = next(r['seed'] for r in rows if r['outcome'] == 'infeasible' and r['slots'] == 2 and
               r['proof'] == 'crossing')

    def alone(scene):
        return [sp.make_slot(scene, k, pl.plan(sp.route_grid(scene, k, [], robot), a, b,
                                               **scene.params()))
                for k, (a, b, _, _) in enumerate(scene.tasks)]

    scene, _, su = tb.make_scene(pick)
    slots, plan = tp.joint_routes(scene, tb.WALL, robot, pl, tm, su)
    assert sum(tp.plan_violations(scene, slots, robot).values()) == 0
    scene2, _, _ = tb.make_scene(bad)
    assert mr.RouteClasses(scene2, robot).infeasible
    fig, axs = fs.subplots(3, 1, width='double', height=4.6)
    for ax, sc, sl, st, title in (
            (axs[0], scene, alone(scene), (), f'Wall {pick}: each slot routed alone; the '
             'sequential planner finds no compliant pair'),
            (axs[1], scene, slots, plan.stations, f'Wall {pick}: negotiated routes, '
             f'{len(plan.stations)} stations, predicted {plan.prediction["t_total"]:.0f} s, '
             '0 violations'),
            (axs[2], scene2, alone(scene2), (), f'Wall {bad}: proven infeasible, the end points '
             'interleave along the wall')):
        us = [p[0] / 100 for t in sc.tasks for p in t[:2]] + \
            [p[0] for x in sl for p in x.cut_path]
        left = min(max(0.0, (min(us) + max(us)) / 2 - 1.45), sc.width / 100 - 2.9)
        draw_wall(ax, fs, sc, robot, sl, st, u_range=(left, left + 2.9))
        for k, t in enumerate(sc.tasks):
            for (x, y), mark in zip(t[:2], ('s', 'o')):
                ax.plot([(x + 0.5) / 100], [(y + 0.5) / 100], marker=mark, ms=3.5, ls='none',
                        color=(fs.ORANGE, fs.PURPLE, fs.SKY, fs.GREEN)[k], mec=fs.BLACK, mew=0.5,
                        zorder=4)
        fs.panel_label(ax, 'abc'[list(axs).index(ax)], title)
    axs[2].set_xlabel(fs.label('Along-wall position u', 'm'))
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    h = [Line2D([], [], color=fs.ORANGE, lw=1.6, label='Slot 1'),
         Line2D([], [], color=fs.PURPLE, lw=1.6, label='Slot 2'),
         Line2D([], [], color='white', marker='s', ms=3.5, ls='none', mec=fs.BLACK, label='Feed'),
         Line2D([], [], color='white', marker='o', ms=3.5, ls='none', mec=fs.BLACK,
                label='New box'),
         Patch(fill=False, ec=fs.BLUE, lw=0.4, label='Cutting window'),
         Patch(color='#EEF4FA', label='Arm reach band'), Patch(color=fs.LIGHT, label='Obstacle')]
    fig.legend(handles=h, loc='outside lower center', ncol=7)
    print('已保存', fs.save(fig, os.path.join(out, 'fig_second_stage_example.png')),
          f'示例墙 {pick}（协商）、{bad}（无解）')


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    out = args[0] if args else os.path.join(DOCS, 'task_planning', 'two_stage')
    data = {m: read(os.path.join(out, m, 'data')) for m in COMMITTED}
    near = read(os.path.join(out, 'nearest_feed', 'data'))
    print('与引入第二阶段之前的结果对照')
    write_csv(os.path.join(out, 'identity.csv'), [identity(m, S) for m, S in data.items()])
    print('违规（扩展检查器）')
    for m, S in list(data.items()) + [('nearest_feed', near)]:
        print(f'  {m}: ' + '，'.join(
            f"{x} {int(sum(S[s][x]['violations'] > 0 for s in S if S[s][x]['feasible'] == 1))} 面"
            for x in ('per_slot', 'current', 'joint_seq', 'joint') if x in S[next(iter(S))]) +
            f"；圆弧只单向净空 {sum(S[s]['joint'].get('arc_two_sided') not in (0, '') for s in S)} 面")
    print('解出的墙数')
    S = data['traj_v1']
    solved = solved_table(S, 'random') + solved_table(near, 'nearest')
    write_csv(os.path.join(out, 'solved.csv'), solved)
    for m in COMMITTED:
        solved_table(data[m], m)
    moved = [s for s in near if near[s]['joint']['refed']]
    print(f"  就近接线改动了 {len(moved)} 面墙的引线点（非承重墙 "
          f"{sum(not near[s]['joint']['load_bearing'] for s in near)} 面）；只用逐条规划、"
          f"规则路线按任务顺序：{sum(near[s]['current']['feasible'] == 1 for s in near)} 面")
    print('  随机 → 就近：' + str(Counter((outcome(S[s]), outcome(near[s])) for s in S)))
    print('规划耗时（traj_v1，机器与其他任务共用）')
    groups = timing(S, out)
    print('第二阶段逐墙')
    rows = second_stage(S)
    write_csv(os.path.join(out, 'second_stage.csv'), rows)
    print('  无解证明', Counter(r.get('proof') for r in rows if r['outcome'] == 'infeasible'))
    recheck(rows, os.path.join(DOCS, 'room_planning'))
    if '--verify-proof' in sys.argv:
        verify_proof(S)
    data['traj_v2'] = read(os.path.join(out, 'traj_v2', 'data'))
    write_csv(os.path.join(out, 'recalibration.csv'), recalibration(S, data['traj_v2']))
    models = ('align_v3', 'traj_v1', 'traj_v2', 'cut_brick_v1')
    print('基线瀑布（配对墙：四种方法都有合规方案）')
    wf = [r for m in models for r in waterfall(m, data[m])]
    write_csv(os.path.join(out, 'waterfall.csv'), wf)
    certs = []
    for m in models:
        print(f'{m}（T − LB ≤ {CERT} s）', end='')
        c = certificates(data[m], STEPS[:-1], STEPS[:-1])
        print_certificates(c)
        certs += [dict(time_model=m, **r) for r in c]
    write_csv(os.path.join(out, 'certificates.csv'), certs)
    plot_two_stage(solved, S, groups, out)
    plot_waterfall(wf, out)
    plot_example(rows, out)


if __name__ == '__main__':
    main()
