#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文档自检：链接与锚点都存在；首页、两页简介与摘要中的主要数字与仓库里的数据一致.

  python3 docs/check_docs.py             # 两项都检查，有不符时返回 1
  python3 docs/check_docs.py --numbers   # 另外列出每个数字、来源文件与出现的文档

只用标准库，不需要 ROS。数字由数据文件重新算出，再到文字里查找，并核对出现的处数：同一个数写在
几处时，只改错其中一处也能发现。它只说明文字与数据一致，不重做实验。没有列在 facts() 里的数字，
来源写在对应的实验报告中。
"""
import argparse
import csv
import itertools
import math
import os
import re
import statistics as st
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
ZH, EN = 'README.md', 'README.en.md'
SUM, ABS = 'docs/report/summary_en.md', 'docs/report/abstract_en.md'
# 同一个数在一份文档里不止一处时的处数；没有列出的应当只有一处
TIMES = {
    (ZH, '0.8 mm'): 2, (EN, '0.8 mm'): 2, (SUM, '0.8 mm'): 2,
    (ZH, '4.3–5.5 mm'): 2, (EN, '4.3–5.5 mm'): 2, (SUM, '5.5 mm/s'): 4,
    (ZH, '1.8 %'): 2, (EN, '1.8 %'): 2, (ZH, '154'): 2, (EN, '154'): 2,
    (ZH, '−1.1'): 2, (EN, '−1.1'): 2, (ZH, '+2.0'): 2, (EN, '+2.0'): 2, (ABS, '4、10'): 2,
    (ZH, '5 次在 ±2 % 以内'): 2,
}


# ---------------------------------------------------------------------------
# 链接与锚点
# ---------------------------------------------------------------------------
def slug(heading):
    """GitHub 由标题生成锚点的规则：小写，去掉标点，空格换成连字符."""
    text = re.sub(r'^#+', '', heading).strip().lower()
    return re.sub(r'[^\w\- ]', '', text).replace(' ', '-')


def anchors(path):
    """一个 Markdown 文件中可以跳转到的全部锚点；同名标题从第二个起带 -1、-2."""
    with open(path, encoding='utf-8') as f:
        text = re.sub(r'```.*?```', '', f.read(), flags=re.S)
    seen, out = {}, set()
    for line in text.split('\n'):
        if re.match(r'#{1,6} ', line):
            s = slug(line)
            out.add(s if s not in seen else f'{s}-{seen[s]}')
            seen[s] = seen.get(s, 0) + 1
    return out


def check_links():
    """返回指向不存在的文件或锚点的链接."""
    try:
        names = subprocess.run(
            ['git', '-C', ROOT, 'ls-files', '-co', '--exclude-standard', '*.md'],
            capture_output=True, text=True, check=True).stdout.split('\n')
    except (OSError, subprocess.CalledProcessError):    # 下载的压缩包没有 .git，或没有安装 git
        names = [os.path.relpath(os.path.join(d, n), ROOT) for d, _, files in os.walk(ROOT)
                 for n in files if n.endswith('.md')]
    bad, count, known = [], 0, {}
    for name in sorted({n for n in names if n and os.path.exists(os.path.join(ROOT, n))}):
        with open(os.path.join(ROOT, name), encoding='utf-8') as f:
            text = re.sub(r'```.*?```', '', f.read(), flags=re.S)
        urls = re.findall(r'\]\(([^)\s]+)\)', text) + re.findall(r'(?:src|href)="([^"]+)"', text)
        for url in urls:
            if re.match(r'(https?|mailto):', url):
                continue
            count += 1
            path, _, anchor = url.partition('#')
            target = os.path.normpath(os.path.join(ROOT, os.path.dirname(name), path)
                                      if path else os.path.join(ROOT, name))
            if not os.path.exists(target):
                bad.append(f'{name}: 找不到 {url}')
            elif anchor and target.endswith('.md'):
                known.setdefault(target, anchors(target))
                if anchor not in known[target]:
                    bad.append(f'{name}: 没有锚点 {url}')
    return bad, count


# ---------------------------------------------------------------------------
# 数字
# ---------------------------------------------------------------------------
def rows(name, **where):
    """读 docs/experiments 下的一个 CSV，只留下各列等于给定值的行."""
    with open(os.path.join(ROOT, 'docs', 'experiments', name), newline='', encoding='utf-8') as f:
        return [r for r in csv.DictReader(f) if all(r[k] == v for k, v in where.items())]


def col(data, key):
    return [float(r[key]) for r in data]


def span(values, digits, sep='–'):
    """最小值到最大值；取整后相同时只写一个数；没有数据时给出找不到的文字，作为不符报出."""
    if not values:
        return '（没有数据）'
    a, b = f'{min(values):.{digits}f}', f'{max(values):.{digits}f}'
    return a if a == b else f'{a}{sep}{b}'


def facts():
    """
    逐项给出（内容，来源文件，应当出现的文字，文档）.

    文字为一个字符串时照原样查找；为元组时，几个数须在同一句里相继出现（先后不限），
    中间没有别的数字，用来核对“400 面中 320 面”这类单独看容易误中的整数。
    """
    out = []

    def add(what, source, *texts, docs=(ZH, EN)):
        out.append((what, source, texts, docs))

    # ---- 定位
    f = 'alignment_robustness/summary.csv'
    first, ours = (rows(f, condition='nominal', pipeline=p)[0] for p in ('v1', 'v2'))
    noisy = rows(f, condition='sensor_noise_high', pipeline='v2')[0]
    add('对位误差，第一版 / 现在（里程计无误差，各 8 次）', f,
        f"{float(first['pos_mean_mm']):.1f} ± {float(first['pos_std_mm']):.1f} mm",
        f"{float(ours['pos_mean_mm']):.2f} ± {float(ours['pos_std_mm']):.2f} mm")
    add('对位误差，检测噪声 5 px 与 5 cm', f,
        f"{float(noisy['pos_mean_mm']):.1f} ± {float(noisy['pos_std_mm']):.1f} mm")
    f = 'alignment_robustness/run_nominal_launch/trials.csv'
    v = col(rows(f, condition='nominal', pipeline='v1'), 'after1s_pos_err_mm')
    add('第一版宣布到位 1 s 后的误差', f, f'{st.mean(v):.1f} mm')
    f = 'fine_alignment/encoder_odometry.csv'
    r = rows(f, hold='both')[0]
    add('对位误差，里程计带误差（24 次）', f,
        f"{float(r['error_mean_mm']):.2f} ± {float(r['error_std_mm']):.2f} mm")
    f = 'along_wall_accuracy/pooled_accuracy.csv'
    pooled = rows(f)
    start = [math.hypot(float(r['align_normal_mm']), float(r['align_lateral_mm']))
             for r in pooled if r['odom_error'] == 'True']
    add(f'整墙运行开始时的对位误差（{len(start)} 次）', f,
        f'{st.mean(start):.2f} ± {st.stdev(start):.2f} mm', f'{max(start):.1f} mm',
        (r['trials'], len(start)))
    tip = {g: [r for r in pooled if r['group'] == g]
           for g in ('single_off', 'known_err5', 'defaults')}
    add('11 站中最大的刀尖沿墙误差，4 次运行的中位数：一个标记 / 现在', f,
        f"{st.median(col(tip['single_off'], 'tip_max_mm')):.1f} mm",
        f"{st.median(col(tip['defaults'], 'tip_max_mm')):.1f} mm", docs=(ZH, EN, SUM, ABS))
    add('只有一个标记、但在线估计横移比例时的刀尖误差', f,
        span(col([r for r in pooled if r['group'] == 'scale_single'], 'tip_max_mm'), 1) + ' mm',
        docs=(ZH, EN, SUM))
    moved = [r for r in pooled if r['map_error_mm'] == '5.0' and r['online_map'] == 'True'
             and r['group'] in ('online_map', 'defaults')]
    add('标记偏离记录 5 mm 时的刀尖误差：把记录当真 / 在线估计', f,
        span(col(tip['known_err5'], 'tip_max_mm'), 1) + ' mm',
        span(col(moved, 'tip_max_mm'), 1) + ' mm', docs=(ZH, EN, SUM))

    f = 'along_wall_accuracy/runs_summary.csv'
    v = st.median(100 * float(r['coverage']) for r in rows(f)
                  if r['config'] in ('single_off', 'single_off_bag'))
    add('只有一个标记时切到的槽线，4 次运行的中位数', f, f'{v:.0f} %')
    add('同上，没有切到的部分', f, f'{100 - v:.0f} %', docs=(SUM,))

    # ---- 切削力
    f = 'cutting_force/hold_baselines_gazebo_cuts.csv'
    cuts = rows(f, orientation='h')
    peak, after = {}, {}
    for hold in ('P', 'PID', 'DOB', 'DOB+FF'):
        for out_, key in ((peak, 'peak_mm'), (after, 'after_peak_mm')):
            runs = {}
            for r in cuts:
                if r['hold'] == hold and r[key]:
                    runs.setdefault(r['seed'], []).append(float(r[key]))
            out_[hold] = [max(v) for v in runs.values()]
    add('横槽的峰值偏移，每次运行取最大：观测器加前馈 / PID', f,
        span(peak['DOB+FF'], 1) + ' mm', span(peak['PID'], 1) + ' mm', docs=(ZH, EN, SUM, ABS))
    add('横槽的峰值偏移，每次运行取最大：观测器', f, span(peak['DOB'], 1) + ' mm',
        docs=(ZH, EN, SUM))
    add('横槽的峰值偏移，每次运行取最大：比例保持', f, span(peak['P'], 0) + ' mm',
        docs=(ZH, EN, SUM, ABS))
    add('切完后 3 s 内的偏移，每次运行取最大：观测器加前馈 / PID', f,
        span(after['DOB+FF'], 1) + ' mm', span(after['PID'], 1) + ' mm', docs=(ZH, EN, SUM))
    add('同上，观测器 / 比例保持', f, span(after['DOB'], 1) + ' mm', span(after['P'], 0) + ' mm')
    f = 'cutting_force/station_runs.csv'
    v = col(rows(f, config='p_contact'), 'coverage')
    add('带切削力时比例保持切到的槽线', f, span([100 * x for x in v], 0) + ' %')
    v = col(rows(f, config='tool_contact'), 'tip_peak_all_mm')
    add('观测器加前馈，力加在刀具上时切完后的偏移', f, span(v, 1) + ' mm')
    f = 'cutting_force/station_tip.csv'
    v = max(float(r['tip_depth_max_mm']) for r in rows(f)
            if r['config'] in ('dobff_f5.5_tool', 'tool_contact'))
    add('力加在刀具上时，刀尖比规定深度深（最大）', f, f'{v:.1f} mm', docs=(ZH, EN, SUM))
    f = 'cutting_force/slip_summary.csv'
    v = col(rows(f, variant='DOB, odometry'), 'tip_peak_mean_mm')
    add('轮子持续打滑时的刀尖漂移（离线）', f, *(f'{x:.0f} mm' for x in v))
    add('同上，写成范围', f, span(v, 0) + ' mm', docs=(SUM,))
    f = 'cutting_force/incut_ensemble.csv'
    v = col(rows(f, config='dob_contact', source='gazebo', seeds='1 2'),
            'period_error_of_linear_pct')
    add('线性模型的慢振荡周期比仿真短', f, span([abs(x) for x in v], 0) + ' %',
        docs=(SUM,))
    f = 'cutting_force/incut_linear.csv'
    r = {k: rows(f, controller='DOB', feed_mm_s=k, depth_mm='35.0', velocity_tau_s='0.25',
                 loop_delay_ms='3.0', arm_compliance='1')[0] for k in ('out', '5.5')}
    add('保持回路的相位裕度：刀具在墙外 / 切割中（线性模型）', f,
        (f"{float(r['out']['phase_margin_deg']):.0f}°",
         f"{float(r['5.5']['phase_margin_deg']):.0f}°"), docs=(ZH, EN, SUM))
    f = 'cutting_force/feed_limit.csv'
    r = rows(f, material='brick', constraints='power 67 %, friction 0.3 / 1.5')[0]
    add('烧结砖横槽的进给上限：轮地摩擦 / 主轴功率', f, f"{float(r['friction_mm_s']):.1f} mm/s",
        f"{float(r['power_mm_s']):.1f} mm/s", docs=(SUM,))

    # ---- 规划
    f = 'cpp_planner/wall_rule_sensitivity.csv'
    r = rows(f, method='py_enhanced', wall='all')[0]
    add('第一版规划器给出违规路线的墙；计入 50 cm 一条时', f,
        (r['violating_without_50cm_rule'], r['n']), r['violating'])
    r = rows(f, method='cpp_rules', wall='all')[0]
    add('现在的规划器给出违规路线的墙', f, (r['violating'], r['n']))
    f = 'cpp_planner/wall_results.csv'
    v = [r['found'] for r in rows(f, method='cpp_rules')]
    add('现在的规划器给出合规路线 / 报告没有路线的墙', f, (v.count('1'), v.count('0')))
    f = 'task_planning/two_stage/solved.csv'
    r, near = (rows(f, slots='all', feeds=k)[0] for k in ('random', 'nearest'))
    add('400 面随机墙：有方案 / 证明无解 / 没有结论', f,
        (r['solved'], r['infeasible'], r['unknown']), docs=(ZH, EN, SUM, ABS))
    add('就近引线时有方案的墙', f, near['solved'])
    f = 'task_planning/scope_any_position.csv'
    r = rows(f, on_grid='infeasible')
    add('离开 1 cm 栅格后仍证明无解的墙', f,
        (len(r), sum(x['any_position'] == 'infeasible' for x in r)), docs=(ZH, EN, SUM, ABS))
    f = 'task_planning/two_stage/certificates.csv'
    r = rows(f, time_model='traj_v1', population='partition', method='joint')[0]
    add('非承重墙中达到下界的方案', f, (r['certified'], r['n_plan']), docs=(ZH, EN, SUM, ABS))
    f = 'task_planning/two_stage/waterfall.csv'
    dry, cut = (rows(f, time_model=m, group='partition', method='joint')[0]
                for m in ('traj_v1', 'cut_brick_v1'))
    add('联合规划比最少停靠站省的预测时间：空切 / 5.5 mm/s', f,
        f"{float(dry['vs_set_cover_pct']):.1f} %", f"{float(cut['vs_set_cover_pct']):.1f} %",
        docs=(ZH, EN, SUM, ABS))
    add('同上，每面墙的秒数与墙数', f, f"{float(dry['vs_set_cover_s']):.1f} s",
        f"{float(cut['vs_set_cover_s']):.0f} s", dry['n'])
    r = rows(f, time_model='traj_v2', group='partition', method='joint')[0]
    add('同上，换用重新标定的时间模型（空切）', f, f"{float(r['vs_set_cover_pct']):.1f} %")
    f = 'task_planning/two_stage/traj_v1/data/results.csv'
    v = col(rows(f, method='joint', feasible='1', load_bearing='0', slots='1'), 'turns')
    add('只有一条槽的非承重墙：弯数的平均 / 最多', f, (f'{st.mean(v):.1f}', f'{max(v):.0f}'))
    for f, key, name, runs, digits, where in (
            ('arm_trajectory/runs_summary.csv', 'run', 'stations_total_s',
             ('cont_{}_s1', 'cont_{}_s2'), 1, (ZH, EN, SUM)),
            ('plan_validation/runs_summary.csv', 'run', 'measured_stations_s',
             ('{}_s1', '{}_s2'), 1, (ZH, EN))):
        time = {r[key]: float(r[name]) for r in rows(f)}
        rule, joint = (sum(time[k.format(p)] for k in runs) for p in ('rule', 'joint'))
        add('示例墙上相对规则路线实测节省的时间：' + f.split('/')[0], f,
            f'{100 * (1 - joint / rule):.{digits}f} %', docs=where)
    f = 'arm_trajectory/runs_summary.csv'
    v = [float(r['stations_total_s']) for r in rows(f) if r['run'].startswith('cont_joint_')]
    add('示例墙的各站耗时，空切', f, f'{st.mean(v):.0f} s', docs=(ZH, EN, SUM))
    f = 'execution_issues/runs/blas1_wall_s{}/stations.csv'
    v = [sum(col(rows(f.format(s)), 'station_s')) for s in (41, 42)]
    add('同上，用现在的程序', f.format('41、42'), f'{st.mean(v):.0f} s')
    f = 'cutting_force/station_runs.csv'
    rule, joint = (sum(col(rows(f, config='dobff_f5.5', plan=p), 'stations_total_s'))
                   for p in ('rule', 'joint'))
    add('同上，带切削力', f, f'{100 * (1 - joint / rule):.1f} %', docs=(ZH, EN, SUM))
    f = 'task_planning/scope_checks.csv'
    v = [r for r in rows(f, verdict='solved') if float(r['station_to_end_m']) < 0.45]
    add('有方案、但至少一站离墙端不足 0.45 m 的墙', f, (len(v), len(rows(f, verdict='solved'))),
        docs=(ZH, EN, SUM))

    # ---- 六面新墙
    f = 'other_walls/runs_summary.csv'
    v = col(rows(f), 'time_error_pct')
    add('新墙面的各站耗时比预测长', f, span(v, 1), docs=(ZH, EN, SUM, ABS))
    r = [float(r['band_p95_mm']) / float(r['band_p5_mm']) for r in rows(f)]
    add('沿墙误差的预测区间，上下限之比', f, span(r, 0) + ' 倍', docs=(ZH,))
    add('沿墙误差的预测区间，上下限之比', f, (f'{min(r):.0f}', f'{max(r):.0f}'),
        docs=(EN, SUM, ABS))
    add('新墙面的各站耗时比预测长（最小 / 最大）', f, f'+{min(v):.1f}', f'+{max(v):.1f}')
    v = col(rows(f), 'coverage')
    add('新墙面上切到的槽线（%）', f, f'{100 * min(v):.0f}–{100 * max(v):.0f} %')
    add('新墙面上没有切到的槽线，最多', f, f'{100 - 100 * min(v):.0f} %', docs=(SUM,))
    f = 'other_walls/time_model.csv'
    v = col(rows(f, check='held_out_runs'), 'error_pct')
    add('重新标定的时间模型在没有参与标定的运行上（最小 / 最大）', f, f'−{abs(min(v)):.1f}',
        f'+{max(v):.1f}', docs=(ZH, EN, SUM, ABS))
    n = sum(abs(x) <= 2.0 for x in v)
    add('其中误差在判据以内的次数', f, f'{n} 次在 ±2 % 以内', docs=(ZH,))
    add('其中误差在判据以内的次数', f, f'{n} within ±2 %', docs=(EN,))
    f = 'other_walls/stations_summary.csv'
    data = rows(f)
    three = [r for r in data if r['root'] == 'runs']
    seen = [abs(float(r['tip_mm'])) for r in three if r['tag_seen'] == '1']
    add('新墙面上的最大刀尖误差：全部停靠站 / 到站时看得到标记的站', f,
        f"{max(abs(float(r['tip_mm'])) for r in three):.1f} mm", f'{max(seen):.1f} mm',
        docs=(ZH, EN, SUM, ABS))
    f = 'other_walls/high_summary.csv'
    high = rows(f)
    add('同上，六个标记铺满作业范围、贴在 0.95 m 高处', f,
        f"{max(col(high, 'tip_max_mm')):.1f} mm", docs=(ZH, EN, SUM, ABS))
    low = {r['wall']: float(r['measured_s']) for r in rows('other_walls/covered_summary.csv')}
    add('同上，各站耗时比贴在 0.70 m 时长', f,
        span([100 * (float(r['measured_s']) / low[r['wall']] - 1) for r in high], 1))
    same = [r for r in rows('other_walls/runs_summary.csv')
            if (r['wall'], r['seed']) in {(h['wall'], h['seed']) for h in high}]
    add('同样的任务与种子，三个标记', 'other_walls/runs_summary.csv',
        f"{max(col(same, 'tip_max_mm')):.1f} mm")
    f = 'other_walls/example_high.csv'
    v = [float(r['tip_max_mm']) for r in rows(f) if float(r['tag_height_m']) > 0.9]
    add('示例墙，三个标记贴在 0.95 m 高处', f, f'{max(v):.1f} mm', docs=(ZH, EN, SUM))
    v = [float(r['measured_s']) for r in rows(f) if float(r['tag_height_m']) > 0.9]
    add('同上，各站耗时', f, f'{st.mean(v):.0f} s')

    return out


def pattern(text):
    """一项文字对应的正则表达式；数字的前后不能再接数字."""
    if isinstance(text, str):
        return r'(?<![\d.])' + re.escape(text) + r'(?!\d)'
    gap = r'(?:(?!\. )[^\d\n。]){1,120}?'        # 不跨句、不跨段
    return '|'.join(r'(?<![\d.])' + gap.join(p) + r'(?!\d)'
                    for p in itertools.permutations([str(x) for x in text]))


def check_numbers(verbose):
    """返回文档中找不到、或出现的处数与登记不同的数字."""
    bad, count, text = [], 0, {}
    for what, source, texts, docs in facts():
        shown = [t if isinstance(t, str) else '、'.join(str(x) for x in t) for t in texts]
        for t, name in zip(texts, shown):
            count += 1
            for d in docs:
                if d not in text:
                    with open(os.path.join(ROOT, d), encoding='utf-8') as f:
                        text[d] = f.read()
                found, due = len(re.findall(pattern(t), text[d])), TIMES.get((d, name), 1)
                if found != due:
                    bad.append(f'{d}: “{name}”应有 {due} 处，找到 {found} 处（{what}，由 {source} 算出；'
                               '处数改变是有意的，就更新 TIMES）')
        if verbose:
            print(f"{' / '.join(shown)}\n    {what}\n    来源 {source}；见 {'、'.join(docs)}")
    return bad, count


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--numbers', action='store_true', help='列出每个数字与来源')
    args = ap.parse_args()
    links, n_links = check_links()
    numbers, n_numbers = check_numbers(args.numbers)
    for line in links + numbers:
        print(line)
    print(f'链接 {n_links} 个，不符 {len(links)}；数字 {n_numbers} 个，不符 {len(numbers)}')
    return 1 if links or numbers else 0


if __name__ == '__main__':
    sys.exit(main())
