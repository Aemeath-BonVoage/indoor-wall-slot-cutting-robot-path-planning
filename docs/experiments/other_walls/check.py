#!/usr/bin/env python3
"""
把六面新墙的 Gazebo 运行与 predict.py 事先存档的预测对照.

  python3 check.py        # 读取 runs/*/ 与 runs_covered/*/，写 runs_summary.csv、covered_summary.csv、
                          # stations_summary.csv、fig_other_walls.{png,pdf}、fig_tag_distance.{png,pdf}

判据取自 predict.py（运行前定下）：
  耗时    各站耗时之和与预测相差不超过 2 %；
  误差    各站 |û − u| 的最大值在预测的 5–95 % 区间内。
沿墙估计误差 û − u = sensed_lateral − lateral（stations.csv，毫米）。另外给出每个停靠站的误差落在
该站预测 95 % 区间内的比例（不作判据）。没有完成全部停靠站的运行照样列出，两项判据记为不通过。

time_error_same_version_pct 为事后加入的核对，不作判据：traj_v1 标定之后执行程序改过，每站的固定
开销随之变化。用同一版程序在原来那面墙上的两次运行（SAME_VERSION）求出每站平均多用的时间，加到
预测上再比较，用来区分偏差来自换墙还是来自程序的改动。

runs_covered/ 是标记铺满作业范围（tags_covered.yaml）时同样六面墙、同样打滑种子的运行（README 第 6 节）。
判据同样在运行前定下：每次运行、每一站的刀尖沿墙误差（补偿后）都不超过 3 mm，即槽线覆盖率的容差。离线的
预测取自 far_stations.csv 的 covered 行。
"""
import csv
import os
import statistics
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'along_wall_accuracy'))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'src', 'scr_planner', 'python'))
from pooled_accuracy import tip_errors  # noqa: E402
from slot_plan import TimeModel  # noqa: E402

ROLES = ('left', 'strafe', 'bearing', 'dense', 'outside', 'negotiated')
TIME_TOL = 0.02
SAME_VERSION = ('clock100_wall_s41', 'clock100_wall_s42')      # 在 execution_issues/runs 下
LEVER = 0.69                  # m，空切时刀尖在底盘中心前方的距离（站距 0.70 − 间隙 0.01）
TAGS = {'runs': (1.505, 2.105, 2.705), 'runs_covered': (0.905, 1.505, 2.105, 2.705, 3.305, 3.905)}
TOL = 3.0                     # mm，槽线覆盖率的容差
NEAR = 0.35                   # m，离标记不超过这个距离时，到站处能看到它
FIELDS = ('wall', 'seed', 'stations', 'stations_done', 'predicted_s', 'measured_s',
          'time_error_pct', 'time_ok', 'time_error_same_version_pct', 'est_max_mm', 'band_p5_mm',
          'band_p95_mm', 'est_ok', 'stations_in_95', 'arrival_max_mm', 'tip_max_mm',
          'path_err_max_mm', 'coverage', 'recoveries', 'sim_time_s')


def rows_of(path):
    with open(path, encoding='utf-8') as f:
        return list(csv.DictReader(f))


def extra_time(dirs):
    """每站比 traj_v1 多用的时间（s）→ [(多用的时间, 横移距离 m, 模型的切割时间 s), ...]."""
    model, out = TimeModel.preset('traj_v1'), []
    for d in dirs:
        for r in rows_of(os.path.join(d, 'stations.csv')):
            dist, cut = float(r['move_dist_m']), model.cut(int(r['points']),
                                                           float(r['cut_cm']) / 100.0)
            out.append((float(r['station_s']) - model.move(dist) - cut, dist, cut))
    return out


def print_extra_time(rows):
    """多用的时间对（常数、横移距离、切割时间）的最小二乘拟合，± 为标准误."""
    y, dist, cut = np.array(rows).T
    x = np.column_stack((np.ones(len(y)), dist, cut))
    b = np.linalg.lstsq(x, y, rcond=None)[0]
    r = y - x @ b
    se = np.sqrt(r @ r / (len(y) - 3) * np.diag(np.linalg.inv(x.T @ x)))
    print(f'新墙面 {len(y)} 站：每站多用的时间平均 {y.mean():.2f}、中位数 {np.median(y):.2f} s；拟合为 '
          f'{b[0]:.2f} ± {se[0]:.2f} s + {b[1]:.2f} ± {se[1]:.2f} s/m × 横移距离 + '
          f'{b[2]:.3f} ± {se[2]:.3f} × 切割时间')


def run_row(d, pred, bands, extra):
    wall, seed = os.path.basename(d).rsplit('_s', 1)
    p = pred[wall]
    r = dict(wall=wall, seed=int(seed), stations=int(p['stations']), stations_done=0,
             predicted_s=float(p['t_total_s']), band_p5_mm=float(p['run_max_p5_mm']),
             band_p95_mm=float(p['run_max_p95_mm']), time_ok=False, est_ok=False)
    path = os.path.join(d, 'summary.yaml')
    if not os.path.exists(path):
        return r
    with open(path, encoding='utf-8') as f:
        s = yaml.safe_load(f)
    st = rows_of(os.path.join(d, 'stations.csv'))
    lateral = [float(x['lateral_mm']) for x in st]
    est = [float(x['sensed_lateral_mm']) - v for x, v in zip(st, lateral)]
    tip = tip_errors(st, LEVER)[0]
    inside = [float(b['p2_5_mm']) <= e <= float(b['p97_5_mm']) for b, e in zip(bands[wall], est)]
    r.update(stations_done=s['stations_done'], measured_s=s['stations_total_s'],
             est_max_mm=round(max(map(abs, est)), 2), stations_in_95=f'{sum(inside)}/{len(est)}',
             arrival_max_mm=round(max(map(abs, lateral)), 2),
             tip_max_mm=round(max(map(abs, tip)), 2),
             path_err_max_mm=s['path_err_max_mm'], coverage=s['coverage'],
             recoveries=s['recoveries'], sim_time_s=s['sim_time_s'])
    r['time_error_pct'] = round(100.0 * (r['measured_s'] / r['predicted_s'] - 1.0), 2)
    r['time_error_same_version_pct'] = round(
        100.0 * (r['measured_s'] / (r['predicted_s'] + extra * r['stations_done']) - 1.0), 2)
    done = r['stations_done'] == r['stations']
    r['time_ok'] = done and abs(r['time_error_pct']) <= 100.0 * TIME_TOL
    r['est_ok'] = done and r['band_p5_mm'] <= r['est_max_mm'] <= r['band_p95_mm']
    return r


def station_rows(root):
    """每次运行、每一站：到最近标记的距离（m）与刀尖沿墙误差、沿墙估计误差（mm）."""
    out = []
    for d in sorted(os.listdir(os.path.join(HERE, root))):
        path = os.path.join(HERE, root, d, 'stations.csv')
        if not os.path.exists(os.path.join(HERE, root, d, 'summary.yaml')):
            continue
        st = rows_of(path)
        wall, seed = d.rsplit('_s', 1)
        for r, tip, est in zip(st, *tip_errors(st, LEVER)):
            u = float(r['u_c'])
            out.append(dict(root=root, wall=wall, seed=int(seed), station=int(r['station']),
                            u_c=round(u, 4),
                            tag_distance_m=round(min(abs(u - t) for t in TAGS[root]), 3),
                            tip_mm=round(float(tip), 2), estimate_mm=round(-float(est), 2)))
    return out


def covered_rows(stations, three_tags, n_stations):
    """标记铺满时每次运行一行，与离线预测、与同一种子三个标记的运行并列；n_stations：墙 → 站数."""
    pred = {r['wall']: r for r in rows_of(os.path.join(HERE, 'far_stations.csv'))
            if r['config'] == 'covered'}
    before, out = {(r['wall'], r['seed']): r for r in three_tags}, []
    for wall in ROLES:
        for seed in sorted({r['seed'] for r in stations if r['wall'] == wall}):
            tip = [abs(r['tip_mm']) for r in stations if (r['wall'], r['seed']) == (wall, seed)]
            with open(os.path.join(HERE, 'runs_covered', f'{wall}_s{seed}', 'summary.yaml'),
                      encoding='utf-8') as f:
                s = yaml.safe_load(f)
            b, p = before.get((wall, seed), {}), pred[wall]
            out.append(dict(
                wall=wall, seed=seed, stations=n_stations[wall], stations_done=s['stations_done'],
                tip_max_mm=max(tip), predicted_mean_mm=p['tip_max_mean_mm'],
                predicted_p95_mm=p['tip_max_p95_mm'], within_3mm=sum(t <= TOL for t in tip),
                tip_ok=s['stations_done'] == n_stations[wall] and max(tip) <= TOL,
                coverage=s['coverage'], path_err_max_mm=s['path_err_max_mm'],
                measured_s=s['stations_total_s'], recoveries=s['recoveries'],
                three_tags_tip_max_mm=b.get('tip_max_mm', ''),
                three_tags_coverage=b.get('coverage', '')))
    return out


def tag_figure(stations, out):
    """刀尖沿墙误差随到最近标记的距离：三个标记与铺满作业范围."""
    import figstyle as fs
    fig, a = fs.subplots(1, 1, width='single', height=2.5)
    a.axhline(TOL, color=fs.GREY, lw=0.6, ls=':')
    for root, role, name in (('runs', 'baseline', 'three tags'),
                             ('runs_covered', 'proposed', 'tags along the whole range')):
        r = [x for x in stations if x['root'] == root]
        if r:
            a.plot([x['tag_distance_m'] for x in r], [abs(x['tip_mm']) for x in r],
                   label=f'{name} ({len(r)} stations)',
                   **fs.marker(role, ms=2.6, mfc='none', mew=0.6))
    a.text(0.02, TOL + 0.12, 'tolerance 3 mm', fontsize=6.5)
    a.set_xlim(0, 1.38)
    a.set_ylim(0, None)
    a.set_xlabel(fs.label('Distance from the station to the nearest tag', 'm'))
    a.set_ylabel(fs.label('Tool-tip error along the wall', 'mm'))
    a.legend(loc='upper left', fontsize=6.5)
    fs.save(fig, out)


def write(name, rows, fields):
    with open(os.path.join(HERE, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, restval='')
        w.writeheader()
        w.writerows(rows)


def figure(rows, pred, out):
    import figstyle as fs
    fig, (a, b) = fs.subplots(1, 2, width='double', height=2.4)
    names = {'left': 'Left sweep', 'strafe': 'Long strafe', 'bearing': 'Load-bearing',
             'dense': 'Four slots', 'outside': 'Outside\ntags', 'negotiated': 'Negotiated'}
    a.axhspan(-100 * TIME_TOL, 100 * TIME_TOL, color=fs.LIGHT, lw=0)
    for i, w in enumerate(ROLES):
        p = pred[w]
        lo, hi, mean = (float(p[k]) for k in ('run_max_p5_mm', 'run_max_p95_mm',
                                              'run_max_mean_mm'))
        b.plot([i, i], [lo, hi], color=fs.LIGHT, lw=9, solid_capstyle='butt',
               label='predicted 5–95 %' if i == 0 else None)
        b.plot([i - 0.18, i + 0.18], [mean] * 2, color=fs.GREY, lw=1.0,
               label='predicted mean' if i == 0 else None)
        for k, r in enumerate(x for x in rows if x['wall'] == w and 'measured_s' in x):
            x = i + (k - 0.5) * 0.2
            a.plot(x, r['time_error_pct'], **fs.marker('proposed', ms=3.8))
            b.plot(x, r['est_max_mm'], label='Gazebo run' if i == k == 0 else None,
                   **fs.marker('proposed', ms=3.8))
    a.axhline(0, color=fs.GREY, lw=0.5)
    top = max([3.0] + [1.15 * abs(r['time_error_pct']) for r in rows if 'measured_s' in r])
    a.set_ylim(-top, top)
    for ax in (a, b):
        ax.set_xticks(range(len(ROLES)))
        ax.set_xticklabels([names[w] for w in ROLES], fontsize=7)
        ax.set_xlim(-0.5, len(ROLES) - 0.5)
    a.set_ylabel(fs.label('Station time, measured − predicted', '%'))
    b.set_ylabel(fs.label('Max. error of the along-wall estimate', 'mm'))
    b.set_ylim(0, None)
    b.legend(loc='upper right')
    fs.panel_label(a, 'a', 'Station time (band: ±2 %)')
    fs.panel_label(b, 'b', 'Along-wall estimate, largest over stations')
    fs.save(fig, out)


def main():
    pred = {r['name']: r for r in rows_of(os.path.join(HERE, 'predictions.csv'))}
    bands = {}
    for r in rows_of(os.path.join(HERE, 'predictions_stations.csv')):
        bands.setdefault(r['wall'], []).append(r)
    root = os.path.join(HERE, 'runs')
    same = extra_time(os.path.join(HERE, '..', 'execution_issues', 'runs', d)
                      for d in SAME_VERSION)
    extra = sum(e for e, _, _ in same) / len(same)
    print(f'原来那面墙上每站比 traj_v1 多用 {extra:.2f} s')
    print_extra_time(extra_time(os.path.join(root, d) for d in sorted(os.listdir(root))))
    rows = [run_row(os.path.join(root, d), pred, bands, extra) for d in os.listdir(root)]
    rows.sort(key=lambda r: (ROLES.index(r['wall']), r['seed']))
    write('runs_summary.csv', rows, FIELDS)
    for r in rows:
        print('  '.join(f'{k}={r.get(k, "")}' for k in FIELDS))
    n = len(rows)
    print(f'{n} 次运行：完成全部停靠站 {sum(r["stations_done"] == r["stations"] for r in rows)}，'
          f'耗时判据通过 {sum(r["time_ok"] for r in rows)}，误差判据通过 '
          f'{sum(r["est_ok"] for r in rows)}')
    figure(rows, pred, os.path.join(HERE, 'fig_other_walls.png'))
    stations = [r for root in TAGS if os.path.isdir(os.path.join(HERE, root))
                for r in station_rows(root)]
    write('stations_summary.csv', stations, stations[0].keys())
    for root in TAGS:
        for near in (True, False):
            e = [abs(r['tip_mm']) for r in stations
                 if r['root'] == root and (r['tag_distance_m'] <= NEAR) == near]
            if e:
                print(f'{root} 离最近标记{"不超过" if near else "超过"} {NEAR} m：{len(e)} 站，刀尖误差中位数 '
                      f'{statistics.median(e):.2f}、最大 {max(e):.2f} mm，超过 {TOL:g} mm 的 '
                      f'{sum(x > TOL for x in e)} 站')
    covered = covered_rows([r for r in stations if r['root'] == 'runs_covered'], rows,
                           {w: int(pred[w]['stations']) for w in ROLES})
    if covered:
        write('covered_summary.csv', covered, covered[0].keys())
        for r in covered:
            print('  '.join(f'{k}={v}' for k, v in r.items()))
    tag_figure(stations, os.path.join(HERE, 'fig_tag_distance.png'))


if __name__ == '__main__':
    main()
