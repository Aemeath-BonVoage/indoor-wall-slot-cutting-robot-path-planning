#!/usr/bin/env python3
"""
把六面新墙的 Gazebo 运行与 predict.py 事先存档的预测对照.

  python3 check.py        # 读取 runs/*/，写 runs_summary.csv、fig_other_walls.{png,pdf}

判据取自 predict.py（运行前定下）：
  耗时    各站耗时之和与预测相差不超过 2 %；
  误差    各站 |û − u| 的最大值在预测的 5–95 % 区间内。
沿墙估计误差 û − u = sensed_lateral − lateral（stations.csv，毫米）。另外给出每个停靠站的误差落在
该站预测 95 % 区间内的比例（不作判据）。没有完成全部停靠站的运行照样列出，两项判据记为不通过。
"""
import csv
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'along_wall_accuracy'))
from pooled_accuracy import tip_errors  # noqa: E402

ROLES = ('left', 'strafe', 'bearing', 'dense', 'outside', 'negotiated')
TIME_TOL = 0.02
LEVER = 0.69                  # m，空切时刀尖在底盘中心前方的距离（站距 0.70 − 间隙 0.01）
FIELDS = ('wall', 'seed', 'stations', 'stations_done', 'predicted_s', 'measured_s',
          'time_error_pct', 'time_ok', 'est_max_mm', 'band_p5_mm', 'band_p95_mm', 'est_ok',
          'stations_in_95', 'arrival_max_mm', 'tip_max_mm', 'path_err_max_mm', 'coverage',
          'recoveries', 'sim_time_s')


def rows_of(path):
    with open(path, encoding='utf-8') as f:
        return list(csv.DictReader(f))


def run_row(d, pred, bands):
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
             arrival_max_mm=round(max(map(abs, lateral)), 2), tip_max_mm=round(max(tip), 2),
             path_err_max_mm=s['path_err_max_mm'], coverage=s['coverage'],
             recoveries=s['recoveries'], sim_time_s=s['sim_time_s'])
    r['time_error_pct'] = round(100.0 * (r['measured_s'] / r['predicted_s'] - 1.0), 2)
    done = r['stations_done'] == r['stations']
    r['time_ok'] = done and abs(r['time_error_pct']) <= 100.0 * TIME_TOL
    r['est_ok'] = done and r['band_p5_mm'] <= r['est_max_mm'] <= r['band_p95_mm']
    return r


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
    rows = [run_row(os.path.join(root, d), pred, bands) for d in os.listdir(root)]
    rows.sort(key=lambda r: (ROLES.index(r['wall']), r['seed']))
    with open(os.path.join(HERE, 'runs_summary.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, restval='')
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print('  '.join(f'{k}={r.get(k, "")}' for k in FIELDS))
    n = len(rows)
    print(f'{n} 次运行：完成全部停靠站 {sum(r["stations_done"] == r["stations"] for r in rows)}，'
          f'耗时判据通过 {sum(r["time_ok"] for r in rows)}，误差判据通过 '
          f'{sum(r["est_ok"] for r in rows)}')
    figure(rows, pred, os.path.join(HERE, 'fig_other_walls.png'))


if __name__ == '__main__':
    main()
