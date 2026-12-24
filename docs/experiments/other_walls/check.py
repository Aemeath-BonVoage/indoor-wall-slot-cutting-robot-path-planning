#!/usr/bin/env python3
"""
把六面新墙的 Gazebo 运行与 predict.py 事先存档的预测对照.

  python3 check.py        # 读取 runs、runs_covered、runs_high、runs_example_high、runs_height 与
                          # execution_issues/runs 中的两次，写 runs_summary.csv、time_model.csv、
                          # stations_summary.csv、covered_summary.csv、high_summary.csv、
                          # example_high.csv、height_pairs.csv 与两张图（fig_other_walls、
                          # fig_tag_distance）
  python3 check.py --conflicts   # 六个标记在两种高度上与六份规划的槽线是否冲突（重新规划以取得槽线，约 1 min）
  python3 check.py --lift        # 标记与观测位姿抬高后每站多用的换位时间（按轨迹限值计算），写 high_lift.csv

判据取自 predict.py（运行前定下）：
  耗时    各站耗时之和与预测相差不超过 2 %；
  误差    各站 |û − u| 的最大值在预测的 5–95 % 区间内。
沿墙估计误差 û − u = sensed_lateral − lateral（stations.csv，毫米）。另外给出每个停靠站的误差落在
该站预测 95 % 区间内的比例（不作判据）。没有完成全部停靠站的运行照样列出，两项判据记为不通过；一站也
没有完成的运行没有 stations.csv，只有完成站数等几项。

time_error_same_version_pct 为事后加入的核对，不作判据：traj_v1 标定之后执行程序改过，每站的固定
开销随之变化。用同一版程序在原来那面墙上的两次运行（SAME_VERSION）求出每站平均多用的时间，加到
预测上再比较，用来区分偏差来自换墙还是来自程序的改动。

time_model.csv 为重新标定的检验，同样在看到结果之后加入：held_out_runs 用第一轮与 SAME_VERSION 共 8 次
运行拟合（即预设 traj_v2），预测第二轮的 6 次；held_out_wall 逐面留出，拟合时不用这面墙的任何运行。

runs_covered/ 是标记铺满作业范围（tags_covered.yaml）时同样六面墙、同样打滑种子的运行（README 第 6 节）。
判据同样在运行前定下：每次运行、每一站的刀尖沿墙误差（补偿后）都不超过 3 mm，即槽线覆盖率的容差。离线的
预测取自 far_stations.csv 的 covered 行。runs_high/ 与之相同，只是标记贴在 0.95 m 高处（tags_high.yaml，
README 第 6.3 节）；画面的几何不变，预测与判据也不变。

height_pairs.csv 把同一面墙、同一种子在两种标记高度下的运行配对：上面的六对，加上 runs_height/ 中同一程序、
先后交替的几对。误差随离参考标记的距离近似成比例，所以比较的是斜率（mm/m，过原点回归）与最大值。
"""
import csv
import glob
import gzip
import math
import os
import statistics
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'along_wall_accuracy'))
for sub in ('python', 'scripts'):
    sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'src', 'scr_planner', sub))
import calibrate_time_model as ctm  # noqa: E402
from pooled_accuracy import tip_errors  # noqa: E402
from slot_plan import TimeModel  # noqa: E402

ROLES = ('left', 'strafe', 'bearing', 'dense', 'outside', 'negotiated')
TIME_TOL = 0.02
SAME_VERSION = ('clock100_wall_s41', 'clock100_wall_s42')      # 在 execution_issues/runs 下
LEVER = 0.69                  # m，空切时刀尖在底盘中心前方的距离（站距 0.70 − 间隙 0.01）
SIX = (0.905, 1.505, 2.105, 2.705, 3.305, 3.905)
TAGS = {'runs': (1.505, 2.105, 2.705), 'runs_covered': SIX, 'runs_high': SIX}
SUMMARY = {'runs_covered': 'covered_summary.csv', 'runs_high': 'high_summary.csv'}
TOL = 3.0                     # mm，槽线覆盖率的容差
NEAR = 0.35                   # m，分组用的距离：到站处能看到标记的范围（左 0.38、右 0.44 m）以内，留有余量
SEEN = 1e-3                   # m，到站时自上次标记更新以来的行程小于它，算作到站处看得到标记
FIELDS = ('wall', 'seed', 'stations', 'stations_done', 'predicted_s', 'measured_s',
          'time_error_pct', 'time_ok', 'time_error_same_version_pct', 'est_max_mm', 'band_p5_mm',
          'band_p95_mm', 'est_ok', 'stations_in_95', 'arrival_max_mm', 'tip_max_mm',
          'path_err_max_mm', 'coverage', 'recoveries', 'sim_time_s')


def rows_of(path):
    with open(path, encoding='utf-8') as f:
        return list(csv.DictReader(f))


def load_run(d):
    """→ (summary.yaml 的内容, stations.csv 的各行)；没有跑完或一站也没有完成时，缺的部分为空."""
    s, st = {}, []
    if os.path.exists(os.path.join(d, 'summary.yaml')):
        with open(os.path.join(d, 'summary.yaml'), encoding='utf-8') as f:
            s = yaml.safe_load(f)
        if os.path.exists(os.path.join(d, 'stations.csv')):
            st = rows_of(os.path.join(d, 'stations.csv'))
    return s, st


def extra_time(dirs):
    """每站比 traj_v1 多用的时间（s）→ [(多用的时间, 横移距离 m, 模型的切割时间 s), ...]."""
    model, out = TimeModel.preset('traj_v1'), []
    for d in dirs:
        for r in load_run(d)[1]:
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


def time_model_check(root):
    """重新标定时间模型并在没有参与拟合的运行上检验 → time_model.csv 的各行."""
    def name(d):
        return os.path.basename(d).rsplit('_s', 1)

    def fit(dirs):
        return ctm.fit_traj(ctm.arrays(ctm.load(dirs)), feed=0.05)

    def error(q, d):
        a = ctm.arrays(ctm.load([d]))
        return round(100.0 * float(a['y'].sum() / ctm.predict(q, a).sum() - 1.0), 2)

    def rows(check, q, dirs):
        return [dict(check=check, wall=name(d)[0], seed=int(name(d)[1]),
                     t_settle_s=round(q[0], 3), v_strafe=round(q[1], 4), t_point_s=round(q[2], 4),
                     traj_v1_error_pct=error(ctm.preset_params(TimeModel.preset('traj_v1')), d),
                     error_pct=error(q, d)) for d in dirs]
    new = [os.path.join(root, f'{w}_s{31 + i + 6 * k}') for k in range(2)
           for i, w in enumerate(ROLES)]
    # 一站也没有完成的运行不参与拟合与检验
    first, second = ([d for d in part if load_run(d)[1]] for part in (new[:6], new[6:]))
    same = [os.path.join(HERE, '..', 'execution_issues', 'runs', d) for d in SAME_VERSION]
    q = fit(first + same)
    out = rows('calibration', q, first + same) + rows('held_out_runs', q, second)
    for w in (*ROLES, name(same[-1])[0]):
        out += rows('held_out_wall', fit([d for d in first + same if name(d)[0] != w]),
                    [d for d in first + second + same if name(d)[0] == w])
    for check in ('calibration', 'held_out_runs', 'held_out_wall'):
        for k in ('traj_v1_error_pct', 'error_pct'):
            e = [r[k] for r in out if r['check'] == check]
            print(f'{check} {k}：{len(e)} 次，{min(e):+.2f} 至 {max(e):+.2f} %，绝对值的中位数 '
                  f'{statistics.median(map(abs, e)):.2f} %，±2 % 以内 '
                  f'{sum(abs(x) <= 100 * TIME_TOL for x in e)} 次')
    return out


def run_row(d, pred, bands, extra):
    wall, seed = os.path.basename(d).rsplit('_s', 1)
    p = pred[wall]
    r = dict(wall=wall, seed=int(seed), stations=int(p['stations']), stations_done=0,
             predicted_s=float(p['t_total_s']), band_p5_mm=float(p['run_max_p5_mm']),
             band_p95_mm=float(p['run_max_p95_mm']), time_ok=False, est_ok=False)
    s, st = load_run(d)
    r.update({k: s[k] for k in ('stations_done', 'recoveries', 'sim_time_s') if k in s})
    if not st:
        return r
    lateral = [float(x['lateral_mm']) for x in st]
    est = [float(x['sensed_lateral_mm']) - v for x, v in zip(st, lateral)]
    tip = tip_errors(st, LEVER)[0]
    inside = [float(b['p2_5_mm']) <= e <= float(b['p97_5_mm']) for b, e in zip(bands[wall], est)]
    r.update(measured_s=s['stations_total_s'],
             est_max_mm=round(max(map(abs, est)), 2), stations_in_95=f'{sum(inside)}/{len(est)}',
             arrival_max_mm=round(max(map(abs, lateral)), 2),
             tip_max_mm=round(max(map(abs, tip)), 2),
             path_err_max_mm=s['path_err_max_mm'], coverage=s['coverage'])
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
    for d in sorted(glob.glob(os.path.join(HERE, root, '*_s*'))):
        st = load_run(d)[1]
        wall, seed = os.path.basename(d).rsplit('_s', 1)
        for r, tip, est in zip(st, *(tip_errors(st, LEVER) if st else ((), ()))):
            u = float(r['u_c'])
            out.append(dict(root=root, wall=wall, seed=int(seed), station=int(r['station']),
                            u_c=round(u, 4),
                            tag_distance_m=round(min(abs(u - t) for t in TAGS[root]), 3),
                            tag_seen=int(float(r['since_fix_m']) < SEEN),
                            tip_mm=round(float(tip), 2), estimate_mm=round(-float(est), 2)))
    return out


def covered_rows(root, stations, three_tags, n_stations):
    """标记铺满时每次运行一行，与离线预测、与同一种子三个标记的运行并列；n_stations：墙 → 站数."""
    stations = [r for r in stations if r['root'] == root]
    pred = {r['wall']: r for r in rows_of(os.path.join(HERE, 'far_stations.csv'))
            if r['config'] == 'covered'}
    before, out = {(r['wall'], r['seed']): r for r in three_tags}, []
    for wall in ROLES:
        for d in sorted(glob.glob(os.path.join(HERE, root, f'{wall}_s*'))):
            seed, s = int(d.rsplit('_s', 1)[1]), load_run(d)[0]
            tip = [abs(r['tip_mm']) for r in stations if (r['wall'], r['seed']) == (wall, seed)]
            b, p = before.get((wall, seed), {}), pred[wall]
            out.append(dict(
                wall=wall, seed=seed, stations=n_stations[wall], stations_done=len(tip),
                tip_max_mm=max(tip, default=''), predicted_mean_mm=p['tip_max_mean_mm'],
                predicted_p95_mm=p['tip_max_p95_mm'], within_3mm=sum(t <= TOL for t in tip),
                tip_ok=sum(t <= TOL for t in tip) == n_stations[wall],
                coverage=s.get('coverage', ''), path_err_max_mm=s.get('path_err_max_mm', ''),
                measured_s=s.get('stations_total_s', ''), recoveries=s.get('recoveries', ''),
                three_tags_tip_max_mm=b.get('tip_max_mm', ''),
                three_tags_coverage=b.get('coverage', '')))
    return out


def print_groups(stations):
    """刀尖沿墙误差按到标记的距离、按到站时是否看得到标记分组；每面墙不超过容差的比例与离线预测."""
    groups = ((f'离最近标记不超过 {NEAR} m', lambda r: r['tag_distance_m'] <= NEAR),
              (f'离最近标记超过 {NEAR} m', lambda r: r['tag_distance_m'] > NEAR),
              ('到站时看得到标记', lambda r: r['tag_seen']),
              ('到站时看不到标记', lambda r: not r['tag_seen']))
    for root in TAGS:
        for name, inside in groups:
            e = [abs(r['tip_mm']) for r in stations if r['root'] == root and inside(r)]
            if e:
                print(f'{root} {name}：{len(e)} 站，刀尖误差中位数 {statistics.median(e):.2f}、最大 '
                      f'{max(e):.2f} mm，超过 {TOL:g} mm 的 {sum(x > TOL for x in e)} 站')
    pred = {r['wall']: float(r['within_3mm_pct']) for r in rows_of(
        os.path.join(HERE, 'far_stations.csv')) if r['config'] == 'default'}
    expected, over = 0.0, 0
    for wall in ROLES:
        e = [abs(r['tip_mm']) for r in stations if r['root'] == 'runs' and r['wall'] == wall]
        n = sum(x > TOL for x in e)
        print(f'{wall}：{len(e)} 站中不超过 {TOL:g} mm 的占 {100.0 * (1 - n / len(e)):.0f} %，'
              f'离线预测 {pred[wall]:.0f} %')
        expected, over = expected + len(e) * (1 - pred[wall] / 100.0), over + n
    print(f'三个标记时超过 {TOL:g} mm 的共 {over} 站，离线预测 {expected:.0f} 站')


def print_pairs(stations):
    """标记铺满前后同一面墙、同一种子、同一站的刀尖误差之差（mm），只看原来就在标记附近的站."""
    at = {root: {(r['wall'], r['seed'], r['station']): r for r in stations if r['root'] == root}
          for root in TAGS}

    def pairs(a, b, inside):
        return [abs(abs(r['tip_mm']) - abs(at[a][k]['tip_mm'])) for k, r in at[b].items()
                if k in at[a] and inside(at[a][k])]
    for a, b, inside, text in (
            ('runs', 'runs_covered', lambda r: r['tag_distance_m'] <= NEAR,
             f'原来的三个标记 {NEAR} m 以内的站，铺满前后'),
            ('runs_covered', 'runs_high', lambda r: True, '标记离地 0.70 m 与 0.95 m')):
        e = pairs(a, b, inside)
        if e:
            print(f'{text}刀尖误差之差：{len(e)} 站，中位数 {statistics.median(e):.2f}、最大 '
                  f'{max(e):.2f} mm')


def example_rows():
    """原来的示例墙：三个标记离地 0.70 m（execution_issues）与 0.95 m 的运行，逐次一行."""
    out = []
    for height, root, name in (
            (0.70, os.path.join(HERE, '..', 'execution_issues', 'runs'), 'clock100_wall_s{}'),
            (0.95, os.path.join(HERE, 'runs_example_high'), 'example_s{}')):
        for seed in (41, 42):
            d = os.path.join(root, name.format(seed))
            if not os.path.isdir(d):
                continue
            s, st = load_run(d)
            tip = tip_errors(st, LEVER)[0] if st else ()
            out.append(dict(
                tag_height_m=height, seed=seed, stations_done=len(st),
                tip_max_mm=max((round(abs(float(e)), 2) for e in tip), default=''),
                arrival_max_mm=max((round(abs(float(r['lateral_mm'])), 2) for r in st),
                                   default=''),
                coverage=s.get('coverage', ''), measured_s=s.get('stations_total_s', ''),
                recoveries=s.get('recoveries', '')))
    return out


def mean_period(d):
    """横移中估计循环的平均周期（ms）."""
    with gzip.open(os.path.join(d, 'ekf_trace.csv.gz'), 'rt', encoding='utf-8') as f:
        t = [(float(r['t']), r['phase'] == 'move') for r in csv.DictReader(f)]
    dt = [b[0] - a[0] for a, b in zip(t[:-1], t[1:]) if a[1] and b[1] and 0 < b[0] - a[0] < 0.6]
    return 1000 * sum(dt) / len(dt)


def height_rows():
    """同墙、同种子在两种标记高度（离地 0.70 m 与 0.95 m）下的运行配对，一对一行."""
    pairs = [(d, d.replace('runs_covered', 'runs_high'))
             for d in sorted(glob.glob(os.path.join(HERE, 'runs_covered', '*_s*')))]
    pairs += [(d, d.replace('_low_', '_high_'))
              for d in sorted(glob.glob(os.path.join(HERE, 'runs_height', '*_low_s*')))]
    out = []
    for low, high in pairs:
        r = dict(wall=os.path.basename(low).split('_')[0], seed=int(low.rsplit('_s', 1)[1]),
                 alternated=int('runs_height' in low))
        for name, d in (('low', low), ('high', high)):
            st = load_run(d)[1] if os.path.isdir(d) else ()
            if not st:
                break
            u = np.array([float(x['u_c']) for x in st]) - TAGS['runs'][0]
            tip = np.array(tip_errors(st, LEVER)[0], float)
            r[f'tip_max_{name}_mm'] = round(float(np.abs(tip).max()), 2)
            r[f'slope_{name}_mm_per_m'] = round(float(u @ tip / (u @ u)), 3)
            r[f'period_{name}_ms'] = round(mean_period(d), 1)
        else:
            out.append(r)
    return out


def print_height(rows):
    """两种标记高度的配对差：误差斜率与最大误差，平均、95 % 区间与 Wilcoxon 符号秩检验."""
    from scipy import stats
    for name, group in (('全部', rows), ('同一程序、先后交替', [r for r in rows if r['alternated']])):
        for a, b, unit in (('slope_low_mm_per_m', 'slope_high_mm_per_m', 'mm/m'),
                           ('tip_max_low_mm', 'tip_max_high_mm', 'mm'),
                           ('period_low_ms', 'period_high_ms', 'ms')):
            low, high = (np.abs([r[k] for r in group]) for k in (a, b))
            d = high - low
            if len(d) < 3:
                continue
            half = stats.t.ppf(0.975, len(d) - 1) * d.std(ddof=1) / math.sqrt(len(d))
            print(f'{name} {len(d)} 对，{a.split("_")[0]}：0.70 m {low.mean():.2f}、0.95 m '
                  f'{high.mean():.2f} {unit}，差 {d.mean():+.2f} ± {half:.2f}，较大的 {sum(d > 0)} 对，'
                  f'Wilcoxon p = {stats.wilcoxon(d).pvalue:.3f}')


def print_high_time():
    """标记在 0.95 m 的运行比两个时间模型长多少；模型在 0.70 m 标定，不含滑台多走的时间."""
    dirs = [d for k in ('runs_high/*_s*', 'runs_example_high/*_s*', 'runs_height/*_high_s*')
            for d in sorted(glob.glob(os.path.join(HERE, k))) if load_run(d)[1]]
    for name in ('traj_v1', 'traj_v2'):
        q, e = ctm.preset_params(TimeModel.preset(name)), []
        for d in dirs:
            a = ctm.arrays(ctm.load([d]))
            e.append(100.0 * float(a['y'].sum() / ctm.predict(q, a).sum() - 1.0))
        if e:
            print(f'标记在 0.95 m 的 {len(e)} 次运行比 {name} 的预测长 {min(e):.1f} % 至 {max(e):.1f} %')


def measurement_errors():
    """
    底盘停稳时（沿墙、离墙与朝向都不再变化）单帧标记测量的沿墙误差对标记横向位置的直线.

    返回 [(标记高度, 帧数, 截距, 斜率, 斜率的自助样本)]；同一站的各帧不独立，自助法按站抽样。
    """
    out, rng = [], np.random.default_rng(0)
    ids = {0: 1.505, 2: 2.105, 4: 2.705, 6: 0.905, 7: 3.305, 8: 3.905}
    for name, z in (('low', 0.70), ('high', 0.95)):
        stations = {}
        root = os.path.join(HERE, 'runs_covered' if name == 'low' else 'runs_high')
        for d in sorted(glob.glob(os.path.join(root, '*_s*'))
                        + glob.glob(os.path.join(HERE, 'runs_height', f'strafe_{name}_s*'))):
            if not os.path.exists(os.path.join(d, 'ekf_trace.csv.gz')):
                continue
            last = None
            with gzip.open(os.path.join(d, 'ekf_trace.csv.gz'), 'rt', encoding='utf-8') as f:
                for r in csv.DictReader(f):
                    t, u, dist, psi = (float(r[k]) for k in ('t', 'true_u', 'true_d', 'true_psi'))
                    dt = t - last[0] if last else 0.0
                    still = (dt > 0 and math.hypot(u - last[1], dist - last[2]) < 0.003 * dt
                             and abs(psi - last[3]) < math.radians(0.2) * dt)
                    last = t, u, dist, psi
                    for tag in r['tag_xy'].split() if still else ():
                        i, x, y = tag.split(':')
                        right = -(float(y) * math.cos(psi) + float(x) * math.sin(psi))
                        true = ids[int(i)] - TAGS['runs'][0] - u
                        if abs(right - true) < 0.003:
                            stations.setdefault((d, r['segment']), []).append(
                                (true, 1000 * (right - true)))
        if stations:
            groups = [np.array(g) for g in stations.values()]
            data = np.vstack(groups)
            slope, mean = np.polyfit(data[:, 0], data[:, 1], 1)
            # 每站的 n、Σx、Σy、Σx²、Σxy，重抽时只需相加
            total = np.array([[len(g), g[:, 0].sum(), g[:, 1].sum(), (g[:, 0] ** 2).sum(),
                               (g[:, 0] * g[:, 1]).sum()] for g in groups])
            n, sx, sy, sxx, sxy = np.array(
                [total[rng.integers(0, len(total), len(total))].sum(axis=0)
                 for _ in range(4000)]).T
            out.append((z, len(data), mean, slope, (n * sxy - sx * sy) / (n * sxx - sx * sx)))
    return out


def print_directions(stations):
    """槽线覆盖率按槽的方向、按本站刀尖误差是否超过容差拆开（取样与容差同执行器：5 mm、3 mm）."""
    for root in TAGS:
        n = {}
        for r in stations:
            if r['root'] != root:
                continue
            d = os.path.join(HERE, root, f'{r["wall"]}_s{r["seed"]}')
            for vertical, seen, length in piece_coverage(d, r['station']):
                key = ('竖槽' if vertical else '横槽',
                       f'本站刀尖误差{"超过" if abs(r["tip_mm"]) > TOL else "不超过"} {TOL:g} mm')
                a = n.setdefault(key, [0, 0, 0.0])
                a[0], a[1], a[2] = a[0] + seen.sum(), a[1] + len(seen), a[2] + length
        for key in sorted(n):
            print(f'{root} {key[0]}，{key[1]}：{n[key][2]:.2f} m，切到 {n[key][0]} / {n[key][1]} 点')


def piece_coverage(d, station, cache={}):
    """一次运行中一站的各段槽 → [(是否竖直, 各取样点是否切到, 长度 m), ...]."""
    if d not in cache:
        with open(os.path.join(d, 'slot_plan.yaml'), encoding='utf-8') as f:
            plan = yaml.safe_load(f)
        with gzip.open(os.path.join(d, 'tool_trace.csv.gz'), 'rt', encoding='utf-8') as f:
            tip = np.array([(float(r['u']), float(r['v'])) for r in csv.DictReader(f)
                            if r['phase'] == 'cut' and int(r['station']) >= 0])
        cache[d] = {s['index']: s['pieces'] for s in plan['stations']}, tip
    pieces, tip = cache[d]
    out = []
    for piece in pieces[station]:
        for (ua, va), (ub, vb) in zip(piece, piece[1:]):
            length = math.hypot(ub - ua, vb - va)
            n = max(1, math.ceil(length / 0.005)) + 1
            q = np.column_stack((np.linspace(ua, ub, n), np.linspace(va, vb, n)))
            near = np.hypot(*(q[:, None, :] - tip[None, :, :]).transpose(2, 0, 1)).min(axis=1)
            out.append((abs(vb - va) > abs(ub - ua), near < 1e-3 * TOL, length))
    return out


def tag_conflicts():
    """把铺满作业范围的六个标记作为障碍加入墙面，检查原来的槽线是否冲突."""
    import select_walls as sw
    planner, robot = sw.OrientedAStar(), sw.sp.RobotModel()
    tm = sw.sp.TimeModel.preset(sw.TIME_MODEL)
    for name in ROLES:
        with open(os.path.join(HERE, 'walls', f'{name}.yaml'), encoding='utf-8') as f:
            scene, wall = sw.sp.scene_from_config(yaml.safe_load(f))
        slots, _ = sw.tp.joint_routes(scene, wall, robot, planner, tm, sw.MARKER_U, stats={})
        wall_only = [o for o in scene.obstacles if not o.label.startswith('AprilTag')]
        for v in (70, 95):                                   # 标记中心离地的高度（cm）
            scene.obstacles = wall_only + [
                sw.wr.Rect(round(100 * u) - 6, v - 6, 12, 12, 'box', f'AprilTag u = {u}')
                for u in SIX]
            bad = {k: n for k, n in sw.tp.plan_violations(scene, slots, robot).items() if n}
            print(f'{name}，标记离地 {v / 100:.2f} m：{bad or "没有冲突"}', flush=True)


def lift_times():
    """标记与观测位姿抬高 0.25 m 后，各站第一段换位（观测位姿 → 第一个机械臂点）多用的时间."""
    sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'src', 'scr_arm_controller'))
    from scr_arm_controller.arm_trajectory import (ARM_MOTION_PARAMS, limits_from_params,
                                                   segment_time)
    from scr_arm_controller.cut_schedule import ARM_X0, ARM_Y0, ARM_Z0
    limits, out = limits_from_params(ARM_MOTION_PARAMS), []
    plans = [(w, os.path.join(HERE, 'plans', f'{w}.yaml')) for w in ROLES] + [
        ('example', os.path.join(HERE, '..', 'plan_validation', 'plans', 'plan_joint.yaml'))]
    for name, path in plans:
        with open(path, encoding='utf-8') as f:
            first = [s['points'][0] for s in yaml.safe_load(f)['stations']]
        low, high = (sum(segment_time('rapid', (lift, 0.0, 0.02, 0.0), (
            q['z'] - ARM_Z0, ARM_Y0 - q['y'], ARM_X0 - q['x'], math.radians(q['rotation'])),
            limits) for q in first) for lift in (-0.15, 0.10))
        out.append(dict(wall=name, stations=len(first), first_move_low_s=round(low, 2),
                        first_move_high_s=round(high, 2), extra_s=round(high - low, 2)))
        print('  '.join(f'{k}={v}' for k, v in out[-1].items()))
    write('high_lift.csv', out, out[0].keys())


def tag_figure(stations, out):
    """刀尖沿墙误差随到最近标记的距离：三个标记与铺满作业范围."""
    import figstyle as fs
    fig, a = fs.subplots(1, 1, width='single', height=2.5)
    a.axhline(TOL, color=fs.GREY, lw=0.6, ls=':')
    for root, role, name in (('runs', 'baseline', 'three tags'),
                             ('runs_covered', 'proposed', 'six tags at 0.70 m'),
                             ('runs_high', 'alt', 'six tags at 0.95 m, above the reach')):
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


def figure(rows, pred, held_out, out):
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
            a.plot(x, r['time_error_pct'], label='as predicted before the runs' if i == k == 0
                   else None, **fs.marker('proposed', ms=3.8))
            if (w, r['seed']) in held_out:
                a.plot(x, held_out[w, r['seed']], label='recalibrated, held-out run' if i == 0
                       else None, **fs.marker('alt', ms=3.8, mfc='white'))
            b.plot(x, r['est_max_mm'], label='Gazebo run' if i == k == 0 else None,
                   **fs.marker('proposed', ms=3.8))
    a.axhline(0, color=fs.GREY, lw=0.5)
    top = max([3.0] + [1.15 * abs(r['time_error_pct']) for r in rows if 'measured_s' in r])
    a.set_ylim(-3.0, 1.35 * top)
    a.legend(loc='upper left', fontsize=6.5, ncol=2)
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
    if '--conflicts' in sys.argv[1:]:
        return tag_conflicts()
    if '--lift' in sys.argv[1:]:
        return lift_times()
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
    model = time_model_check(root)
    write('time_model.csv', model, model[0].keys())
    figure(rows, pred, {(r['wall'], r['seed']): r['error_pct'] for r in model
                        if r['check'] == 'held_out_runs'},
           os.path.join(HERE, 'fig_other_walls.png'))
    stations = [r for root in TAGS if os.path.isdir(os.path.join(HERE, root))
                for r in station_rows(root)]
    write('stations_summary.csv', stations, stations[0].keys())
    print_groups(stations)
    print_pairs(stations)
    print_directions(stations)
    for root, name in SUMMARY.items():
        covered = covered_rows(root, stations, rows, {w: int(pred[w]['stations']) for w in ROLES})
        if covered:
            write(name, covered, covered[0].keys())
            for r in covered:
                print(root, '  '.join(f'{k}={v}' for k, v in r.items()))
    example = example_rows()
    write('example_high.csv', example, example[0].keys())
    for r in example:
        print('示例墙', '  '.join(f'{k}={v}' for k, v in r.items()))
    pairs = height_rows()
    if pairs:
        write('height_pairs.csv', pairs, pairs[0].keys())
        for r in pairs:
            print('两种高度', '  '.join(f'{k}={v}' for k, v in r.items()))
        print_height(pairs)
        print_high_time()
        still = measurement_errors()
        for z, n, mean, slope, _ in still:
            print(f'标记离地 {z:.2f} m，停稳时单帧标记测量的沿墙误差：{n} 帧，标记在正前方时 '
                  f'{mean:+.2f} mm，每偏右 1 m 变化 {slope:+.2f} mm')
        if len(still) == 2:
            lo, hi = np.percentile(still[1][4] - still[0][4], [2.5, 97.5])
            print(f'两种高度的斜率差 {still[1][3] - still[0][3]:+.2f} mm/m，'
                  f'95 % 区间 {lo:+.2f} 至 {hi:+.2f}')
    tag_figure(stations, os.path.join(HERE, 'fig_tag_distance.png'))


if __name__ == '__main__':
    main()
