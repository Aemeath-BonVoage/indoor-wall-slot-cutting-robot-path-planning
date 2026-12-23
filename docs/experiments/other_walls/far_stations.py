#!/usr/bin/env python3
"""
减小远离标记的停靠站误差的两种办法，离线比较（README 第 6 节）.

  OPENBLAS_NUM_THREADS=1 python3 far_stations.py     # → far_stations.csv（3 进程约 4 min，不需要 ROS）

模型、墙面与随机数同 predict.py（事前预测），每次试验的各种配置共用同一组随机数，逐次配对：
  default  执行时的默认配置：三个标记（u = 1.505、2.105、2.705 m），横移比例从 0 ± 5 % 学起；
  learned  横移比例的初值取 LEARNED：此前 6 次整墙运行结束时的估计（−2.7 % 至 −3.1 %）的平均值，
           标准差放宽到 0.5 %，覆盖各次之间的差别；
  covered  标记按同样的 0.6 m 间距铺满作业范围（u = 0.905 至 3.905 m，共六个），横移比例同
           default。增加的标记同样是规划的障碍，这里没有重新规划槽线与停靠站。
每次试验取各站的最大值：沿墙估计误差 |û − u|，以及补偿后的刀尖沿墙误差 |−(û − u) + 0.69 (ψ̂ − ψ)|
（ψ 逆时针为正，刀尖在底盘中心前方 0.69 m；不含机械臂误差）。within_3mm_pct 为刀尖误差不超过 3 mm
的停靠站所占比例（3 mm 即槽线覆盖率的容差）。另外打印默认配置下每面墙 2 次、共 12 次运行中误差超过
3 mm 的停靠站总数的分布（从各墙的试验中随机取 2 次，重复 20000 次），与实测的站数对照。
"""
import argparse
import csv
from multiprocessing import Pool
import os

import numpy as np
import yaml

import predict as pr
import wall_sim as ws

HERE = os.path.dirname(os.path.abspath(__file__))
LEARNED = dict(scale_init=-0.028, scale_sigma=0.005)
EXTRA_TAGS = {6: -0.6, 7: 1.8, 8: 2.4}               # 相对参考标记（m），同 tags_covered.yaml
LEVER = 0.69
CONFIGS = ('default', 'learned', 'covered')
FIELDS = ('wall', 'config', 'trials', 'est_max_mean_mm', 'est_max_p95_mm', 'tip_max_mean_mm',
          'tip_max_p95_mm', 'within_3mm_pct', 'better_than_default_pct')


def trial(job):
    """(墙, 种子) → 各配置、各站的 [沿墙估计误差, 刀尖沿墙误差]（mm）."""
    role, seed = job
    with open(os.path.join(HERE, 'plans', role + '.yaml')) as f:
        rel = [s['u_c'] - pr.MARKER_U_PLAN for s in yaml.safe_load(f)['stations']]
    model, tags = ws.load_model(), ws.layouts()[3]
    scn = pr.synthetic(('default_s1', 'default_s2')[seed % 2], rel)
    rng = np.random.default_rng(1000 + seed)                 # 与 predict.py 相同
    base = ws.Trial(scn, model, rng, tags)
    base.odom = pr.encoder_odometry(scn, model, rng)
    seen = dict(base.tags)
    more = ws.Trial(scn, model, np.random.default_rng([seed, 7]), EXTRA_TAGS).tags
    out = []
    for config in CONFIGS:
        layout = {**tags, **EXTRA_TAGS} if config == 'covered' else tags
        base.tags = {**seen, **more} if config == 'covered' else seen
        r = ws.run_pass(scn, base, ws.make_map(layout), 'slam', True, prior_sigma=None,
                        map_floor=pr.FLOOR, record=True,
                        ekf_kw=LEARNED if config == 'learned' else {})
        e_u, e_psi = r['trace'][scn['stations']][:, [1, 3]].T
        out.append([1e3 * e_u, 1e3 * (LEVER * e_psi - e_u)])
    return role, out


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('-n', type=int, default=100, help='每面墙的试验次数')
    ap.add_argument('-j', type=int, default=3, help='进程数')
    args = ap.parse_args()
    data = {role: [] for role in pr.ROLES}
    with Pool(args.j) as pool:
        for role, e in pool.imap(trial, [(r, k) for r in pr.ROLES for k in range(args.n)],
                                 chunksize=5):
            data[role].append(e)
    rows, rng, total = [], np.random.default_rng(0), 0
    for role, e in data.items():
        e = np.abs(np.array(e))                              # 试验 × 配置 × 量 × 站
        m = e.max(axis=3)
        total = total + rng.choice((e[:, 0, 1] > 3.0).sum(axis=1), (20000, 2)).sum(axis=1)
        for i, config in enumerate(CONFIGS):
            est, tip = m[:, i, 0], m[:, i, 1]
            rows.append(dict(
                wall=role, config=config, trials=len(e), est_max_mean_mm=round(est.mean(), 2),
                est_max_p95_mm=round(np.percentile(est, 95), 2),
                tip_max_mean_mm=round(tip.mean(), 2),
                tip_max_p95_mm=round(np.percentile(tip, 95), 2),
                within_3mm_pct=round(100.0 * (e[:, i, 1] <= 3.0).mean(), 1),
                better_than_default_pct='' if i == 0 else round(
                    100.0 * (tip < m[:, 0, 1]).mean())))
            print('  '.join(f'{k}={v}' for k, v in rows[-1].items()), flush=True)
    print(f'default，12 次运行中刀尖误差超过 3 mm 的停靠站：平均 {total.mean():.1f}，5–95 % 区间 '
          f'{np.percentile(total, 5):.0f}–{np.percentile(total, 95):.0f}，'
          f'不少于 25 站的概率 {(total >= 25).mean():.3f}')
    with open(os.path.join(HERE, 'far_stations.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)


if __name__ == '__main__':
    main()
