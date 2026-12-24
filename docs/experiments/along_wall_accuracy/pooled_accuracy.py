#!/usr/bin/env python3
"""
仓库中的整墙运行：沿墙误差两个指标的合并统计（不需要 ROS / Gazebo，约 15 s）.

  python3 docs/experiments/along_wall_accuracy/pooled_accuracy.py

指标（每次运行取全部停靠站中绝对值最大的一站，另给逐站的统计）
  到站误差（底盘，补偿前）  列 arrival_*   E_u = lateral_mm：到站并进入定点保持 0.3 s 后，底盘真值
                            相对停靠站目标的沿墙偏差；
  刀尖沿墙误差（补偿后）    列 tip_*       (E_u − ê_u) − L·(E_ψ − ê_ψ)：机械臂点按传感器测得的
                            沿墙残差 ê_u 与朝向残差 ê_ψ 修正（slot_execution.compensate_points），
                            刀尖在底盘中心前方 L = 机械臂伸出量 + 刀具前伸（空切时 0.69 m），剩下的是
                            两项残差的测量误差之差；
  沿墙估计误差              列 estimate_*  E_u − ê_u，即 u − û。此前的报告与图把它称为“补偿后刀尖沿墙
                            误差”，漏掉了朝向一项。

竖切段上规划的 u 是常数，刀尖真值（tool_trace.csv.gz）与它之差是刀尖沿墙误差的直接测量，用来检查
上面两个推算（列 cut_*；带切割力的运行不参与，切割中底盘还会被推开）。

合并规则（只看配置，不看结果）
  1. 范围：EXPERIMENTS 列出的各实验中有 stations.csv 与 task_layer.log 的运行，即改用编码器误差
     模型的轮式里程计之后的全部整墙运行；作废运行（gazebo_runs_discarded/）不计；仿真时钟改为
     100 Hz、传感器改为分线程接收之后的运行（LATER）在各自的报告中单独给出，也不计；
  2. 配置由运行自身的记录读出：标记地图、是否在线估计、定点保持控制律取自 task_layer.log，横移
     比例取自 summary.yaml，打滑种子、切割力与编码器误差开关取自 command.txt；
  3. 11 个停靠站全部完成、编码器误差开启、不加切割力、估计横移比例、标记地图间距 0.6 m 的运行按
     地图的用法合并：known_map（记录值准确，按已知值使用）、online_map（在线估计）、
     defaults（默认参数：在线估计 + 扰动观测器保持 + 周期保护）；在线估计的两组另按先验的来源
     分列（列 map_prior，汇总表中的 online_map/…、defaults/… 各行）：correct 记录值准确，
     record_error 记录值有误差，second_pass 先验为上一遍运行导出的估计（第二遍，先验已经接近
     真实位置，不能算作“记录值有误差”）；
  4. 组内不区分选线、机械臂执行方式与参数、定点保持控制律：到站误差在机械臂运动之前测得；
  5. 其余运行按各自的配置名单列（loaded 为 known_map 加切割力）。
打滑种子只用过 1、2、3，同一组的运行不是相互独立的打滑样本，统计量只描述这些运行的范围。
每组另计横移中沿墙估计一度偏离真值 20 mm 以上的运行数（runs_off_20mm，任务节点的消息接收滞后或
站间没有标记更新）与最长一段横移的耗时。

顺带核对三件事：
  时间模型      对执行方式与某个预设（slot_plan.TIME_MODELS）相同、且没有参与其标定的运行，比较各站
                耗时之和与预测；误差为预测 − 实测，百分比相对实测耗时；
  首次精对位    每次运行开工时的精对位（ekf_trace.csv 中第一段 align 的最后一个控制周期，即宣布到位的
                周期）：底盘真值相对目标（离墙 0.70 m、正对参考标记）的误差、瞄准点误差 u − L·ψ，以及
                朝向估计误差与滤波器给出的标准差之比。按打滑种子列出；
  估计的滞后    标记间距 0.6 m + 横移比例估计的运行（NEAR 各组）中，对每段横移求使估计 u(t) 与真值
                u(t − τ) 之差最小的 τ（步长 0.05 s）。没有偏离 20 mm 以上的横移给出正常情况下 τ 的
                范围，每次运行偏离最多的一段与它比较（列 lag_resolved：τ 大于这一范围）；作废运行
                STARVED 同样处理。

输出：pooled_accuracy.csv（每次运行一行）、pooled_accuracy_summary.csv（每组一行）、
pooled_time_check.csv（每个时间模型预设一行）、pooled_alignment.csv（首次精对位，每个打滑种子一行）、
pooled_estimate_lag.csv（估计的滞后，每次一度偏离 20 mm 以上的运行一行）、
fig_pooled_accuracy.png/.pdf。
"""
import collections
import csv
import glob
import gzip
import math
import os
import re
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
DOCS = os.path.join(REPO, 'docs')
sys.path.insert(0, DOCS)
sys.path.insert(0, os.path.join(REPO, 'src', 'scr_planner', 'python'))
import slot_plan  # noqa: E402

EXPERIMENTS = ('along_wall_accuracy/runs', 'plan_validation/runs', 'arm_trajectory/runs',
               'cutting_force/runs', 'execution_issues/runs', 'tag_map_estimation/gazebo_runs',
               'tag_map_estimation/gazebo_runs_defaults')
DEFAULTS = 'tag_map_estimation/gazebo_runs_defaults'
LATER = re.compile(r'(clock100_wall_|blas1_|mu0\.|[a-z]+_contact_)')
LIMIT = 6.0             # 图 (b) 的坐标范围（mm）
STANDOFF = 0.70         # 精对位的目标离墙距离（米）
# 标记间距 0.6 m + 横移比例估计的各组
NEAR = ('known_err5', 'known_map', 'online_map', 'defaults', 'loaded')
# 因传感器消息滞后而作废、但留有估计记录的一次运行
STARVED = 'tag_map_estimation/gazebo_runs_discarded/slam_err3_s1_starved'
# room.world 中各标记相对参考标记（ID 0）的沿墙位置（米）
TAG_U = {5: -0.3, 0: 0.0, 1: 0.3, 2: 0.6, 3: 0.9, 4: 1.2}
# 参与各时间模型标定的运行（slot_plan.TIME_MODELS 的注释）
CALIBRATION = {
    'align_v3': ('along_wall_accuracy/default_s1', 'along_wall_accuracy/default_s2',
                 'along_wall_accuracy/scale_tags_0.6_s1', 'along_wall_accuracy/scale_tags_0.6_s2'),
    'traj_v1': ('arm_trajectory/cont_dp11_s1', 'arm_trajectory/cont_dp11_s2',
                'arm_trajectory/cont_rule_s1', 'arm_trajectory/cont_rule_s2'),
    'cut_brick_v1': ('cutting_force/dobff_f5.5_joint_s1', 'cutting_force/dobff_f5.5_joint_s2',
                     'cutting_force/dobff_f5.5_rule_s1', 'cutting_force/dobff_f5.5_rule_s2'),
}
# cut_brick_v1 对应的机械臂参数（arm_motion.*）
CUT_BRICK = dict(material='brick', feed_ramp_time=2.0, split_plunge=True, scale_dry_plunge=True,
                 cut_dwell=1.0, feed_rate=0.0055, plunge_rate=0.0025)
# 汇总表的行序与说明
GROUPS = collections.OrderedDict([
    ('single_off', '一个标记，站间只用里程计（基线）'),
    ('single_on', '一个标记，横移时保留标记更新'),
    ('scale_single', '一个标记 + 横移比例估计'),
    ('tags_0.3', '标记间距 0.3 m'),
    ('tags_0.6', '标记间距 0.6 m'),
    ('tags_1.2', '标记间距 1.2 m'),
    ('scale_tags_1.2', '标记间距 1.2 m + 横移比例估计'),
    ('tags_0.6_err3', '标记间距 0.6 m，地图记录值偏 ±3 mm'),
    ('scale_tags_0.6_err3', '标记间距 0.6 m + 横移比例估计，记录值偏 ±3 mm'),
    ('known_err5', '标记间距 0.6 m + 横移比例估计，记录值偏 ±5 mm'),
    ('known_map', '标记间距 0.6 m + 横移比例估计，记录值准确（合并）'),
    ('online_map', '标记间距 0.6 m + 横移比例估计，在线估计地图（合并）'),
    ('defaults', '默认参数：在线估计地图 + 扰动观测器保持 + 周期保护'),
    ('loaded', '同 known_map，加切割力（合并）'),
])
# 在线估计标记地图时先验（标记地图文件）的来源：列 map_prior 与说明
PRIORS = collections.OrderedDict([
    ('correct', '其中记录值准确'),
    ('record_error', '其中记录值偏 ±3 或 ±5 mm'),
    ('second_pass', '其中第二遍：先验为首遍导出的估计'),
])


def read_csv(path):
    f = open(path, newline='') if os.path.exists(path) else gzip.open(path + '.gz', 'rt')
    with f:
        return list(csv.DictReader(f))


def read_yaml(path):
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def read_text(path):
    if not os.path.exists(path):
        return ''
    with open(path, encoding='utf-8', errors='replace') as f:
        return f.read()


def run_dirs():
    """合并规则第 1 条：全部运行目录 → [(实验目录, 路径)]."""
    out = []
    for exp in EXPERIMENTS:
        for f in sorted(glob.glob(os.path.join(DOCS, 'experiments', exp, '*', 'stations.csv'))):
            d = os.path.dirname(f)
            if LATER.match(os.path.basename(d)):
                continue
            if os.path.exists(os.path.join(d, 'task_layer.log')):
                out.append((exp, d))
    return out


def read_map(path):
    """标记地图（日志中的路径）→（与世界中实际位置之差的最大值 mm，先验的来源 PRIORS）."""
    path = path.replace('~/colcon_ws/', '')
    if path.startswith('install/scr_arm_controller/share/scr_arm_controller/'):
        path = 'src/scr_arm_controller/' + path.split('share/scr_arm_controller/')[1]
    tag_map = read_yaml(os.path.join(REPO, path))['tag_map']
    error = round(1e3 * max(abs(float(t['u']) - TAG_U[int(t['id'])]) for t in tag_map['tags']), 2)
    if 'covariance' in tag_map:         # 估计器导出的地图带协方差，人工记录的没有
        return error, 'second_pass'
    return error, 'record_error' if error else 'correct'


def arm_params(d):
    """本次运行覆盖的机械臂参数（arm_motion.*）；没有参数文件或没有覆盖时为空."""
    for name in ('skill_params.yaml', 'alignment_params.yaml'):
        path = os.path.join(d, name)
        if os.path.exists(path):
            node = next(iter(read_yaml(path).values()))
            return node['ros__parameters'].get('arm_motion', {})
    return {}


def read_config(exp, d, summary):
    """合并规则第 2 条：由运行自身的记录读出配置."""
    log = read_text(os.path.join(d, 'task_layer.log'))
    cmd = read_text(os.path.join(d, 'command.txt'))
    m = re.search(r'标记地图 (\S+)：(\d+) 个标记，最大间距 ([\d.]+) m', log)
    hold = re.search(r'定点保持控制律：(\w+)', log)
    seed = re.search(r'odom_seed:=(\d+)', cmd)
    error, prior = read_map(m.group(1)) if m else ('', '')
    online = '标记地图在线估计已开启' in log
    return dict(
        experiment=exp.split('/')[0], run=os.path.basename(d),
        seed=int(seed.group(1)) if seed else '',
        map_file=os.path.basename(m.group(1)) if m else '',
        spacing_m=float(m.group(3)) if m else '',
        map_error_mm=error, online_map=online, map_prior=prior if online else '',
        scale=(summary.get('final_sigma_scale') or 0.0) > 0.0,
        hold=hold.group(1) if hold else 'p',
        arm='trajectory' if '连续轨迹：' in log else 'point_to_point',
        arm_params=' '.join(f'{k}={v}' for k, v in arm_params(d).items()),
        cutting_force='cutting_force:=true' in cmd,
        odom_error='odom_error:=false' not in cmd)


def group_of(exp, c, stations, done):
    """合并规则第 3–5 条：运行所属的组."""
    config = re.sub(r'(_bag)?_s\d+$', '', c['run'])
    if stations != 11 or done != 11:
        return 'other:' + config
    if not c['odom_error']:
        return 'other:' + config
    if c['cutting_force']:
        return 'loaded'
    if exp == DEFAULTS:
        return 'defaults'
    if c['scale'] and c['spacing_m'] == 0.6:
        if c['online_map']:
            return 'online_map'
        if c['map_error_mm'] == 0.0:
            return 'known_map'
    return config if config in GROUPS else 'other:' + config


def cut_check(d, plan, stations, lever):
    """竖切段：刀尖真值的沿墙误差与两个推算 → [(真值, 刀尖沿墙误差, 沿墙估计误差)]（mm）."""
    if not glob.glob(os.path.join(d, 'tool_trace.csv*')):
        return []
    tr = read_csv(os.path.join(d, 'tool_trace.csv'))
    st = np.array([int(r['station']) for r in tr])
    cut = np.array([r['phase'] == 'cut' for r in tr])
    u, v = (np.array([float(r[k]) for r in tr]) for k in ('u', 'v'))
    out = []
    for k, s in enumerate(plan['stations']):
        for piece in s['pieces']:
            for (ua, va), (ub, vb) in zip(piece[:-1], piece[1:]):
                if abs(ua - ub) > 1e-6 or k >= len(stations):
                    continue
                lo, hi = min(va, vb) + 0.01, max(va, vb) - 0.01       # 去掉两端各 1 cm
                m = (st == k) & cut & (v > lo) & (v < hi) & (np.abs(u - ua) < 0.04)
                if m.sum() < 5:
                    continue
                tip, estimate = tip_errors(stations[k:k + 1], lever)
                out.append((1e3 * (float(np.median(u[m])) - ua), tip[0], estimate[0]))
    return out


def tip_errors(stations, lever):
    """逐站的（刀尖沿墙误差，沿墙估计误差）（mm）；lever 为刀尖在底盘中心前方的距离（米）."""
    f = {k: np.array([float(r[k]) for r in stations])
         for k in ('lateral_mm', 'sensed_lateral_mm', 'yaw_deg', 'sensed_yaw_deg')}
    estimate = f['lateral_mm'] - f['sensed_lateral_mm']
    return estimate - 1e3 * lever * np.radians(f['yaw_deg'] - f['sensed_yaw_deg']), estimate


def time_model(c, group, params):
    """执行方式对应的时间模型预设；参数扫描等没有对应预设的运行返回空串."""
    if 'material' in params:
        return 'cut_brick_v1' if params == CUT_BRICK else ''
    if c['arm'] == 'trajectory':
        return '' if params else 'traj_v1'
    # along_wall 的其他配置站间不回观测位姿，或按行程重新对位，执行路径与 align_v3 不同
    return 'align_v3' if group == 'known_map' or c['experiment'] != 'along_wall_accuracy' else ''


def strafe_check(d, stations):
    """横移中沿墙估计偏离真值 20 mm 以上的控制周期数、最长一段横移的耗时（s）."""
    n = 0
    if glob.glob(os.path.join(d, 'ekf_trace.csv*')):
        for r in read_csv(os.path.join(d, 'ekf_trace.csv')):
            if r['phase'] == 'move' and r['true_u'] not in ('', 'nan'):
                n += abs(float(r['u']) - float(r['true_u'])) > 0.02
    return n, round(max(float(r['move_s']) for r in stations), 1)


def strafe_lags(d):
    """各段横移中估计相对真值的滞后，每段一项；不足 5 个控制周期的段不计."""
    rows = [r for r in read_csv(os.path.join(d, 'ekf_trace.csv'))
            if r['phase'] == 'move' and r['true_u'] not in ('', 'nan')]
    t, u, true_u = (np.array([float(r[k]) for r in rows]) for k in ('t', 'u', 'true_u'))
    taus = np.arange(0.0, 2.01, 0.05)
    out = []
    for k in np.split(np.arange(len(t)), np.where(np.diff(t) > 0.6)[0] + 1):
        if len(k) < 5:
            continue
        a, b, c = t[k], u[k], true_u[k]
        fit = [1e3 * rms(b[a - x >= a[0]] - np.interp(a[a - x >= a[0]] - x, a, c)) for x in taus]
        i = int(np.argmin(fit))
        off = np.abs(b - c)
        out.append(dict(cycles=len(k), cycles_off_20mm=int((off > 0.02).sum()),
                        max_error_mm=round(1e3 * float(off.max()), 1),
                        lag_s=round(float(taus[i]), 2), rms_at_lag_mm=round(fit[i], 1),
                        rms_without_lag_mm=round(fit[0], 1)))
    return out


def lag_table(rows, dirs):
    """每次一度偏离 20 mm 以上的运行取偏离最多的一段；另返回没有偏离的各段横移的滞后计数."""
    def worst(name, parts):
        return dict(run=name, **max(parts, key=lambda x: x['cycles_off_20mm']))

    out = [worst(STARVED, strafe_lags(os.path.join(DOCS, 'experiments', STARVED)))]
    normal = collections.Counter()
    for r, (_, d) in zip(rows, dirs):
        if r['group'] in NEAR:
            parts = strafe_lags(d)
            normal.update(x['lag_s'] for x in parts if not x['cycles_off_20mm'])
            if any(x['cycles_off_20mm'] for x in parts):
                out.append(worst(f'{r["experiment"]}/{r["run"]}', parts))
    for x in out:
        x['lag_resolved'] = x['lag_s'] > max(normal)
    return out, normal


def first_alignment(d, lever):
    """开工时精对位宣布到位的那个控制周期：真值误差（mm、°）与朝向估计误差 / 滤波器标准差."""
    rows = [r for r in read_csv(os.path.join(d, 'ekf_trace.csv'))
            if r['phase'] == 'align' and r['station'] == '-1']
    r = [x for x in rows if x['segment'] == rows[0]['segment']][-1]
    normal, lateral = float(r['true_d']) - STANDOFF, float(r['true_u'])
    psi = float(r['true_psi'])
    return dict(align_normal_mm=round(1e3 * normal, 2), align_lateral_mm=round(1e3 * lateral, 2),
                align_yaw_deg=round(math.degrees(psi), 3),
                align_aim_mm=round(1e3 * (lateral - lever * psi), 2),
                align_yaw_error_in_sigma=round((psi - float(r['psi'])) / float(r['sigma_psi']), 1))


def summarise_run(exp, d):
    st = read_csv(os.path.join(d, 'stations.csv'))
    summary = read_yaml(os.path.join(d, 'summary.yaml'))
    plan = read_yaml(os.path.join(d, 'slot_plan.yaml'))
    c = read_config(exp, d, summary)
    group = group_of(exp, c, len(plan['stations']), summary['stations_done'])
    lever = summary['arm_x_mean'] + plan['robot']['tool_offset']
    arrival = np.array([float(r['lateral_mm']) for r in st])
    tip, estimate = tip_errors(st, lever)
    errors = dict(arrival=arrival, tip=tip, estimate=estimate)
    cuts = np.array([] if c['cutting_force'] else cut_check(d, plan, st, lever)).reshape(-1, 3)
    row = dict(group=group, **c)
    row.update(stations=len(st), recoveries=summary['recoveries'])
    for name, e in errors.items():
        row[f'{name}_max_mm'] = round(float(np.abs(e).max()), 3)
        row[f'{name}_mean_abs_mm'] = round(float(np.abs(e).mean()), 3)
    row.update(vertical_cuts=len(cuts),
               cut_true_max_mm=round(float(np.abs(cuts[:, 0]).max()), 3) if len(cuts) else '')
    row['strafe_cycles_off_20mm'], row['longest_strafe_s'] = strafe_check(d, st)
    row.update(first_alignment(d, lever))
    preset = time_model(c, group, arm_params(d))
    row.update(stations_total_s=summary['stations_total_s'], time_model=preset,
               in_calibration='', predicted_s='', time_error_s='')
    if preset:
        p = slot_plan.plan_from_dict(plan)[0]
        t = slot_plan.predict_time(p.stations, p.start_u,
                                   slot_plan.TimeModel.preset(preset))['t_total']
        row.update(in_calibration=f'{c["experiment"]}/{c["run"]}' in CALIBRATION[preset],
                   predicted_s=t, time_error_s=round(t - summary['stations_total_s'], 1))
    return row, errors, cuts


def rms(x):
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else math.nan


def members(rows):
    """汇总表的各行：{名称: (说明, 运行序号)}；在线估计的两组之后按先验的来源分列."""
    out = collections.OrderedDict()
    for g, text in GROUPS.items():
        k = [i for i, r in enumerate(rows) if r['group'] == g]
        out[g] = (text, k)
        for prior, sub in PRIORS.items():
            ks = [i for i in k if rows[i]['map_prior'] == prior]
            if ks:
                out[f'{g}/{prior}'] = (sub, ks)
    return out


def summarise_group(name, text, rows, errors, cuts):
    out = dict(group=name, description=text, runs=len(rows),
               seeds=' '.join(str(s) for s in sorted({r['seed'] for r in rows})),
               experiments=' '.join(sorted({r['experiment'] for r in rows})))
    for key in ('arrival', 'tip', 'estimate'):
        m = [r[f'{key}_max_mm'] for r in rows]
        e = np.abs(np.concatenate([x[key] for x in errors]))
        out.update({f'{key}_max_median_mm': round(float(np.median(m)), 2),
                    f'{key}_max_lowest_mm': round(min(m), 2),
                    f'{key}_max_highest_mm': round(max(m), 2),
                    f'{key}_station_mean_mm': round(float(e.mean()), 2),
                    f'{key}_station_p95_mm': round(float(np.percentile(e, 95)), 2)})
    c = np.concatenate(cuts) if cuts else np.empty((0, 3))
    out.update(vertical_cuts=len(c),
               cut_true_mean_mm=round(float(np.abs(c[:, 0]).mean()), 2) if len(c) else '',
               cut_true_max_mm=round(float(np.abs(c[:, 0]).max()), 2) if len(c) else '',
               cut_rms_vs_tip_mm=round(rms(c[:, 0] - c[:, 1]), 2) if len(c) else '',
               cut_rms_vs_estimate_mm=round(rms(c[:, 0] - c[:, 2]), 2) if len(c) else '',
               runs_off_20mm=sum(r['strafe_cycles_off_20mm'] > 0 for r in rows),
               longest_strafe_s=max(r['longest_strafe_s'] for r in rows))
    return out


def time_check(rows):
    """各预设在未参与标定的运行上的误差（预测 − 实测，百分比相对实测）；超过 5 % 的运行单列."""
    out = []
    for preset in CALIBRATION:
        rs = [r for r in rows if r['time_model'] == preset and not r['in_calibration']]
        rel = [100.0 * r['time_error_s'] / r['stations_total_s'] for r in rs]
        far = [f'{r["experiment"]}/{r["run"]} {r["time_error_s"]:+.1f} s ({x:+.1f} % of measured; '
               f'measured {100.0 * (r["stations_total_s"] / r["predicted_s"] - 1.0):+.1f} % vs. '
               'predicted)' for r, x in zip(rs, rel) if abs(x) > 5.0]
        near = [(r['time_error_s'], x) for r, x in zip(rs, rel) if abs(x) <= 5.0]
        out.append(dict(time_model=preset, runs=len(rs), within_5pct=len(near),
                        error_low_s=min(e for e, _ in near), error_high_s=max(e for e, _ in near),
                        error_max_abs_pct=round(max(abs(x) for _, x in near), 1),
                        beyond_5pct='; '.join(far)))
    return out


def alignment_table(rows):
    """首次精对位：按打滑种子与是否开启编码器误差汇总."""
    sel = [(f'encoder errors, slip seed {s}', [r for r in rows if r['odom_error']
                                               and r['seed'] == s]) for s in (1, 2, 3)]
    sel += [('encoder errors, all', [r for r in rows if r['odom_error']]),
            ('no encoder errors', [r for r in rows if not r['odom_error']])]
    out = []
    for name, rs in sel:
        x = {k: np.array([r[f'align_{k}'] for r in rs])
             for k in ('normal_mm', 'lateral_mm', 'yaw_deg', 'aim_mm', 'yaw_error_in_sigma')}
        e = np.hypot(x['normal_mm'], x['lateral_mm'])
        out.append(dict(
            odometry=name, runs=len(rs), error_mean_mm=round(float(e.mean()), 2),
            error_std_mm=round(float(e.std()), 2), error_max_mm=round(float(e.max()), 2),
            above_1mm=int((e > 1.0).sum()),
            normal_mean_mm=round(float(x['normal_mm'].mean()), 2),
            lateral_mean_mm=round(float(x['lateral_mm'].mean()), 2),
            lateral_std_mm=round(float(x['lateral_mm'].std()), 2),
            yaw_mean_deg=round(float(x['yaw_deg'].mean()), 3),
            aim_abs_median_mm=round(float(np.median(np.abs(x['aim_mm']))), 2),
            aim_abs_max_mm=round(float(np.abs(x['aim_mm']).max()), 2),
            aim_above_0p1mm=int((np.abs(x['aim_mm']) > 0.1).sum()),
            yaw_error_rms_in_sigma=round(rms(x['yaw_error_in_sigma']), 1)))
    return out


def write_csv(name, rows):
    with open(os.path.join(HERE, name), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def plot(rows, cuts):
    import figstyle as fs
    fig, (a, b) = fs.subplots(1, 2, width='double', height=3.0,
                              gridspec_kw=dict(width_ratios=[1.35, 1]))
    show = [('single_off', 'One marker, odometry only'),
            ('scale_single', 'One marker + strafe scale'),
            ('scale_tags_1.2', '1.2 m map + strafe scale'),
            ('known_err5', '0.6 m map, records ±5 mm off'),
            ('known_map', '0.6 m map, records correct'),
            ('online_map/correct', 'Estimated online, records correct'),
            ('online_map/record_error', 'Estimated online, records ±3 / ±5 mm off'),
            ('online_map/second_pass', 'Estimated online, second pass'),
            ('defaults', 'Default parameters')]
    group = members(rows)
    for i, (g, _) in enumerate(show):
        rs = [rows[k] for k in group[g][1]]
        for dy, key, kw in ((-0.17, 'arrival_max_mm', fs.marker('baseline')),
                            (0.17, 'tip_max_mm', fs.marker('proposed'))):
            a.plot([r[key] for r in rs], i + dy + np.linspace(-0.1, 0.1, len(rs)), **kw)
    a.plot([], [], label='Base on arrival, before compensation', **fs.marker('baseline'))
    a.plot([], [], label='Tool tip, after compensation', **fs.marker('proposed'))
    a.set_yticks(range(len(show)), [f'{t} (n = {len(group[g][1])})' for g, t in show])
    a.invert_yaxis()
    a.set_xscale('log')
    fs.plain_log(a, 'x')
    fs.light_grid(a, 'x')
    a.set_xlabel(fs.label('Max. along-wall error of a run', 'mm'))
    a.legend(loc='lower left', bbox_to_anchor=(-0.75, 1.06), ncols=2)
    fs.panel_label(a, 'a')
    c = np.concatenate([x for x in cuts if len(x)])
    c = c[np.abs(c).max(axis=1) < LIMIT]
    b.plot([-LIMIT, LIMIT], [-LIMIT, LIMIT], **fs.line('reference', lw=0.6))
    b.plot(c[:, 0], c[:, 2], **fs.marker('alt2', ms=2.4, alpha=0.7),
           label='Along-wall residual only')
    b.plot(c[:, 0], c[:, 1], **fs.marker('proposed', ms=2.0, alpha=0.7),
           label='Along-wall and heading residuals')
    b.set_xlim(-LIMIT, LIMIT)
    b.set_ylim(-LIMIT, LIMIT)
    b.set_xlabel(fs.label('Measured tool-tip error in vertical cuts', 'mm'))
    b.set_ylabel(fs.label('Computed tool-tip error', 'mm'))
    b.legend(loc='upper left')
    fs.panel_label(b, 'b')
    fs.save(fig, os.path.join(HERE, 'fig_pooled_accuracy.png'))
    return len(c)


def main():
    rows, errors, cuts = [], [], []
    for exp, d in run_dirs():
        r, e, c = summarise_run(exp, d)
        rows.append(r)
        errors.append(e)
        cuts.append(c)
    write_csv('pooled_accuracy.csv', rows)
    table = [summarise_group(g, text, [rows[i] for i in k], [errors[i] for i in k],
                             [cuts[i] for i in k if len(cuts[i])])
             for g, (text, k) in members(rows).items()]
    write_csv('pooled_accuracy_summary.csv', table)
    check = time_check(rows)
    write_csv('pooled_time_check.csv', check)
    alignment = alignment_table(rows)
    write_csv('pooled_alignment.csv', alignment)
    lag, normal = lag_table(rows, run_dirs())
    write_csv('pooled_estimate_lag.csv', lag)

    print(f'{len(rows)} 次运行；打滑种子：', dict(collections.Counter(r['seed'] for r in rows)))
    print('每次运行最大值的中位数 [最小, 最大]（mm）；竖切段：段数 / 真值最大 / 真值与两个推算之差')
    for t in table:
        s = '  '.join(f'{name} {t[k + "_max_median_mm"]:5.2f} [{t[k + "_max_lowest_mm"]:.2f}, '
                      f'{t[k + "_max_highest_mm"]:.2f}]'
                      for k, name in (('arrival', '到站'), ('tip', '刀尖'), ('estimate', '估计')))
        print(f'{t["group"]:<24}{t["runs"]:>3}  {s}  竖切段 {t["vertical_cuts"]} / '
              f'{t["cut_true_max_mm"]} / {t["cut_rms_vs_tip_mm"]}, {t["cut_rms_vs_estimate_mm"]}')
    c = np.concatenate([x for x in cuts if len(x)])
    print(f'全部不加切割力的运行：{len(c)} 个竖切段，刀尖真值与推算之差的均方根：刀尖沿墙误差 '
          f'{rms(c[:, 0] - c[:, 1]):.2f} mm，沿墙估计误差 {rms(c[:, 0] - c[:, 2]):.2f} mm')
    near = [t for t in table if t['group'] in NEAR]
    print(f'标记间距 0.6 m + 横移比例估计：{sum(t["runs"] for t in near)} 次运行，其中 '
          f'{sum(t["runs_off_20mm"] for t in near)} 次在横移中沿墙估计一度偏离真值 20 mm 以上，'
          f'最长一段横移 {max(t["longest_strafe_s"] for t in near)} s')
    print(f'没有偏离的 {sum(normal.values())} 段横移拟合出的滞后（s：段数）', dict(normal))
    for text, k in (('滞后大于这一范围', True), ('滞后分辨不出', False)):
        x = [r for r in lag[1:] if r['lag_resolved'] == k]
        left = [100.0 * r['rms_at_lag_mm'] / r['rms_without_lag_mm'] for r in x]
        print(f'{text}的 {len(x)} 次：', '，'.join(
            f'{name} {min(r[c] for r in x)}–{max(r[c] for r in x)}' for c, name in (
                ('lag_s', '滞后 s'), ('cycles_off_20mm', '偏离 20 mm 以上的周期'),
                ('max_error_mm', '最大偏离 mm'), ('rms_without_lag_mm', '不平移的残差 mm'),
                ('rms_at_lag_mm', '平移后 mm'))),
              f'（剩余 {min(left):.0f} %–{max(left):.0f} %）')
    for t in check + alignment + lag:
        print(t)
    print(f'图 (b) 画出 {plot(rows, cuts)} / {len(c)} 段')


if __name__ == '__main__':
    main()
