#!/usr/bin/env python3
"""
轮子驱动底盘（plant:=wheels）的复测：无外力漂移、慢速横移、外力阶跃（第 10.6 节）.

  source install/setup.bash && python3 wheel_tests.py     # 约 12 分钟，写 runs/step/wheels2_*.csv
  python3 wheel_tests.py --summary                        # 只汇总 → wheel_tests.csv

当前模型启动 3 次仿真，每次依次执行前两项，第 1 次再执行后四项：
  drift_no_hold  零速度指令、零外力 20 s；
  strafe         横移 0.05 m/s 共 8 s，取后 4 s 的真值速度；
  drift_p, p_fy5, p_mz2, dob_mz2   hold_step_test.py：比例保持无外力；5 N 横向力；2 N·m 偏航力矩；
                 后三项与第一次试验（runs/step/wheels_*.csv）的条件相同。
接触速度此前取 Gazebo 报告的连杆速度，现在由位姿差分得到。两组对照各启动 3 次仿真、只做零指令
20 s，用来区分漂移的两种可能原因：
  link           接触速度仍取连杆速度，其余不变：漂移应当重现，且位姿的变化率与连杆速度不一致；
  link_damping   同上，接触阻尼减半（离散化后离稳定边界更远）：若漂移消失，原因是接触的数值振荡，
                 而不是位姿修正没有体现在连杆速度里。
预测（线性接触段，四轮 45° 辊子，c = 3000 N·s/m）：横向滑移速度 F / 2c = 0.83 mm/s（5 N），偏航
滑移角速度 M / (4c·l²) = 1.13 mrad/s（2 N·m），l = (l_x + l_y) / √2 = 0.384 m。
判据（运行前定下）：零外力漂移 < 1 mm/s；滑移速度与预测相差 < 20 %；慢速横移跟踪 > 90 %。
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'execution_issues'))
RUNS = os.path.join(HERE, 'runs', 'step')
C, ARM = 3000.0, (0.5 * 0.59316 + 0.5 * 0.4938) / math.sqrt(2.0)
STEPS = {'drift_p': ('p', (0, 0, 0)), 'p_fy5': ('p', (0, 5, 0)), 'p_mz2': ('p', (0, 0, 2)),
         'dob_mz2': ('dob', (0, 0, 2))}
STARTS = 3
CONTROLS = {'link': 'velocity_source=link',
            'link_damping': 'velocity_source=link;contact_damping=1500'}


def record(node, spin, duration, twist, path):
    """按仿真时间发布恒定速度指令 duration 秒，记录真值位姿（起点机体系）、连杆速度与里程计."""
    from geometry_msgs.msg import Twist
    from hold_step_test import body
    from nav_msgs.msg import Odometry
    last, rows = {}, []

    def on(key):
        def cb(m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            v = m.twist.twist
            last[key] = (t, (p.x, p.y, 2.0 * math.atan2(q.z, q.w)),
                         (v.linear.x, v.linear.y, v.angular.z))
            if key == 'truth' and 'odom' in last:
                rows.append((t, last['truth'][1], last['odom'][1], last['truth'][2]))
        return cb
    subs = [node.create_subscription(Odometry, topic, on(key), 50)
            for topic, key in (('/ground_truth/odom', 'truth'), ('/wheel/odom', 'odom'))]
    pub, cmd = node.create_publisher(Twist, '/cmd_vel', 10), Twist()
    cmd.linear.x, cmd.linear.y, cmd.angular.z = (float(v) for v in twist)
    w0 = time.time()
    while not rows or rows[-1][0] - rows[0][0] < duration:
        pub.publish(cmd)
        spin()
        if time.time() - w0 > 60.0 + 10.0 * duration:
            raise RuntimeError('没有收到里程计或真值')
    pub.publish(Twist())
    for s in subs:
        node.destroy_subscription(s)
    t0, g0, o0, _ = rows[0]
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'x_m', 'y_m', 'yaw_rad', 'odom_x_m', 'odom_y_m', 'odom_yaw_rad',
                    'vx_m_s', 'vy_m_s', 'wz_rad_s'])
        w.writerows([[f'{x:.6g}' for x in (t - t0, *body(g0, g), *body(o0, o), *v)]
                     for t, g, o, v in rows])


def in_simulation(name, params, tests):
    """启动一次仿真，执行 tests(env, node, spin)，结束全部进程."""
    import rclpy
    import sim_session as ss
    env = ss.env()
    log_path = os.path.join(RUNS, f'{name}_launch.log')
    os.makedirs(RUNS, exist_ok=True)
    with open(log_path, 'w') as log:
        sim = subprocess.Popen(
            ['ros2', 'launch', 'scr_description', 'gazebo.launch.py', 'gui:=false',
             'plant:=wheels', 'cutting_force:=true', 'cutting_force_params:=apply_to=base']
            + ([f'base_params:={params}'] if params else []),
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            rclpy.init()
            node = rclpy.create_node('wheel_tests')

            def spin():
                rclpy.spin_once(node, timeout_sec=0.02)
            t0 = time.time()
            while node.count_publishers('/wheel/odom') == 0:
                spin()
                if time.time() - t0 > 120.0 or sim.poll() is not None:
                    raise RuntimeError(f'仿真没有启动，见 {log_path}')
            time.sleep(10.0)
            tests(env, node, spin)
        finally:
            rclpy.shutdown()
            ss.rv.kill_group(sim, 'launch')
            for pid in ss.rv.leftover(env):
                os.kill(pid, 9)
            subprocess.run('fastdds shm clean', shell=True, env=env, stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL)


def out_path(name):
    return os.path.join(RUNS, f'wheels2_{name}.csv')


def run():
    """已有结果的启动跳过，中断后可以接着跑."""
    def current(env, node, spin):
        record(node, spin, 20.0, (0, 0, 0), out_path(f'drift_no_hold_{k}'))
        record(node, spin, 8.0, (0, 0.05, 0), out_path(f'strafe_{k}'))
        if k > 1:
            return
        time.sleep(2.0)
        for name, (mode, wrench) in STEPS.items():
            subprocess.run([sys.executable, os.path.join(HERE, 'hold_step_test.py'), '--mode',
                            mode, '--wrench', *map(str, wrench), '--out', out_path(name)],
                           env=env, check=True)

    def control(env, node, spin):
        record(node, spin, 20.0, (0, 0, 0), out_path(f'{setting}_{k}'))

    for k in range(1, STARTS + 1):
        if not os.path.exists(out_path(f'strafe_{k}' if k > 1 else list(STEPS)[-1])):
            in_simulation(f'wheels2_{k}', '', current)
        for setting, params in CONTROLS.items():
            if not os.path.exists(out_path(f'{setting}_{k}')):
                in_simulation(f'wheels2_{setting}_{k}', params, control)


def rates(path, t0, t1):
    """[t0, t1] 内真值位姿的平均变化率与连杆速度的平均值 (mm/s, mm/s, mrad/s)."""
    with open(path) as f:
        rows = [r for r in csv.DictReader(f) if t0 <= float(r['t_s']) <= t1]
    a = np.array([[float(r[k]) for k in ('t_s', 'x_m', 'y_m', 'yaw_rad')] for r in rows])
    slope = [1e3 * np.polyfit(a[:, 0], a[:, k], 1)[0] for k in (1, 2, 3)]
    if 'vx_m_s' not in rows[0]:
        return slope, None
    v = np.array([[float(r[k]) for k in ('vx_m_s', 'vy_m_s', 'wz_rad_s')] for r in rows])
    return slope, list(1e3 * v.mean(axis=0))


def summary():
    rows = []

    def add(name, src, window, axis, predicted=None):
        p = os.path.join(RUNS, src + '.csv')
        if os.path.exists(p):
            v, link = rates(p, *window)
            link = ['', '', ''] if link is None else [round(x, 2) for x in link]
            rows.append(dict(test=name, file=src, window_s=f'{window[0]}–{window[1]}',
                             vx_mm_s=round(v[0], 2), vy_mm_s=round(v[1], 2),
                             wz_mrad_s=round(v[2], 2), link_vx_mm_s=link[0],
                             link_vy_mm_s=link[1], link_wz_mrad_s=link[2],
                             predicted='' if predicted is None else round(predicted, 2),
                             ratio='' if not predicted else round(v[axis] / predicted, 2)))
    slip = {'p_fy5': (1, 1e3 * 5.0 / (2 * C)), 'p_mz2': (2, 1e3 * 2.0 / (4 * C * ARM ** 2)),
            'dob_mz2': (2, 1e3 * 2.0 / (4 * C * ARM ** 2))}
    for k in range(1, STARTS + 1):
        add(f'零外力、不保持，第 {k} 次', f'wheels2_drift_no_hold_{k}', (2.0, 20.0), 1)
    for k in range(1, STARTS + 1):
        add(f'横移 0.05 m/s，第 {k} 次', f'wheels2_strafe_{k}', (4.0, 8.0), 1, 50.0)
    add('零外力、比例保持', 'wheels2_drift_p', (0.0, 6.0), 1)
    for tag, pre in (('第一次试验', 'wheels_'), ('复测', 'wheels2_')):
        for k, (axis, p) in slip.items():
            add(f'{tag}：{k} 加力前', pre + k, (-2.0, 0.0), axis)
            add(f'{tag}：{k} 加力期间', pre + k, (1.0, 6.0), axis, p)
    for setting, text in (('link', '接触速度取连杆速度'), ('link_damping', '同上，接触阻尼减半')):
        for k in range(1, STARTS + 1):
            add(f'对照：{text}，第 {k} 次', f'wheels2_{setting}_{k}', (2.0, 20.0), 1)
    with open(os.path.join(HERE, 'wheel_tests.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print('  '.join(f'{k}={v}' for k, v in r.items()))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--summary', action='store_true')
    if not ap.parse_args().summary:
        run()
    summary()
