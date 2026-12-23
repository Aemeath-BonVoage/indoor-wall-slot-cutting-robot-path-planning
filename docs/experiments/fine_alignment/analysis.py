#!/usr/bin/env python3
"""
精对位控制律的离线分析（不需要 ROS / Gazebo）.

1. 线性区离散闭环极点随增益 k 的变化（含一拍计算延迟与底盘速度环一阶滞后，精确离散化）；
2. 蒙特卡洛闭环仿真：第一版（指数平滑 + 比例 / 最小速度 / 死区 + 1 cm / 1° 停止判据）
   与本版（EKF + 平方根整形饱和律 + “容差内且静止”收敛判据），本版在标记间歇遮挡下，
   本版在 100 ms 控制周期下（Gazebo 各次运行的实际周期），以及交换到位保持时间的两种情形
   （50 ms 保持 1.0 s、100 ms 保持 0.5 s），用来区分控制周期与保持时间的影响；
3. 单次试验的时间响应；
4. 里程计带编码器误差时的到位偏差（sim_encoder.csv）：理想里程计、默认的编码器误差，以及两种
   改法（加大平移引起的转角过程噪声；转角增量改用理想陀螺），说明沿墙与朝向为什么一起偏。

被控对象与 Gazebo 中一致的部分：全向底盘、速度环一阶滞后 τ = 1/20 s（scr_planar_move 的
k_lin = 20）、激光 10 Hz、相机 30 Hz、测量延迟 50 ms；噪声水平取 Gazebo 实测量级。
控制器、估计器、收敛判据直接调用 scr_arm_controller 中的同一份代码。

  python3 docs/experiments/fine_alignment/analysis.py [--trials 200] [--jobs 3] [--out <输出目录>]
      [--only poles|simulation|response|encoder]

图使用 docs/figstyle 的样式（PDF + PNG）。
"""
import argparse
import csv
import math
import multiprocessing as mp
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'src', 'scr_arm_controller'))
sys.path.insert(0, os.path.join(HERE, '..', '..'))

from scr_arm_controller.docking_control import ConvergenceMonitor, WallAlignController  # noqa
from scr_arm_controller.visual_servo import pbvs_command  # noqa: E402
from scr_arm_controller.wall_ekf import WallEKF  # noqa: E402

D = 0.70                 # 目标离墙距离
TAU = 0.05               # 底盘速度环时间常数（s）
DT_SIM = 0.002           # 物理积分步长
LATENCY = 0.05           # 测量延迟（s）
SIG_LIDAR = (1.3e-3, math.radians(0.26))     # 单帧激光墙面拟合：距离 / 角度
SIG_TAG = (3e-3, 0.3e-3)                      # 标记中心：深度 / 横向（base_link）
TIP_AHEAD = 0.69                         # 瞄准点在 base_link 前方的距离
SIG_BLOB_LAT = 0.4e-3                         # 第一版色块沿墙位置


# ---------------------------------------------------------------------------
# 1. 线性区离散闭环极点
# ---------------------------------------------------------------------------
def closed_loop_poles(kT, T=0.05, tau=TAU):
    """
    单轴线性模型的闭环极点.

    积分器加一阶滞后 τ 的速度环，指令 c[k] = −k·e[k] 晚一拍生效，按零阶保持精确离散化：
    v[k+1] = a·v[k] + (1 − a)·c[k−1]，e[k+1] = e[k] + g·v[k] + (T − g)·c[k−1]，
    a = exp(−T/τ)，g = τ(1 − a)。状态 (e, v, c_prev)。
    """
    a = math.exp(-T / tau)
    g = tau * (1.0 - a)
    A = np.array([[1.0, g, T - g],
                  [0.0, a, 1.0 - a],
                  [-kT / T, 0.0, 0.0]])
    return np.linalg.eigvals(A)


# ---------------------------------------------------------------------------
# 2. 闭环仿真
# ---------------------------------------------------------------------------
class Plant:
    """墙面系中的全向底盘：状态 (d, u, ψ)，base_link 速度带一阶滞后."""

    def __init__(self, d, u, psi):
        self.x = np.array([d, u, psi], dtype=float)
        self.v = np.zeros(3)
        self.t = 0.0
        self.odom = np.zeros(3)          # 里程计（任意固定系中的 x, y, yaw）
        self.hist = []                   # (t, 真值状态, 里程计)

    def odometry_twist(self, v):
        """里程计看到的机体速度."""
        return v

    def step(self, cmd, dt):
        n = int(round(dt / DT_SIM))
        for _ in range(n):
            self.v += (np.asarray(cmd) - self.v) * (DT_SIM / TAU)
            vx, vy, w = self.v
            d, u, psi = self.x
            c, s = math.cos(psi), math.sin(psi)
            self.x += DT_SIM * np.array([-(vx * c - vy * s), -(vx * s + vy * c), w])
            ox, oy, ow = self.odometry_twist(self.v)
            co, so = math.cos(self.odom[2]), math.sin(self.odom[2])
            self.odom += DT_SIM * np.array([ox * co - oy * so, ox * so + oy * co, ow])
            self.t += DT_SIM
            self.hist.append((self.t, self.x.copy(), self.odom.copy()))

    def at(self, t):
        if not self.hist:
            return self.t, self.x.copy(), self.odom.copy()
        i = max(0, min(len(self.hist) - 1, int(round(t / DT_SIM)) - 1))
        return self.hist[i]


def rel(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    ex, ey = b[0] - a[0], b[1] - a[1]
    dyaw = b[2] - a[2]
    return c * ex + s * ey, -s * ex + c * ey, math.atan2(math.sin(dyaw), math.cos(dyaw))


def meas_lidar(x, rng):
    return x[0] + rng.normal(0, SIG_LIDAR[0]), -x[2] + rng.normal(0, SIG_LIDAR[1])


def meas_tag(x, rng):
    d, u, psi = x
    c, s = math.cos(psi), math.sin(psi)
    p = np.array([d * c + u * s, -d * s + u * c])
    return p + np.array([rng.normal(0, SIG_TAG[0]), rng.normal(0, SIG_TAG[1])])


def run_v1(start, rng, T=0.1, t_max=50.0):
    """第一版：10 Hz，测量取最新一帧（无延迟补偿）+ EMA 0.5，pbvs_command，1 cm / 1° × 5."""
    pl = Plant(*start)
    filt, conv, trace = None, 0, []
    while pl.t < t_max:
        _, xm, _ = pl.at(pl.t - LATENCY)
        d_m, phi_m = meas_lidar(xm, rng)
        lat = xm[1] + rng.normal(0, SIG_BLOB_LAT)
        raw = np.array([phi_m, d_m - D, lat])
        filt = raw if filt is None else 0.5 * filt + 0.5 * raw
        yaw, normal, lateral = filt
        if math.hypot(normal, lateral) < 0.01 and abs(yaw) < math.radians(1.0):
            conv += 1
            if conv >= 5:
                break
        else:
            conv = 0
        n = np.array([math.cos(yaw), math.sin(yaw)])
        err = {'yaw': yaw, 'normal': normal, 'lateral': lateral, 'n': n,
               't': np.array([-n[1], n[0]])}
        cmd = pbvs_command(err, pos_deadband=0.005, ang_deadband=math.radians(0.5))
        trace.append((pl.t, *pl.x, *cmd))
        pl.step(cmd, T)
    pl.step((0.0, 0.0, 0.0), 0.5)       # 停车后滑行
    return pl, trace


def run_v2(start, rng, T=0.05, t_max=50.0, occlusion=None, settle=10, plant=None, ekf=None):
    """本版：EKF（里程计预测 + 延迟补偿）+ 平方根整形饱和律 + 收敛判据（连续 settle 个周期）."""
    pl, ekf = plant or Plant(*start), ekf or WallEKF()
    ctrl = WallAlignController(dt=T)
    mon = ConvergenceMonitor(n_required=settle)
    last_odom, next_lidar, next_cam, trace = None, 0.0, 0.0, []
    u_known, rejected = False, 0
    while pl.t < t_max:
        _, _, odom_now = pl.at(pl.t)
        if ekf.initialized and last_odom is not None:
            ekf.predict(*rel(last_odom, odom_now))
        last_odom = odom_now.copy()
        # 本周期内到达的测量（按采集时间戳经里程计变换到当前时刻）
        while next_lidar <= pl.t - LATENCY:
            _, xm, om = pl.at(next_lidar)
            d_m, phi_m = meas_lidar(xm, rng)
            dx, dy, dyaw = rel(odom_now, om)
            n = np.array([math.cos(phi_m + dyaw), math.sin(phi_m + dyaw)])
            dist = d_m + n @ np.array([dx, dy])
            phi = math.atan2(n[1], n[0])
            if not ekf.initialized:
                ekf.reset(*WallEKF.init_from((dist, phi))[:3])
            else:
                ekf.update_wall(dist, phi, np.diag(np.square(SIG_LIDAR)))
            next_lidar += 0.1
        while next_cam <= pl.t - LATENCY:
            occluded = occlusion is not None and occlusion(next_cam)
            if ekf.initialized and not occluded:
                _, xm, om = pl.at(next_cam)
                p = meas_tag(xm, rng)
                dx, dy, dyaw = rel(odom_now, om)
                c, s = math.cos(dyaw), math.sin(dyaw)
                Rm = np.array([[c, -s], [s, c]])
                p = Rm @ p + np.array([dx, dy])
                if not u_known:
                    ekf.x[1] = WallEKF.init_from((ekf.x[0], -ekf.x[2]), p)[1]
                    ekf.P[1, :] = ekf.P[:, 1] = 0.0
                    ekf.P[1, 1] = 1e-4
                    u_known = True
                ok, _ = ekf.update_tag(p, Rm @ np.diag(np.square(SIG_TAG)) @ Rm.T)
                rejected = 0 if ok else rejected + 1
                if rejected >= 15:      # 与 wall_estimator_ros.py 相同：持续不一致时由标记重新初始化
                    u_known, rejected = False, 0
            next_cam += 1.0 / 30
        cmd = (0.0, 0.0, 0.0)
        if ekf.initialized and u_known:
            errs = ctrl.errors(ekf.x, (D, 0.0, 0.0))
            if mon.update(errs, pl.v, ekf.sigma()):
                break
            cmd = ctrl.command(ekf.x, (D, 0.0, 0.0))
        trace.append((pl.t, *pl.x, *cmd))
        pl.step(cmd, T)
    pl.step((0.0, 0.0, 0.0), 0.5)
    return pl, trace


def final_errors(pl):
    d, u, psi = pl.x
    return (d - D) * 1000, u * 1000, math.degrees(psi), pl.t


def starts(n, seed=42):
    rng = np.random.default_rng(seed)
    return [(D + rng.uniform(0.3, 0.8), rng.uniform(-0.3, 0.3), math.radians(rng.uniform(-10, 10)))
            for _ in range(n)]


def summarize(rows):
    a = np.array(rows)
    pos = np.hypot(a[:, 0], a[:, 1])
    return {'pos_mean_mm': pos.mean(), 'pos_std_mm': pos.std(),
            'pos_p95_mm': np.percentile(pos, 95), 'pos_max_mm': pos.max(),
            'lat_abs_mean_mm': np.abs(a[:, 1]).mean(), 'norm_abs_mean_mm': np.abs(a[:, 0]).mean(),
            'yaw_abs_mean_deg': np.abs(a[:, 2]).mean(), 'time_mean_s': a[:, 3].mean()}


class EncoderPlant(Plant):
    """
    里程计由带误差的轮速积分得到的底盘（参数与 scr_robot_gazebo.urdf 的默认值相同）.

    四个轮各有固定的比例误差与一阶相关的打滑（encoder_error_model.hpp），横向与转动另有 3 %、2 %
    的滚子打滑。gyro 为真时里程计的转角改用真实转角（理想陀螺）。
    """

    SCALE, SLIP, SLIP_TAU = np.array([0.004, -0.003, 0.005, -0.006]), 0.02, 0.5
    ROLLER = np.array([1.0, 1.03, 1.02])
    LEVER = 0.29658 + 0.2469            # 半轴距 + 半轮距（m）
    J = np.array([[1.0, -1.0, -LEVER], [1.0, 1.0, LEVER], [1.0, 1.0, -LEVER], [1.0, -1.0, LEVER]])
    EVERY = 5                           # 每 10 ms 推进一次打滑过程

    def __init__(self, *start, seed=0, gyro=False):
        super().__init__(*start)
        self.rng, self.gyro = np.random.default_rng(seed), gyro
        self.slip = self.rng.normal(0.0, self.SLIP, 4)
        self.count, self.fwd = 0, np.linalg.pinv(self.J)
        self._refresh()

    def _refresh(self):
        self.M = self.fwd @ np.diag(1.0 + self.SCALE + self.slip) @ self.J @ np.diag(self.ROLLER)

    def odometry_twist(self, v):
        self.count += 1
        if self.count % self.EVERY == 0:
            a = math.exp(-self.EVERY * DT_SIM / self.SLIP_TAU)
            self.slip = a * self.slip + math.sqrt(1.0 - a * a) * self.rng.normal(0, self.SLIP, 4)
            self._refresh()
        m = self.M @ v
        if self.gyro:
            m[2] = v[2]
        return m


ENCODER_CASES = {           # 名称 → (编码器误差, 理想陀螺, alpha_cross)
    'ideal_odometry': (False, False, 0.002),
    'encoder_errors': (True, False, 0.002),
    'encoder_errors_cross_noise_x10': (True, False, 0.02),
    'encoder_errors_gyro': (True, True, 0.002),
}


def _encoder_case(args):
    name, i, start = args
    enc, gyro, cross = ENCODER_CASES[name]
    pl = EncoderPlant(*start, seed=1000 + i, gyro=gyro) if enc else Plant(*start)
    ekf = WallEKF(alpha_cross=cross)
    run_v2(start, np.random.default_rng(7 + i), T=0.1, plant=pl, ekf=ekf)
    d, u, psi, _ = final_errors(pl)
    err = math.degrees(ekf.x[2]) - psi
    return name, d, u, psi, err, math.degrees(ekf.sigma()[2])


def encoder_study(pool, n, out):
    """到位偏差、朝向估计误差及其与滤波器标准差之比 → sim_encoder.csv."""
    res = pool.map(_encoder_case, [(name, i, s) for name in ENCODER_CASES
                                   for i, s in enumerate(starts(n))], chunksize=4)
    rows = []
    for name in ENCODER_CASES:
        a = np.array([x[1:] for x in res if x[0] == name])
        pos = np.hypot(a[:, 0], a[:, 1])
        aim = a[:, 1] - 1e3 * TIP_AHEAD * np.radians(a[:, 2])   # 刀尖前方瞄准点的沿墙误差
        rows.append(dict(
            case=name, n=len(a), pos_mean_mm=round(pos.mean(), 2), pos_std_mm=round(pos.std(), 2),
            pos_max_mm=round(pos.max(), 2), along_mean_mm=round(a[:, 1].mean(), 2),
            normal_mean_mm=round(a[:, 0].mean(), 2), heading_mean_deg=round(a[:, 2].mean(), 3),
            along_heading_correlation=round(np.corrcoef(a[:, 1], a[:, 2])[0, 1], 2),
            aim_point_max_mm=round(np.abs(aim).max(), 2),
            heading_estimate_error_std_deg=round(a[:, 3].std(), 3),
            heading_estimate_error_over_sigma_rms=round(
                float(np.sqrt(np.mean((a[:, 3] / a[:, 4]) ** 2))), 2)))
        print(rows[-1])
    write_csv(out, 'sim_encoder.csv', rows)


def write_csv(out, name, rows):
    with open(os.path.join(out, name), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def poles(out):
    """线性区闭环极点：fig_poles 与 sim_poles.csv."""
    import figstyle as fs
    ks = np.linspace(0.05, 18.0, 360)
    fig, ax = fs.subplots(1, 2, width='double', height=2.4,
                          gridspec_kw=dict(width_ratios=[1.6, 1]))
    for T, ls in ((0.05, '--'), (0.1, '-')):
        r = [max(abs(closed_loop_poles(k * T, T))) for k in ks]
        ax[0].plot(ks, r, color=fs.BLACK, lw=1.0, ls=ls, label=f'T = {1e3 * T:.0f} ms')
        limit = np.interp(1.0, r[np.argmin(r):], ks[np.argmin(r):])
        ax[0].plot(limit, 1.0, marker='|', ms=7, color=fs.BLACK)
        ax[0].text(limit - 0.2, 1.015, f'{limit:.1f} /s', ha='right', va='bottom', fontsize=7)
    ax[0].legend(loc='lower right')
    ax[0].axhline(1.0, **fs.line('reference', lw=0.6))
    for T, k, role, text, xy in (
            (0.05, 2.0, 'proposed', '', None),
            (0.1, 2.0, 'proposed', 'Second version, k = 2 /s', (4.3, 0.70)),
            (0.1, 0.8, 'baseline', 'First version, k = 0.8 /s', (2.3, 0.955))):
        z = max(abs(closed_loop_poles(k * T, T)))
        ax[0].plot(k, z, **fs.marker(role, ms=4))
        if text:
            ax[0].annotate(text, (k, z), xytext=xy, fontsize=7, color=fs.color(role), va='center',
                           arrowprops=dict(arrowstyle='-', lw=0.5, color=fs.color(role), shrinkA=1,
                                           shrinkB=2, relpos=(0, 0.5)))
    ax[0].set_xlabel(fs.label('Gain k', '1/s'))
    ax[0].set_ylabel('Largest closed-loop pole magnitude |z|')
    ax[0].set_xlim(0, 18)
    ax[0].set_ylim(0.6, 1.12)
    th = np.linspace(0, 2 * np.pi, 200)
    ax[1].plot(np.cos(th), np.sin(th), color=fs.GREY, lw=0.6)
    for k, role in ((2, 'proposed'), (4, 'alt'), (6, 'alt2'), (10, 'alt3')):
        z = closed_loop_poles(0.1 * k, 0.1)
        ax[1].plot(z.real, z.imag, ls='none', marker=fs.MARKER[role], ms=4, mfc='none',
                   mec=fs.color(role), mew=0.9, label=f'k = {k} /s')
    ax[1].set_aspect('equal', adjustable='datalim')
    ax[1].set_xlim(-1.15, 1.15)
    ax[1].set_ylim(-1.15, 1.15)
    ax[1].set_xlabel('Re z')
    ax[1].set_ylabel('Im z')
    ax[1].legend(loc='center left', bbox_to_anchor=(1.0, 0.5))
    fs.panel_labels(ax, ['Largest pole vs. gain', 'Closed-loop poles, T = 100 ms'])
    fs.save(fig, os.path.join(out, 'fig_poles.png'))
    write_csv(out, 'sim_poles.csv', [
        dict(T_ms=round(1e3 * T), k_per_s=k, kT=round(k * T, 3),
             poles=' '.join(f'{z:.3f}' for z in sorted(closed_loop_poles(k * T, T),
                                                       key=lambda z: -z.real)),
             max_abs=round(max(abs(closed_loop_poles(k * T, T))), 4))
        for T in (0.05, 0.07, 0.1, 0.12, 0.23) for k in (0.8, 1.0, 2.0, 4.0, 6.0, 8.0, 10.0)])


def occluded(t):
    """每 3 s 遮挡 1.5 s."""
    return (t % 3.0) >= 1.5


SIM_CASES = {
    'v1': (run_v1, {}), 'v2': (run_v2, {}), 'v2_occlusion': (run_v2, dict(occlusion=occluded)),
    'v2_100ms': (run_v2, dict(T=0.1)), 'v2_hold_1.0s': (run_v2, dict(settle=20)),
    'v2_100ms_hold_0.5s': (run_v2, dict(T=0.1, settle=5)),
}


def _sim_case(args):
    name, i, start = args
    fn, kw = SIM_CASES[name]
    return name, final_errors(fn(start, np.random.default_rng(7 + i), **kw)[0])


def simulation(pool, n, out):
    """配对的蒙特卡洛 → sim_summary.csv."""
    res = pool.map(_sim_case, [(name, i, s) for name in SIM_CASES
                               for i, s in enumerate(starts(n))], chunksize=8)
    rows = []
    for name in SIM_CASES:
        v = [e for k, e in res if k == name]
        rows.append(dict(case=name, n=len(v),
                         **{k: round(float(x), 3) for k, x in summarize(v).items()}))
        print(rows[-1])
    write_csv(out, 'sim_summary.csv', rows)


def response(out):
    """同一起点、同一噪声种子的单次时间响应 → fig_sim_response."""
    import figstyle as fs
    s = starts(1)[0]
    fig, ax = fs.subplots(1, 3, width='double', height=2.2)
    for run, role, lab in ((run_v1, 'baseline', 'v1 (stops inside the 1 cm tolerance)'),
                           (run_v2, 'proposed', 'v2')):
        a = np.array(run(s, np.random.default_rng(1))[1])
        kw = fs.line(role, label=lab)
        for x, v in zip(ax, (np.abs(a[:, 1] - D), np.abs(a[:, 2]), np.hypot(a[:, 4], a[:, 5]))):
            # 低于纵轴下限 0.05 的点不画（对数轴，避免路径延伸到坐标区外）
            x.plot(a[:, 0], np.where(v >= 5e-5, 1e3 * v, np.nan), **kw)
    ax[0].set_ylabel(fs.label('Distance error |d − d*|', 'mm'))
    ax[1].set_ylabel(fs.label('Along-wall error |u|', 'mm'))
    ax[2].set_ylabel(fs.label('Translational speed command', 'mm/s'))
    for a in ax:
        a.set_xlabel(fs.label('Time', 's'))
        a.set_yscale('log')
        fs.plain_log(a)
        a.set_ylim(bottom=0.05)
    fs.panel_labels(ax)
    h, lab = ax[0].get_legend_handles_labels()
    fig.legend(h, lab, loc='upper center', ncol=2, bbox_to_anchor=(0.5, 1.0))
    fs.fixed_layout(fig, left=0.42, right=0.06, bottom=0.42, top=0.36, wspace=0.62)
    fs.save(fig, os.path.join(out, 'fig_sim_response.png'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', default='', help='poles | simulation | response | encoder')
    ap.add_argument('--trials', type=int, default=200)
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--out', default=HERE)
    args = ap.parse_args()
    if args.only in ('', 'poles'):
        poles(args.out)
    if args.only in ('', 'response'):
        response(args.out)
    with mp.Pool(args.jobs) as pool:
        if args.only in ('', 'simulation'):
            simulation(pool, args.trials, args.out)
        if args.only in ('', 'encoder'):
            encoder_study(pool, args.trials, args.out)


if __name__ == '__main__':
    main()
