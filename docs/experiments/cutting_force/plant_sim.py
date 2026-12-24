#!/usr/bin/env python3
"""
切割力作用下定点保持的离线仿真模型（不需要 ROS / Gazebo）.

两种被控对象，均按 scr_base_control 中仿真硬件接口的实现建模：

- ForcePlant（plant = force，Gazebo 默认）：指令速度与实际速度之差乘以 M·k_lin 作为驱动力
  （限幅 M·a_max、I_z·α_max），外力直接作用在底盘上；编码器读数由底盘真实运动加误差模型
  得到，因此里程计看得到外力引起的位移。
- ContactPlant（plant = wheels）：轮子跟随指令转速，底盘只受轮地接触力——每个轮在辊子
  轴线方向的滑移速度 e 产生 F = −sat(c·e, μN)。外力使底盘相对轮子滑移，编码器读的是
  轮子转速，看不到这部分位移；只有墙面相对的测量（激光、定位标记）能看到。

切削力有两种给法：

- cf.CuttingProcess：力是时间的给定函数（第 6 节的离线仿真）；
- CoupledCut：力由刀片相对墙面的实际速度算出，与 Gazebo 插件 scr_cutting_force.cpp 相同，
  底盘的运动因此反过来改变切削力（第 12 节）。simulate_wall 用它按规划文件重放整面墙：
  机械臂轨迹、切削状态时间表、前馈与控制律都调用 scr_arm_controller 中运行时的代码；
  linear_plant / HoldLoop 是同一回路在给定进给与切深处的线性化，NumericLoop 用数值差分核对它。

坐标：保持点为原点，x 指向墙面，y 向左，ψ 逆时针为正；墙面在 x = D 处。
"""
import math
import os
import random
import sys
from collections import namedtuple
from dataclasses import replace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'src', 'scr_arm_controller'))

from scr_arm_controller import arm_trajectory as at  # noqa: E402
from scr_arm_controller import cut_schedule as cs  # noqa: E402
from scr_arm_controller import cutting_force as cf  # noqa: E402
from scr_arm_controller import disturbance_observer as do  # noqa: E402
from scr_arm_controller import slot_execution as se  # noqa: E402
from scr_arm_controller.wall_ekf import WallEKF  # noqa: E402

T = 0.02                 # 定点保持的控制周期（50 Hz）
K_IN = 20.0              # 底盘速度环增益 k_lin = k_ang（1/s）
KP = (5.0, 5.0, 6.0)     # 现有定点保持的比例增益
PF = cf.Platform()
M, IZ = PF.mass, PF.inertia_z
WHEEL_R = PF.wheel_radius
WHEEL_K = PF.half_length + PF.half_width
# 限幅：现有默认值，以及切割验证用的放宽值（偏航力矩上限取 μ = 0.6 时麦克纳姆轮可传递的
# 0.707·μ·M·g·(l_x + l_y) ≈ 69 N·m，折合 α_max ≈ 75 rad/s²）
LIMITS = {
    'default': dict(hold=(0.1, 0.1, 0.5), a_max=5.0, alpha_max=10.0),
    'raised': dict(hold=(0.25, 0.25, 4.0), a_max=5.0, alpha_max=75.0),
}
SIG_LIDAR = (1.3e-3, math.radians(0.26))     # 单帧激光墙面拟合：距离 / 朝向（10 Hz）
SIG_TAG = 0.3e-3                              # 定位标记的沿墙位置（30 Hz）
GYRO_NOISE, GYRO_BIAS = 0.001, 5e-5           # 模拟陀螺：白噪声（rad/s，100 Hz）与零偏（rad/s）


def clamp(x, lim):
    return max(-lim, min(lim, x))


# 机械臂沿墙轴（joint2）以外侧的连杆（link2–link4）：经关节位置 PID 挂在底盘上，不是刚性
# 连接。质量与到底盘中心的距离取自 URDF（三个连杆的质量和，以及对竖直轴的回转半径），
# 关节 PID 增益取自 scr_description/config/arm_controllers.yaml
ARM_MASS = 1.90             # kg
ARM_RADIUS = 0.414          # m，sqrt(Σ m_i·x_i² / Σ m_i)
ARM_PID = (5000.0, 5000.0, 200.0)   # joint2：N/m、N/(m·s)、N·s/m
# 沿 joint2 平动的质点应放在三个连杆的质心处：由 URDF 按切割位姿（joint3 ≈ +6 mm）算得
# Σ m_i·x_i / Σ m_i = 0.462 m。上面的 0.414 m 是第一版的取值，第 6、10 节的结果用它得到，
# 保留作默认值；第 12 节的重放与线性化取 0.462 m
ARM_COM_RADIUS = 0.462
# 仿真底盘的驱动力由 Link::AddForce 加在 base_link 连杆的质心上，它在 base_link 原点后方
# 27 mm（URDF），横向驱动力因此对原点产生力矩；去掉 joint2 以外连杆后其余部分的质心在原点
# 后方 15 mm（URDF 各连杆质量加权）。第 6、10 节的模型把两者都取为 0；5 N 横向力的阶跃试验
# 中底盘转过的 0.07° 就是前者造成的（README 第 12.2 节）
DRIVE_X = -0.027
BODY_COM_X = -0.015

# 切割力插件的参数（scr_cutting_force.cpp 的默认值与整墙试验的取值）
VELOCITY_TAU = 0.25         # s，进给与下刀速度的一阶低通
MIN_FEED = 0.0005           # m/s，低于该速度视为未进给
MAX_FORCE = 300.0           # N
TIP_OFFSET = 0.2044         # m，刀具连杆原点到刀尖：0.1594 + 空切间隙 0.010 + 槽深 0.035
DRY_GAP = 0.010             # m
# 底盘对测得速度的一阶低通（ScrMecanumBaseSystem 的 vel_tau_，代码中的常数）：速度环与编码器
# 共用，所以里程计给出的位姿比真实位姿晚约 5 ms
BASE_FILTER = 0.005         # s
# 里程计采样到指令生效的延迟。定点保持在里程计回调中计算并立即发布，底盘控制器以 1 kHz
# 读取指令并积分里程计，所以延迟只有消息传输的几毫秒，不是一个 20 ms 的控制周期。3 ms 由
# 外力阶跃试验辨识（incut.py 的 timing 一步），没有用到切割试验的数据
DEAD_TIME = 0.003


class ForcePlant:
    """
    力控底盘（与 ScrMecanumBaseSystem 的 plant = force 相同）与编码器误差模型.

    里程计默认按 20 ms 采样累加（odom_period = T）：相对连续积分，它使反馈中的位姿超前半个
    周期。Gazebo 中的阶跃试验表明“一拍延迟 + 连续积分”的第一版模型把各控制律的峰值高估
    3–20 %（见 README 第 10 节）。后来查明原因不在积分方式，而在延迟：实际延迟只有几毫秒，
    超前的半个周期抵消了多算的延迟的一大半（README 第 12.2 节，改正后的取值见 gazebo_plant）。

    arm_compliance = True（默认）时，机械臂外侧连杆作为一个质点经 joint2 的位置 PID 沿横向
    挂在底盘前方 ARM_RADIUS 处：底盘偏航加速时它滞后，高频下底盘的等效转动惯量小于整机的
    I_z。这一项在不饱和的试验中只改变峰值不到 1 %，在指令长时间饱和的试验中约 6 %。
    """

    def __init__(self, a_max=5.0, alpha_max=10.0, k_lin=K_IN, k_ang=K_IN, seed=1,
                 odom_error=True, arm_compliance=True, odom_period=T, arm_radius=ARM_RADIUS,
                 drive_x=0.0, com_x=0.0):
        # 里程计的积分方式：odom_period = T 按 20 ms 采样累加（后向矩形），0 按仿真步长连续
        # 积分。底盘控制器实际以 1 kHz 积分，正确的组合是 odom_period = 0 加 DEAD_TIME；
        # “一拍测量延迟 + 按 T 累加”是第 6、10 节使用的近似，两者的净延迟是 3 ms 与 10 ms
        self.odom_period, self._since_odom = odom_period, 0.0
        self.arm = arm_compliance
        self.arm_radius = arm_radius
        # 驱动力作用点与（去掉机械臂外侧连杆后的）质心在底盘前后方向上的位置
        self.drive_x, self.com_x = drive_x, com_x
        self.arm_pos, self.arm_vel, self.arm_int = 0.0, 0.0, 0.0   # joint2 的横向偏差（米）
        self.k_lin, self.k_ang = k_lin, k_ang
        self.f_max, self.t_max = M * a_max, IZ * alpha_max
        self.pose = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]          # 世界系速度
        self.fvel = [0.0, 0.0, 0.0]         # 位姿差分低通（5 ms）后的速度：速度环与编码器共用
        self.odom = [0.0, 0.0, 0.0]
        self.rng = random.Random(seed)
        e = odom_error
        self.scale = (0.004, -0.003, 0.005, -0.006) if e else (0.0,) * 4
        self.slip_sigma = 0.02 if e else 0.0
        self.slip_tau = 0.5
        self.lateral_slip = 0.03 if e else 0.0
        self.yaw_slip = 0.02 if e else 0.0
        self.slip = [0.0] * 4
        self.drive = (0.0, 0.0, 0.0)        # 最近一步的驱动力 / 力矩（机体系近似）

    def step(self, cmd, wrench, dt):
        """推进 dt；cmd 为 (v_x, v_y, ω) 指令（机体系），wrench 为外力 (F_x, F_y, M_z)（机体系）."""
        x, y, psi = self.pose
        c, s = math.cos(psi), math.sin(psi)
        a = dt / (BASE_FILTER + dt)
        for i in range(3):
            self.fvel[i] += a * (self.vel[i] - self.fvel[i])
        fx = M * self.k_lin * (cmd[0] * c - cmd[1] * s - self.fvel[0])
        fy = M * self.k_lin * (cmd[0] * s + cmd[1] * c - self.fvel[1])
        norm = math.hypot(fx, fy)
        if norm > self.f_max:
            fx, fy = fx * self.f_max / norm, fy * self.f_max / norm
        tz = clamp(IZ * self.k_ang * (cmd[2] - self.fvel[2]), self.t_max)
        self.drive = (fx, fy, tz)
        if self.arm:
            self._step_with_arm(fx, fy, tz, wrench, c, s, dt)
        else:
            self.vel[0] += dt * (fx + wrench[0] * c - wrench[1] * s) / M
            self.vel[1] += dt * (fy + wrench[0] * s + wrench[1] * c) / M
            self.vel[2] += dt * (tz + wrench[2]) / IZ
        for i in range(3):
            self.pose[i] += dt * self.vel[i]
        if self.odom_period <= 0.0:
            self._encoders(c, s, dt)
            return
        self._since_odom += dt
        if self._since_odom >= self.odom_period - 1e-9:
            c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
            self._encoders(c, s, self._since_odom)
            self._since_odom = 0.0

    def _step_with_arm(self, fx, fy, tz, wrench, c, s, dt):
        """底盘（去掉机械臂外侧连杆）+ 横向弹性连接的质点；小角度下横向与偏航耦合."""
        kp, ki, kd = ARM_PID
        fj = -(kp * self.arm_pos + ki * self.arm_int + kd * self.arm_vel)   # 关节对质点的力
        r_a = self.arm_radius
        m_b, i_b = M - ARM_MASS, IZ - ARM_MASS * r_a ** 2
        # 机体系下的合力：x 方向质点与底盘刚性连接
        bx = c * fx + s * fy + wrench[0]
        drive_y = -s * fx + c * fy
        by = drive_y + wrench[1] - fj
        mz = tz + self.drive_x * drive_y + wrench[2] - r_a * fj
        ax, ay, alpha = bx / M, by / m_b, mz / i_b
        if self.com_x:
            # 质心不在原点时横向与偏航经惯性耦合
            mx = m_b * self.com_x
            den = m_b * i_b - mx * mx
            ay, alpha = (i_b * by - mx * mz) / den, (m_b * mz - mx * by) / den
        # 质点的横向加速度 = 底盘横向 + 偏航引起的切向 + 关节相对运动
        self.arm_vel += dt * (fj / ARM_MASS - ay - r_a * alpha)
        self.arm_pos += dt * self.arm_vel
        self.arm_int += dt * self.arm_pos
        self.vel[0] += dt * (c * ax - s * ay)
        self.vel[1] += dt * (s * ax + c * ay)
        self.vel[2] += dt * alpha

    def _encoders(self, c, s, dt):
        vx = c * self.fvel[0] + s * self.fvel[1]
        vy = (1.0 + self.lateral_slip) * (-s * self.fvel[0] + c * self.fvel[1])
        wz = (1.0 + self.yaw_slip) * self.fvel[2]
        w = [vx - vy - WHEEL_K * wz, vx + vy + WHEEL_K * wz,
             vx + vy - WHEEL_K * wz, vx - vy + WHEEL_K * wz]
        if self.slip_sigma > 0.0:
            a = math.exp(-dt / self.slip_tau)
            b = self.slip_sigma * math.sqrt(1.0 - a * a)
            for i in range(4):
                self.slip[i] = a * self.slip[i] + b * self.rng.gauss(0.0, 1.0)
        w = [wi * (1.0 + sc + sl) for wi, sc, sl in zip(w, self.scale, self.slip)]
        integrate_odom(self.odom, w, dt)


def gazebo_plant(**kw):
    """
    第 12 节使用的力控底盘：延迟之外的各项按仿真的实现取值.

    里程计连续积分（控制器以 1 kHz 运行）、机械臂质点放在质心处、驱动力作用在 base_link 连杆
    的质心上。与 DEAD_TIME 配合使用；驱动上限默认取带力试验的放宽值。
    """
    return ForcePlant(**{**dict(alpha_max=LIMITS['raised']['alpha_max'], odom_period=0.0,
                                arm_radius=ARM_COM_RADIUS, drive_x=DRIVE_X, com_x=BODY_COM_X),
                         **kw})


class ContactPlant:
    """轮地接触底盘（与 plant = wheels 的接触力模型相同）：里程计只反映轮子的转动；不计机械臂的弹性."""

    arm_pos = 0.0

    POS = ((PF.half_length, PF.half_width), (PF.half_length, -PF.half_width),
           (-PF.half_length, PF.half_width), (-PF.half_length, -PF.half_width))
    H = math.sqrt(0.5)
    ROLLER = ((H, -H), (H, H), (H, H), (H, -H))

    def __init__(self, mu=0.6, damping=3000.0, tau_wheel=0.02):
        self.mu, self.c, self.tau = mu, damping, tau_wheel
        self.pose = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]          # 机体系速度
        self.wheel = [0.0] * 4              # 轮缘线速度 r·ω（“前进为正”）
        self.odom = [0.0, 0.0, 0.0]
        self.loads = [M * cf.G / 4.0] * 4
        self.saturated = 0

    def step(self, cmd, wrench, dt):
        vx, vy, wz = self.vel
        target = (cmd[0] - cmd[1] - WHEEL_K * cmd[2], cmd[0] + cmd[1] + WHEEL_K * cmd[2],
                  cmd[0] + cmd[1] - WHEEL_K * cmd[2], cmd[0] - cmd[1] + WHEEL_K * cmd[2])
        fx, fy, tz = wrench
        for i in range(4):
            self.wheel[i] += dt / self.tau * (target[i] - self.wheel[i])
            px, py = self.POS[i]
            rx, ry = self.ROLLER[i]
            e = (vx - wz * py - self.wheel[i]) * rx + (vy + wz * px) * ry
            lim = self.mu * max(self.loads[i], 0.0)
            f = -clamp(self.c * e, lim)
            self.saturated += abs(self.c * e) > lim
            fx += f * rx
            fy += f * ry
            tz += f * (px * ry - py * rx)
        self.vel = [vx + dt * fx / M, vy + dt * fy / M, wz + dt * tz / IZ]
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        self.pose[0] += dt * (c * self.vel[0] - s * self.vel[1])
        self.pose[1] += dt * (s * self.vel[0] + c * self.vel[1])
        self.pose[2] += dt * self.vel[2]
        integrate_odom(self.odom, self.wheel, dt)


def integrate_odom(odom, w, dt):
    """轮缘线速度 [lf, rf, lb, rb] → 麦克纳姆正运动学 → 里程计积分（中点法）."""
    vx = 0.25 * (w[0] + w[1] + w[2] + w[3])
    vy = 0.25 * (-w[0] + w[1] + w[2] - w[3])
    wz = 0.25 / WHEEL_K * (-w[0] + w[1] - w[2] + w[3])
    mid = odom[2] + 0.5 * wz * dt
    c, s = math.cos(mid), math.sin(mid)
    odom[0] += (c * vx - s * vy) * dt
    odom[1] += (s * vx + c * vy) * dt
    odom[2] += wz * dt


def body_deviation(pose):
    """位姿相对保持点（原点）的偏差，表示在机体系."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (c * pose[0] + s * pose[1], -s * pose[0] + c * pose[1], pose[2])


def tip_deviation(pose, tip):
    """刀尖（机体系 tip = (x_t, y_t)）相对名义位置的偏移 (Δx 进深方向, Δy 沿墙向左)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * tip[0] - s * tip[1] - tip[0],
            pose[1] + s * tip[0] + c * tip[1] - tip[1])


class ConstantWrench:
    """试验用的外力：t_on 到 t_off 之间为常值 (F_x, F_y, M_z)（接口与 CuttingProcess 相同）."""

    def __init__(self, wrench, t_on=1.0, t_off=7.0, tip=None):
        self.w = cf.Wrench(fx=wrench[0], fy=wrench[1], mz=wrench[2])
        self.profile = cf.CutProfile(kind='step', t_start=t_on, feed_rate=1.0,
                                     length=t_off - t_on)
        self.platform = cf.Platform(tool_y=tip[1] if tip else 0.0)

    def wrench(self, t):
        on = self.profile.t_start <= t < self.profile.t_end
        return self.w if on else cf.Wrench()

    nominal = wrench


def make_hold(name, limits='raised', **kw):
    """按名称构造三轴保持控制器；返回 (控制器, 前馈比例)."""
    lim = LIMITS[limits]['hold']
    ff = 0.0
    base = name
    if name.endswith('+FF'):
        base, ff = name[:-3], 0.7       # 前馈按“模型低估 30 %”计，不假设模型准确
    mode = {'P': 'p', 'PI': 'pi', 'PID': 'pid', 'DOB': 'dob', 'LQG': 'lqg'}[base]
    return do.PlanarHold(mode, dt=T, kp=KP, limits=lim, **kw), ff


def simulate(hold, process, t_end, plant=None, ff=0.0, dt=1e-3, deviation=None):
    """
    闭环仿真.

    hold：PlanarHold；process：cf.CuttingProcess；ff：前馈比例（0 = 不用）；
    deviation：可选的偏差测量函数 f(k, plant) → (e_x, e_y, e_ψ)（默认取上一拍的里程计）。
    返回每个控制周期的记录（numpy 数组的字典）。
    """
    plant = plant or ForcePlant()
    n_sub = int(round(T / dt))
    tip = PF.tool_tip(process.profile.depth)
    tip = (tip[0], process.platform.tool_y)
    prev_odom = tuple(plant.odom)
    rec = {k: [] for k in ('t', 'x', 'y', 'psi', 'ox', 'oy', 'opsi', 'ux', 'uy', 'uw',
                           'fx', 'fy', 'mz', 'tipx', 'tipy')}
    for k in range(int(round(t_end / T))):
        t = k * T
        w = process.wrench(t)
        if isinstance(plant, ContactPlant):
            plant.loads = cf.wheel_loads(w, PF)
        dev = deviation(k, plant) if deviation else body_deviation(prev_odom)
        prev_odom = tuple(plant.odom)
        ffw = tuple(ff * v for v in process.nominal(t).planar) if ff else None
        cmd = hold.update(dev, ffw) if not isinstance(dev, dict) else \
            hold.update(dev['dev'], ffw, dev.get('var'))
        tx, ty = tip_deviation(plant.pose, tip)
        for key, val in zip(rec, (t, *plant.pose, *plant.odom, *cmd, *w.planar, tx, ty)):
            rec[key].append(val)
        for _ in range(n_sub):
            plant.step(cmd, w.planar, dt)
    return {k: np.array(v) for k, v in rec.items()}


def metrics(rec, profile, limits=None, settle_mm=0.5):
    """一次仿真的指标（毫米 / 度）：统计窗口为刀具在墙内的时段（下刀开始到退刀）."""
    t = rec['t']
    win = (t >= profile.t_start) & (t <= profile.t_end)
    tip = np.hypot(rec['tipx'], rec['tipy'])[win] * 1e3
    cross = np.abs(rec['tipy'][win]) * 1e3
    depth = np.abs(rec['tipx'][win]) * 1e3
    base = np.hypot(rec['x'], rec['y'])[win] * 1e3
    yaw = np.degrees(np.abs(rec['psi'][win]))
    out = dict(tip_peak_mm=tip.max(), tip_rms_mm=math.sqrt(np.mean(tip ** 2)),
               along_wall_peak_mm=cross.max(), depth_peak_mm=depth.max(),
               base_peak_mm=base.max(), yaw_peak_deg=yaw.max(),
               cmd_lin_rms=math.sqrt(np.mean(rec['ux'][win] ** 2 + rec['uy'][win] ** 2)),
               cmd_ang_rms=math.sqrt(np.mean(rec['uw'][win] ** 2)))
    # 退刀（切削力突然消失）后 2 s 内的刀尖偏移峰值：刀具已离开墙面，不影响槽线
    rel = (t > profile.t_end) & (t <= profile.t_end + 2.0)
    out['release_peak_mm'] = float((np.hypot(rec['tipx'], rec['tipy'])[rel] * 1e3).max())
    # 恢复时间：切削期间刀尖偏差最后一次超过 settle_mm 的时刻（相对开始进给）
    eng = (t >= profile.t_feed) & (t <= profile.t_end)
    te, tipe = t[eng], np.hypot(rec['tipx'], rec['tipy'])[eng] * 1e3
    over = np.where(tipe > settle_mm)[0]
    if len(over) == 0:
        out['recovery_s'] = 0.0
    elif over[-1] >= len(te) - 2:
        out['recovery_s'] = float('nan')        # 切削结束时仍未回到容差内
    else:
        out['recovery_s'] = te[over[-1]] - profile.t_feed
    if limits is not None:
        lim = LIMITS[limits]['hold']
        sat = (np.abs(rec['ux'][win]) >= 0.999 * lim[0]) | \
            (np.abs(rec['uy'][win]) >= 0.999 * lim[1]) | \
            (np.abs(rec['uw'][win]) >= 0.999 * lim[2])
        out['saturated_frac'] = float(np.mean(sat))
    return out


# ---------------------------------------------------------------------------
# 里程计看不到打滑时的测量与估计
# ---------------------------------------------------------------------------
def relative(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    ex, ey = b[0] - a[0], b[1] - a[1]
    return c * ex + s * ey, -s * ex + c * ey, b[2] - a[2]


class WallSensors:
    """
    激光（10 Hz：离墙距离、朝向）、定位标记（30 Hz：沿墙位置）与陀螺（每拍的转角增量）.

    激光与标记测量的是上一拍的状态。陀螺测的是底盘真实角速度，与轮子是否打滑无关。
    """

    def __init__(self, seed, use_tag=False, use_gyro=False):
        self.rng = np.random.default_rng(seed)
        self.use_tag, self.use_gyro = use_tag, use_gyro
        self.prev = (0.0, 0.0, 0.0)
        self.heading = 0.0          # 陀螺积分 + 激光慢校正的朝向

    def sample(self, k, pose):
        x, y, psi = self.prev
        out = {}
        if k % 5 == 0:
            out['lidar'] = (PF.standoff - x + self.rng.normal(0, SIG_LIDAR[0]),
                            psi + self.rng.normal(0, SIG_LIDAR[1]))
        if self.use_tag and int(k * 0.6) != int((k - 1) * 0.6):
            out['tag'] = -y + self.rng.normal(0, SIG_TAG)
        if self.use_gyro:
            # 一拍内两个 100 Hz 采样的平均
            rate = (pose[2] - psi) / T + GYRO_BIAS + self.rng.normal(0, GYRO_NOISE / math.sqrt(2))
            self.heading += rate * T
            if 'lidar' in out:      # 互补滤波：激光以约 5 s 的时间常数校正陀螺积分的漂移
                self.heading += 0.02 * (out['lidar'][1] - self.heading)
            out['heading'] = self.heading
        self.prev = tuple(pose)
        return out


def kalman_dob_feedback(sensors):
    """卡尔曼形式的扰动观测器直接使用带噪声、低速率的墙面相对测量；无标记时沿墙方向用里程计."""
    state = {'odom': (0.0, 0.0, 0.0)}

    def deviation(k, plant):
        z = sensors.sample(k, plant.pose)
        odom_dev = body_deviation(state['odom'])
        state['odom'] = tuple(plant.odom)
        dev = [None, odom_dev[1] if not sensors.use_tag else None, None]
        var = [SIG_LIDAR[0] ** 2, 1e-8 if not sensors.use_tag else SIG_TAG ** 2,
               SIG_LIDAR[1] ** 2]
        if 'lidar' in z:
            dev[0], dev[2] = -(z['lidar'][0] - PF.standoff), z['lidar'][1]
        if 'tag' in z:
            dev[1] = -z['tag']
        if 'heading' in z:
            dev[2], var[2] = z['heading'], (2e-4) ** 2
        return {'dev': dev, 'var': var}
    return deviation


def wall_ekf_feedback(sensors):
    """现有的墙面相对 EKF（里程计增量预测 + 激光 / 标记更新）给出偏差，供比例保持使用."""
    ekf = WallEKF()
    ekf.reset(PF.standoff, 0.0, 0.0, sigma=(1e-3, 1e-3, math.radians(0.1)))
    state = {'odom': (0.0, 0.0, 0.0)}
    r_wall = np.diag(np.square(SIG_LIDAR))
    r_tag = np.diag([3e-3 ** 2, SIG_TAG ** 2])

    def deviation(k, plant):
        odom = tuple(plant.odom)
        ekf.predict(*relative(state['odom'], odom))
        state['odom'] = odom
        z = sensors.sample(k, plant.pose)
        if 'lidar' in z:
            ekf.update_wall(z['lidar'][0], -z['lidar'][1], r_wall)
        if 'tag' in z:
            d, u, psi = ekf.x[0], z['tag'], ekf.x[2]
            c, s = math.cos(psi), math.sin(psi)
            ekf.update_tag(np.array([d * c + u * s, -d * s + u * c]), r_tag)
        return (-(ekf.x[0] - PF.standoff), -ekf.x[1], ekf.x[2])
    return deviation


# ---------------------------------------------------------------------------
# 切削力与底盘运动耦合的切割过程
# ---------------------------------------------------------------------------
class PluginInhomogeneity(cf.Inhomogeneity):
    """
    与 Gazebo 插件逐位相同的材料不均匀性序列.

    过程与 cf.Inhomogeneity 相同，随机数换成插件所用的 std::mt19937 + std::normal_distribution
    （libstdc++ 的极坐标法）。种子相同时，离线重放与 Gazebo 切的是“同一面墙”。
    """

    def __init__(self, seed=1, cov=cf.INHOMOGENEITY_COV, length=cf.INHOMOGENEITY_LENGTH):
        self.cov, self.length, self.floor = cov, length, 0.2
        self._bits = np.random.MT19937()        # RandomState 的播种方式与 std::mt19937 相同
        self._bits.state = np.random.RandomState(seed).get_state(legacy=False)
        self._raw, self._saved = [], None
        self._rng = self                    # cf.Inhomogeneity.advance 调用 self._rng.gauss
        self._x1 = self.gauss()
        self._x2 = self._x1 * math.sqrt(0.5)

    def _uniform(self):
        if len(self._raw) < 2:
            self._raw = self._bits.random_raw(1 << 17)[::-1].tolist()
        lo = self._raw.pop()
        return (lo + self._raw.pop() * 4294967296.0) / 18446744073709551616.0

    def gauss(self, mu=0.0, sigma=1.0):
        if self._saved is not None:
            v, self._saved = self._saved, None
            return mu + sigma * v
        while True:
            x, y = 2.0 * self._uniform() - 1.0, 2.0 * self._uniform() - 1.0
            r2 = x * x + y * y
            if 0.0 < r2 <= 1.0:
                break
        k = math.sqrt(-2.0 * math.log(r2) / r2)
        self._saved = x * k
        return mu + sigma * y * k


class CoupledCut:
    """
    由刀片相对墙面的实际速度算切削力，规则与 scr_cutting_force.cpp 相同.

    每个仿真步：刀片中心的世界系速度（机械臂按轨迹的运动 + 底盘的平移与转动 + joint2 的弹性
    偏差）经时间常数 tau 的一阶低通，取沿刀片方向的分量作进给；切深的变化率经同样的低通作
    下刀速度；力用 cf.tool_forces。coupled = False 时进给只取轨迹给出的速度（力不随底盘的
    运动变化），用于拆分耦合项的作用；arm_motion = False 时不计 joint2 的弹性偏差。

    fixed_rotation = True 时刀片的转向在一刀之内不变（第 12.6 节）：实际进给与这一刀的方向相反时
    逆铣变为顺铣，切向力与力偶的方向因此不随底盘的摆动而反向。
    """

    def __init__(self, noise=None, blade=None, tau=VELOCITY_TAU, coupled=True, arm_motion=True,
                 fixed_rotation=False):
        self.noise, self.blade, self.tau = noise, blade or cf.BladeParams(), tau
        self.backward = replace(self.blade, up_cut=not self.blade.up_cut)
        self.coupled, self.arm_motion = coupled, arm_motion
        self.fixed_rotation = fixed_rotation
        self.vel = [0.0, 0.0, 0.0]          # 低通后的刀片中心速度（世界系）
        self.depth_rate, self.prev_depth, self.prev = 0.0, 0.0, None
        self.gain, self.sign, self.feed = 1.0, 1.0, 0.0

    def step(self, tool, depth, theta, plant, dt, direction=0.0):
        """
        推进 dt，返回对 base_link 原点的 (F_x, F_y, M_z)（机体系）.

        tool：刀具连杆原点 (x, y, z)（base_link 系，按轨迹）；theta：刀片角（90° = 横槽）；
        direction：这一刀的进给方向（沿刀片方向为 ±1），只在 fixed_rotation 时使用。
        """
        cx = tool[0] + TIP_OFFSET - self.blade.radius
        cy = tool[1] + (plant.arm_pos if self.arm_motion else 0.0)
        c, s = math.cos(plant.pose[2]), math.sin(plant.pose[2])
        if self.coupled:
            p = (plant.pose[0] + c * cx - s * cy, plant.pose[1] + s * cx + c * cy, tool[2])
        else:
            p, c, s = (cx, tool[1], tool[2]), 1.0, 0.0
        a = dt / (self.tau + dt)
        if self.prev is not None:
            for i in range(3):
                self.vel[i] += a * ((p[i] - self.prev[i]) / dt - self.vel[i])
        self.prev = p
        self.depth_rate += a * ((depth - self.prev_depth) / dt - self.depth_rate)
        self.prev_depth = depth
        if depth <= 0.0:
            self.sign = 1.0
            return 0.0, 0.0, 0.0
        bs, bc = math.sin(theta), math.cos(theta)
        self.feed = (-s * self.vel[0] + c * self.vel[1]) * bs + self.vel[2] * bc
        feed = abs(self.feed)
        if feed >= MIN_FEED:
            self.sign = 1.0 if self.feed >= 0.0 else -1.0
            if self.noise is not None:
                self.gain = self.noise.advance(feed * dt)
        else:
            feed = 0.0
        depth, plunge, contact = self.engagement(depth, (cx, cy), theta, plant, p, dt)
        if not contact:
            return 0.0, 0.0, 0.0
        blade = self.blade
        if self.fixed_rotation and direction:
            if feed == 0.0:
                self.sign = direction
            elif self.sign != direction:
                blade = self.backward
        f = cf.tool_forces(blade, depth, feed, max(plunge, 0.0), self.gain)
        k = min(1.0, MAX_FORCE / max(math.hypot(f.feed, f.wall), 1e-9))
        fx, fy = -k * f.wall, k * f.feed * self.sign * bs
        return fx, fy, cx * fy - cy * fx - k * f.couple * self.sign * bs

    def engagement(self, depth, centre, theta, plant, p, dt):
        """计算受力所用的切深、下刀速度与刀片是否碰到材料；这里取时间表的切深，总有材料."""
        return depth, self.depth_rate, True


class SlotCut(CoupledCut):
    """
    切削力只在刀片碰到材料时才有（第 12.7 节），规则与 scr_cutting_force.cpp 的 slot_contact 相同.

    - 切深为时间表的切深加上底盘偏移使刀尖朝墙多走（或少走）的距离，偏移从这一刀开始接触时算起
      （仿真中刀具不伸进墙体，切深本来就是虚拟量，不能取刀尖的实际位置）；下刀速度取这一实际切深的
      变化率（低通），只计增加的方向；
    - 切深不再增加之后，记住刀片中心沿槽到过的范围；刀片退回这个范围之内时两侧的材料已经切掉，
      不受力。下刀时槽底一直有材料，不作判断；
    - 离范围的任一端不超过 clearance 时仍视为接触：沿墙 CLEARANCE_ALONG，高度方向 CLEARANCE_UP。
      Gazebo 中刀片的位置有 3–20 µm 的抖动，没有这一余量时接触在相邻的仿真步之间通断，平均切削力
      偏低。余量内仍按满力计算，沿墙取得太大时底盘会在余量的边缘来回跳动（force_rule.py --clearance）；
      底盘不能上下移动，高度方向没有这个问题。
    """

    PLUNGING = 1e-4                     # m/s，低通后的下刀速度超过它时视为正在下刀
    CLEARANCE_ALONG = 3e-5              # m，与 scr_cutting_force.cpp 的 contact_clearance 相同
    CLEARANCE_UP = 1e-4                 # m，与 contact_clearance_up 相同

    def __init__(self, noise=None, clearance=(CLEARANCE_ALONG, CLEARANCE_UP), **kw):
        super().__init__(noise, fixed_rotation=True, **kw)
        self.clearance = clearance
        self.ref = None                 # 这一刀开始接触时的底盘位姿
        self.deepest = self.lo = self.hi = 0.0
        self.actual = self.actual_rate = 0.0
        self.steps, self.idle = 0, 0    # 切割中的步数，其中没有碰到材料的步数

    def step(self, tool, depth, theta, plant, dt, direction=0.0):
        if depth <= 0.0:
            self.ref, self.deepest, self.actual, self.actual_rate = None, 0.0, 0.0, 0.0
        return super().step(tool, depth, theta, plant, dt, direction)

    def engagement(self, depth, centre, theta, plant, p, dt):
        if self.ref is None:
            self.ref = tuple(plant.pose)
        bs, bc = math.sin(theta), math.cos(theta)
        s = p[1] * bs + p[2] * bc
        if depth > self.deepest:
            self.deepest, self.lo, self.hi = depth, s, s
        gap = math.hypot(self.clearance[0] * bs, self.clearance[1] * bc)
        inside = self.lo + gap < s < self.hi - gap
        self.lo, self.hi = min(self.lo, s), max(self.hi, s)
        tip = (centre[0] + self.blade.radius, centre[1])
        depth += towards_wall(plant.pose, tip) - towards_wall(self.ref, tip)
        self.actual_rate += dt / (self.tau + dt) * ((depth - self.actual) / dt - self.actual_rate)
        self.actual = depth
        contact = depth > 0.0 and (self.depth_rate > self.PLUNGING or not inside)
        self.steps, self.idle = self.steps + 1, self.idle + (not contact)
        return depth, self.actual_rate, contact


def towards_wall(pose, point):
    """底盘位姿为 pose 时，机体系中一点朝墙方向（世界系 x）的位置（米）."""
    return pose[0] + math.cos(pose[2]) * point[0] - math.sin(pose[2]) * point[1]


StationJob = namedtuple('StationJob', 'index traj schedule joints depth direction')


class FeedSignSchedule(cs.CutSchedule):
    """原来的规则：下刀与停顿期间的方向符号取固定的默认值，不看这一刀的方向（用于复现早期的结果）."""

    def __init__(self, traj):
        super().__init__(traj)
        self._directions = [1] * len(self._directions)


def station_jobs(plan, feed, plunge=0.0025, ramp=2.0, cut_dwell=1.0, split=True, dt=1e-3,
                 fixed_rotation=False):
    """
    规划文件 → 每个停靠站的 StationJob（轨迹、切削状态时间表，以及按 dt 采样的关节与切深）.

    与技能服务器 run_points_continuous 的步骤相同：站内点、接触点拆分、下刀速度折算、轨迹
    时间参数化。不含到站残差补偿（毫米级的点位平移，不影响时间与切深）。fixed_rotation = True 时
    名义力旋量在下刀期间也按这一刀的方向计算（与 CoupledCut 的同名选项配合）。
    """
    limits = dict(feed=feed, feed_ramp_time=ramp, cut_dwell=cut_dwell)
    jobs = []
    for st in plan['stations']:
        pts, is_cut = se.station_arm_points(st, plan, DRY_GAP)
        if split:
            pts, is_cut = cs.split_plunges(pts, is_cut, cf.SLOT_DEPTH)
        ratio = cs.travel_ratio(pts, is_cut, cf.SLOT_DEPTH)
        way = [(z - cs.ARM_Z0, cs.ARM_Y0 - y, cs.ARM_X0 - x, r) for x, y, z, r in pts]
        traj = at.plan_trajectory((-0.15, 0.0, 0.02, 0.0), way, is_cut,
                                  at.MotionLimits(plunge=plunge * ratio, **limits))
        sch = (cs.CutSchedule if fixed_rotation else FeedSignSchedule)(traj)
        joints = _sample(traj, dt)
        edges = sorted({0.0, *(s.t0 for s in traj.segments)})
        planned = cs.CutSchedule(traj)
        sign = np.array([planned.direction(t + 1e-9) for t in edges], dtype=float)
        direction = sign[np.searchsorted(edges, np.arange(len(joints)) * dt, 'right') - 1]
        jobs.append(StationJob(st['index'], traj, sch, joints, _depths(traj, sch, joints, dt),
                               direction))
    return jobs


def _sample(traj, dt):
    """按 dt 采样轨迹的关节位置（结点之间加加速度为常数）."""
    kn = traj.knots()
    t, q, v, a = (np.array([k[i] for k in kn]) for i in range(4))
    g = np.arange(int(math.ceil(traj.duration / dt)) + 1) * dt
    i = np.clip(np.searchsorted(t, g, 'right') - 1, 0, len(t) - 2)
    h, w = (t[i + 1] - t[i])[:, None], np.minimum(g - t[i], t[i + 1] - t[i])[:, None]
    return q[i] + v[i] * w + a[i] * w ** 2 / 2 + (a[i + 1] - a[i]) / h * w ** 3 / 6


def _depths(traj, sch, joints, dt):
    """各采样时刻的切深（与 CutSchedule.state 相同的规则）."""
    g = np.arange(len(joints)) * dt
    x = cs.ARM_X0 - joints[:, 2]
    d = np.clip((x - sch.x_contact) / sch.travel_ratio, 0.0, sch.slot_depth)
    starts = np.array([s.t0 for s in traj.segments])
    rapid = np.array([s.kind == 'rapid' for s in traj.segments])
    d[rapid[np.clip(np.searchsorted(starts, g, 'right') - 1, 0, None)] | (g > traj.duration)] = 0.0
    return d


def simulate_wall(jobs, hold, cut, plant, ff=0.0, dead_time=DEAD_TIME, one_tick=False,
                  lead=0.02, tail=4.0, dt=1e-3, ff_filter=0.0, engage_delay=0.0):
    """
    按停靠站依次重放整面墙，返回每站的记录（50 Hz，numpy 数组的字典）.

    每站开始时以当前里程计位姿为保持点并重置控制律；控制律每 20 ms 用当时的里程计计算一次，
    指令在 dead_time 之后生效。前馈取时间表给出的名义力旋量，经过话题晚一拍（与运行时相同：
    发布时取提前 lead 的值）。one_tick = True 时改用第 6、10 节的时序：测量延迟一拍，指令
    立即生效（配合 ForcePlant(odom_period=T)）。ff_filter（秒）对前馈再加一阶低通，
    engage_delay（秒）使切深晚于前馈生效：两者只用于检查前馈路径的影响，默认不用。
    记录：t（自轨迹起点）、along / into（刀尖沿墙向右 / 朝墙的偏移，mm，参考位姿取轨迹起点
    的真值）、yaw、fx fy mz（施加的力旋量）、exp_mz（名义）、feed（刀片相对墙面的进给）、
    cmd（偏航指令）、odom_error（里程计给出的沿墙刀尖偏移减真值，mm）、odom_into / odom_yaw（里程计
    给出的朝墙偏移与朝向，mm、rad）、arm（joint2 的横向偏差，µm）。
    """
    n_sub, n_dead = int(round(T / dt)), int(round(dead_time / dt))
    n_late = int(round(engage_delay / dt))
    keys = ('t', 'along', 'into', 'yaw', 'fx', 'fy', 'mz', 'exp_mz', 'feed', 'cmd', 'odom_error',
            'odom_into', 'odom_yaw', 'arm')
    out = []
    for job in jobs:
        hold.reset()
        origin, ref, prev = tuple(plant.odom), None, tuple(plant.odom)
        cmd = old = (0.0, 0.0, 0.0)
        ff_msg, ff_state, w, rows = None, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), []
        for k in range(-50, int((job.traj.duration + tail) / T)):
            t = k * T
            if k == 0:
                ref, ref_odom = tuple(plant.pose), tuple(plant.odom)
            old = cmd
            cmd = hold.update(relative_pose(origin, prev if one_tick else tuple(plant.odom)),
                              ff_msg if ff else None)
            prev = tuple(plant.odom)
            nominal = job.schedule.wrench(t + lead).planar
            a = T / (ff_filter + T)
            ff_state = tuple(a * v + (1.0 - a) * p for v, p in zip(nominal, ff_state))
            ff_msg = tuple(ff * v for v in ff_state)
            for i in range(n_sub):
                j = min(max(k * n_sub + i, 0), len(job.joints) - 1)
                q, jd = job.joints[j], k * n_sub + i - n_late
                depth = job.depth[jd] if 0 <= jd < len(job.depth) else 0.0
                w = cut.step(cs.tool_position(q), depth, q[3], plant, dt, job.direction[j])
                plant.step(old if (i < n_dead and not one_tick) else cmd, w, dt)
            if ref is not None:
                along, into, yaw = tip_offset(ref, plant.pose)
                seen = tip_offset(ref_odom, plant.odom)
                rows.append((t + T, along * 1e3, into * 1e3, yaw, *w, nominal[2], cut.feed,
                             cmd[2], (seen[0] - along) * 1e3, seen[1] * 1e3, seen[2],
                             getattr(plant, 'arm_pos', 0.0) * 1e6))
        rec = dict(zip(keys, np.array(rows).T))
        rec['job'] = job
        out.append(rec)
    return out


def tip_offset(ref, pose):
    """刀尖相对参考位姿的偏移 (沿墙向右, 朝墙, 朝向)（米、弧度），与 station_metrics 的口径相同."""
    dx, dy, th = pose[0] - ref[0], pose[1] - ref[1], pose[2] - ref[2]
    c, s = math.cos(ref[2]), math.sin(ref[2])
    return s * dx - c * dy - PF.tool_tip(cf.SLOT_DEPTH)[0] * th, c * dx + s * dy, th


def relative_pose(ref, pose):
    """位姿 pose 相对 ref 的偏差，平移表示在 pose 的机体系（定点保持的偏差约定）."""
    dx, dy, th = pose[0] - ref[0], pose[1] - ref[1], pose[2] - ref[2]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy, th


# ---------------------------------------------------------------------------
# 切割中的线性化回路
# ---------------------------------------------------------------------------
def force_slope(feed, depth=cf.SLOT_DEPTH, blade=None, gain=1.0):
    """横槽切削力对进给速度的斜率 d(F_x, F_y, M_z)/dv（N·s/m、N·s/m、N·m·s/m），中心差分."""
    b, h = blade or cf.BladeParams(), 1e-3 * feed
    hi, lo = (np.array(cf.cut_wrench(b, PF, depth, v, 'horizontal', 1, gain=gain).planar)
              for v in (feed + h, feed - h))
    return (hi - lo) / (2.0 * h)


# 状态：y ψ v_y ω、速度滤波（5 ms）后的 v_y ω、机械臂 joint2 的偏差 / 速度 / 积分、低通后的进给
LIN_STATES = ('y', 'psi', 'vy', 'w', 'vy_f', 'w_f', 'q', 'qd', 'qi', 'vf')


def linear_plant(feed=None, depth=cf.SLOT_DEPTH, tau=VELOCITY_TAU, k_in=K_IN, arm=True,
                 gain=1.0, lateral=True, yaw=True):
    """
    保持点附近的连续时间线性模型 ẋ = A·x + B·u + E·w（横槽，向右进给）.

    u = (v_y, ω) 指令，w = (F_y, M_z) 外力。feed = None 表示刀具不在墙内；否则切削力随刀片
    中心的速度变化：v_blade = feed − (v_y + x_c·ω + q̇)，经 tau 的低通后乘以 force_slope。
    lateral = False 或 yaw = False 时固定该自由度，用于单轴分析。
    """
    n = len(LIN_STATES)
    xc = PF.standoff + cf.SLOT_DEPTH - cf.BLADE_DIAMETER / 2
    slope = np.zeros(3) if feed is None else force_slope(feed, depth, gain=gain)
    m_a, r_a = ARM_MASS if arm else 0.0, ARM_COM_RADIUS
    m_b, i_b = M - m_a, IZ - m_a * r_a ** 2
    x_b = BODY_COM_X if arm else ((M - ARM_MASS) * BODY_COM_X + ARM_MASS * r_a) / M
    # 底盘受到的横向力与力矩，对 (状态, 指令, 外力) 的系数
    row = np.eye(n + 4)
    vf, u_y, u_w, f_y, m_z = row[9], row[n], row[n + 1], row[n + 2], row[n + 3]
    joint = -(ARM_PID[0] * row[6] + ARM_PID[1] * row[8] + ARM_PID[2] * row[7]) if arm else 0 * vf
    drive = M * k_in * (u_y - row[4])
    force = drive + slope[1] * vf + f_y - joint
    moment = IZ * k_in * (u_w - row[5]) + DRIVE_X * drive + slope[2] * vf + m_z - r_a * joint
    if lateral and yaw:
        mx = m_b * x_b
        den = m_b * i_b - mx * mx
        acc, alpha = (i_b * force - mx * moment) / den, (m_b * moment - mx * force) / den
    else:
        acc, alpha = force / m_b * lateral, moment / i_b * yaw
    full = np.zeros((n, n + 4))
    full[0], full[1], full[2], full[3] = row[2], row[3], acc, alpha
    full[4], full[5] = (row[2] - row[4]) / BASE_FILTER, (row[3] - row[5]) / BASE_FILTER
    if arm:
        full[6], full[7], full[8] = row[7], joint / m_a - acc - r_a * alpha, row[6]
    else:
        full[6], full[7], full[8] = -row[6], -row[7], -row[8]
    full[9] = -(row[2] + xc * row[3] + (row[7] if arm else 0.0) + vf) / tau
    return full[:, :n], full[:, n:n + 2], full[:, n + 2:]


def measurement(states=LIN_STATES):
    """
    里程计给出的 (y, ψ) 对状态的系数.

    编码器积分的是经 BASE_FILTER 低通后的速度 v_f。低通满足 BASE_FILTER·v̇_f = v − v_f，积分后
    得 y_测 = y − BASE_FILTER·v_f（ψ 同理），所以测得的位姿比真实位姿晚约 5 ms。
    """
    C = np.zeros((2, len(states)))
    for i, (pos, vel) in enumerate((('y', 'vy_f'), ('psi', 'w_f'))):
        for name, c in ((pos, 1.0), (vel, -BASE_FILTER)):
            if name in states:
                C[i, states.index(name)] = c
    return C


def zoh(A, B, h):
    """零阶保持离散化（矩阵指数，Taylor 级数加平方）."""
    n, m = B.shape
    Z = np.zeros((n + m, n + m))
    Z[:n, :n], Z[:n, n:] = A * h, B * h
    k = max(0, int(math.ceil(math.log2(max(np.abs(Z).sum(axis=1).max(), 1e-12)))) + 3)
    Z = Z / 2.0 ** k
    F, term = np.eye(n + m), np.eye(n + m)
    for i in range(1, 14):
        term = term @ Z / i
        F = F + term
    for _ in range(k):
        F = F @ F
    return F[:n, :n], F[:n, n:]


class HoldLoop:
    """
    两轴（y、ψ）定点保持的离散闭环：linear_plant + 运行时控制律的状态空间.

    控制律用的是里程计（输出矩阵 C = measurement()），刀尖的偏移按真实位姿计算。
    dead_time 为里程计采样到指令生效的延迟（秒，可以超过一个周期），delay_steps 为观测器按几拍
    延迟做预测（运行时为 1）。回路可以在偏航指令处断开（横向轴保持闭环），给出单回路的 L_ψ；刀具不在墙内时它就是单轴的偏航回路。
    """

    def __init__(self, name='DOB', dead_time=DEAD_TIME, omega_o=40.0, kp=KP[1:], delay_steps=1,
                 **plant):
        A, B, E = linear_plant(**plant)
        model = do.AxisModel(K_IN, T)
        self.ctrl = []
        for k in kp:
            c = do.AxisP(k) if name == 'P' else \
                do.AxisPID(*do.pi_triple_pole(K_IN), 0.0, T) if name == 'PI' else \
                do.AxisPID(*do.pid_pole_placement(K_IN, 0.4 * K_IN), T) if name == 'PID' else \
                do.AxisDOB(model, k, 0.0, gain=do.bandwidth_gain(model, omega_o),
                           delay_steps=delay_steps)
            self.ctrl.append(do.state_space(c))
        self.lag = int(dead_time / T + 1e-9)            # 整拍部分
        frac = max(dead_time - self.lag * T, 0.0)
        A1, B1 = zoh(A, B, frac)
        A2, B2 = zoh(A, B, T - frac)
        self.A, self.B_old, self.B_new = A2 @ A1, A2 @ B1, B2
        self.E = zoh(A, E, T)[1]
        self.C = measurement()

    def controller(self, z):
        return np.array([(c[2] @ np.linalg.solve(z * np.eye(len(c[0])) - c[0], c[1])
                          if len(c[0]) else 0.0) + c[3] for c in self.ctrl])

    def matrix(self):
        """闭环状态矩阵：对象、两个控制器、最近几拍的指令."""
        n, d = len(self.A), self.lag + 1
        nc = [len(c[0]) for c in self.ctrl]
        N = n + sum(nc) + 2 * d
        F = np.zeros((N, N))
        u = np.zeros((2, N))                # 本拍计算的指令
        off = n
        for i, (a, b, c, dd) in enumerate(self.ctrl):
            s = slice(off, off + nc[i])
            F[s, s], F[s, :n] = a, np.outer(b, self.C[i])
            u[i, s], u[i, :n] = c, dd * self.C[i]
            off += nc[i]
        hist = [off + 2 * i for i in range(d)]      # hist[0] = 上一拍，依次更早
        F[:n, :n] = self.A
        F[:n, hist[self.lag]:hist[self.lag] + 2] = self.B_old
        if self.lag == 0:
            F[:n] += self.B_new @ u
        else:
            F[:n, hist[self.lag - 1]:hist[self.lag - 1] + 2] = self.B_new
        F[hist[0]:hist[0] + 2] = u
        for i in range(1, d):
            F[hist[i]:hist[i] + 2, hist[i - 1]:hist[i - 1] + 2] = np.eye(2)
        return F

    def poles(self):
        return np.linalg.eigvals(self.matrix())

    def frequency(self, w):
        """各频率处的 (L_ψ, 刀尖沿墙柔度 mm/N)：横向轴闭环、在偏航指令处断开."""
        n = len(self.A)
        tip = np.array([1.0, PF.tool_tip(cf.SLOT_DEPTH)[0]])
        arm = PF.standoff + cf.SLOT_DEPTH - cf.BLADE_DIAMETER / 2
        load = np.array([1.0, arm])         # 1 N 横向切削力及其偏航力矩
        L, G = [], []
        for wi in w:
            z = np.exp(1j * wi * T)
            inv = np.linalg.inv(z * np.eye(n) - self.A)
            Bz = (self.B_old / z + self.B_new) * z ** (-self.lag)
            P, Pd, K = self.C @ inv @ Bz, self.C @ inv @ self.E @ load, self.controller(z)
            # 横向轴闭环后，偏航指令 → 偏航测量
            s = K[0] / (1.0 - P[0, 0] * K[0])
            L.append(-(P[1, 1] + P[1, 0] * s * P[0, 1]) * K[1])
            e = np.linalg.solve(np.eye(2) - P * K, Pd)              # 测得的偏差
            true = (inv @ (Bz @ (K * e) + self.E @ load))[:2]       # 真实的偏差
            G.append(1e3 * abs(tip @ true))
        return np.array(L), np.array(G)


def jacobian(f, x, h=1e-7):
    """中心差分的雅可比矩阵."""
    return np.column_stack([(f(x + h * e) - f(x - h * e)) / (2 * h) for e in np.eye(len(x))])


class NumericLoop(HoldLoop):
    """
    同一回路，对象换成非线性模型（ForcePlant + CoupledCut）在工作点处的数值线性化.

    用来核对 linear_plant 与 measurement 有没有漏项：先用牛顿法求出给定进给下里程计偏差为零的
    稳态，再对一个控制周期的映射取中心差分；反馈直接取模型中的里程计。tool_y 为刀片相对底盘
    中线的横向位置（向左为正，米），dt 为积分步长（Gazebo 为 1 ms），odom_scale 为里程计横向与
    偏航的比例误差。z = 1 处多出的极点是真实位姿与 x 方向的积分，与回路无关。
    """

    # 状态：位姿、速度、低通后的速度、里程计各 3 个，joint2 的偏差 / 速度 / 积分，刀片低通后的
    # 速度与上一步的位置各 3 个；真实位姿的 y、ψ 排到最前，与 HoldLoop 的约定相同
    ORDER = [1, 2, 4, 5, 7, 8, 10, 11, 12, 13, 14, 0, 3, 6, 9, 15, 16, 17, 18, 19, 20]

    def __init__(self, name='DOB', feed=None, dead_time=DEAD_TIME, k_in=K_IN, gain=1.0,
                 tau=VELOCITY_TAU, tool_y=0.0, dt=1e-3, odom_scale=(0.0, 0.0)):
        super().__init__(name, dead_time=dead_time)
        if dead_time > T + 1e-9:
            raise ValueError('dead_time must not exceed one control period')
        self.lag, self.dt, self.n_dead = 0, dt, int(round(dead_time / dt))
        self.feed, self.tool_y = feed or 0.0, tool_y
        self.plant = gazebo_plant(odom_error=False, k_lin=k_in, k_ang=k_in)
        self.plant.lateral_slip, self.plant.yaw_slip = odom_scale
        self.cut = CoupledCut(tau=tau)
        self.cut.gain = gain
        x, u, zero = np.zeros(21), np.zeros(3), np.zeros(2)
        x[16] = -self.feed
        x[18:] = PF.standoff + cf.SLOT_DEPTH - self.cut.blade.radius, tool_y, 0.5
        for _ in range(30):                     # 牛顿法：状态每拍不变，且里程计偏差为零
            res = np.concatenate([self.tick(x, u, u, zero) - x, x[9:12]])
            if np.abs(res).max() < 1e-11:
                break
            J = jacobian(lambda q: np.concatenate(
                [self.tick(q[:21], q[21:], q[21:], zero) - q[:21], q[9:12]]), np.append(x, u))
            step = np.linalg.lstsq(J, -res, rcond=1e-11)[0]
            x, u = x + step[:21], u + step[21:]
        self.residual = np.abs(res).max()
        p = self.ORDER
        self.A = jacobian(lambda q: self.tick(q, u, u, zero), x)[np.ix_(p, p)]
        self.B_old = jacobian(lambda q: self.tick(x, q, u, zero), u)[p][:, 1:]
        self.B_new = jacobian(lambda q: self.tick(x, u, q, zero), u)[p][:, 1:]
        self.E = jacobian(lambda q: self.tick(x, u, u, q), zero)[p]
        self.C = np.eye(21)[[p.index(10), p.index(11)]]

    def tick(self, x, old, new, load):
        """一个控制周期：前 n_dead 步用上一拍的指令；刀具沿墙向右匀速进给."""
        x = [float(v) for v in x]
        pl, cut, h = self.plant, self.cut, self.dt
        pl.pose, pl.vel, pl.fvel, pl.odom = x[0:3], x[3:6], x[6:9], x[9:12]
        pl.arm_pos, pl.arm_vel, pl.arm_int = x[12:15]
        cut.vel, cut.prev = x[15:18], tuple(x[18:21])
        cut.depth_rate, cut.prev_depth, cut.sign = 0.0, cf.SLOT_DEPTH, -1.0
        w = (0.0, 0.0, 0.0)
        for i in range(int(round(T / h))):
            if self.feed:
                tool = (PF.standoff + cf.SLOT_DEPTH - TIP_OFFSET,
                        self.tool_y - self.feed * (i + 1) * h, 0.5)
                w = cut.step(tool, cf.SLOT_DEPTH, math.pi / 2, pl, h)
            pl.step(tuple(old if i < self.n_dead else new),
                    (w[0], w[1] + load[0], w[2] + load[1]), h)
        # 换到随刀具移动的坐标：减去这一拍的进给位移，稳态才是不动点
        s, c, d = math.sin(pl.pose[2]), math.cos(pl.pose[2]), self.feed * T
        prev = (cut.prev[0] - s * d, cut.prev[1] + c * d, cut.prev[2]) if self.feed else x[18:21]
        return np.array([*pl.pose, *pl.vel, *pl.fvel, *pl.odom, pl.arm_pos, pl.arm_vel, pl.arm_int,
                         *(cut.vel if self.feed else x[15:18]), *prev])


def modes(poles, dt=T):
    """离散极点 → [(频率 Hz, 阻尼比)]，按衰减率由慢到快；只含振荡模态（频率 > 0.01 Hz）."""
    s = np.log(poles[np.abs(poles) > 1e-6].astype(complex)) / dt
    s = s[(s.imag > 2 * math.pi * 0.01) & (s.imag < 0.999 * math.pi / dt)]
    return [(abs(x) / (2 * math.pi), -x.real / abs(x)) for x in s[np.argsort(-s.real)]]
