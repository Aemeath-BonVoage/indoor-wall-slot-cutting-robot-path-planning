"""
定点保持的抗扰控制律：P / PID / 扰动观测器（扩张状态观测器）与设计工具（不依赖 ROS）.

单轴模型（x、y、ψ 三个轴在保持点附近解耦）。底盘速度环是对速度的比例控制，外力
（切割力）以加速度的形式进入::

    ė = v
    v̇ = k_in·(u + d − v),      d = F / (M·k_in)

e 为偏离保持点的位移（或转角），v 为速度，u 为速度指令，k_in 为速度环增益（仿真中的
力控底盘为 20 /s），F 为外力（力矩），M 为质量（转动惯量）。d 是“折算到输入端的扰动”：
它与 u 从同一个通道进入（匹配扰动），因此只要估计出 d，在指令中减去它就能抵消。

- 只用比例反馈 u = −k_p·e 时，常值外力留下稳态偏差 e_ss = F / (M·k_in·k_p)；
- PI / PID 用积分消除稳态偏差，需要抗积分饱和；
- 扰动观测器把 d 作为第三个状态（ḋ = 0）与 (e, v) 一起估计，u = −k_p·ê − k_d·v̂ − d̂。
  观测器用实际下发（限幅后）的指令推进，限幅期间估计仍然正确，不会像积分器那样累积；
  由规划可预知的扰动 d_ff 直接进入观测器模型与指令，观测器只需估计剩余部分。

离散化：指令零阶保持，周期 T，a = exp(−k_in·T)::

    e⁺ = e + (1 − a)/k_in·v + (T − (1 − a)/k_in)·(u + d)
    v⁺ = a·v + (1 − a)·(u + d)

测量到指令的延迟按整拍计（delay_steps）：观测器用延迟后的指令推进，并把估计向前预测
delay_steps 拍后再用于反馈。

测量间隔：控制律在每帧测量到达时计算一次，丢帧或测量较慢时间隔是设计周期的 n 倍。各控制律
的 update() 接受 steps = n：观测器用这段时间内实际生效的指令推进 n 拍，再用按 n·T 整定的
增益修正（连续时间的观测器带宽不变）；PI / PID 的积分与微分按 n·T 计算。若仍按一拍处理，
间隔达到 80–100 ms 时闭环失稳。间隔超过 MAX_STEPS 拍时不再跨越空档推进：保留扰动估计，
由当前偏差重建其余状态。
"""
import math

import numpy as np


MAX_STEPS = 10          # 一次可跨越的最大测量间隔（设计周期的倍数）


def clamp(x, lim):
    return max(-lim, min(lim, x))


# ---------------------------------------------------------------------------
# 模型与设计工具
# ---------------------------------------------------------------------------
class AxisModel:
    """单轴标称模型的零阶保持离散化."""

    def __init__(self, k_in, dt):
        self.k_in, self.dt = float(k_in), float(dt)
        a = math.exp(-k_in * dt)
        g = (1.0 - a) / k_in
        self.A = np.array([[1.0, g], [0.0, a]])
        self.B = np.array([dt - g, 1.0 - a])
        # 增广状态 (e, v, d)：d 为常值扰动
        self.Aa = np.array([[1.0, g, dt - g], [0.0, a, 1.0 - a], [0.0, 0.0, 1.0]])
        self.Ba = np.array([dt - g, 1.0 - a, 0.0])
        self.C = np.array([1.0, 0.0, 0.0])


def observer_gain(model, poles):
    """
    “当前估计器”的观测增益 L：使 (I − L·C)·A_a 的特征值为给定的 poles（Ackermann 公式）.

    poles 为三个 z 平面极点（实数，或一对共轭复数加一个实数）。
    """
    A, C = model.Aa, model.C
    coef = np.real(np.poly(poles))                  # z³ + c₁z² + c₂z + c₃
    alpha = sum(c * np.linalg.matrix_power(A, 3 - i) for i, c in enumerate(coef))
    obs = np.vstack([C @ np.linalg.matrix_power(A, i) for i in (1, 2, 3)])
    return alpha @ np.linalg.solve(obs, np.array([0.0, 0.0, 1.0]))


def bandwidth_gain(model, omega_o):
    """带宽参数化：三个观测器极点都放在 z = exp(−ω_o·T)."""
    return observer_gain(model, [math.exp(-omega_o * model.dt)] * 3)


def dare(A, B, Q, R, iters=20000, tol=1e-13):
    """离散代数 Riccati 方程的迭代解（值迭代）."""
    B = B.reshape(len(A), -1)
    R = np.atleast_2d(R)
    P = Q.copy()
    for _ in range(iters):
        K = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)
        Pn = Q + A.T @ P @ (A - B @ K)
        Pn = 0.5 * (Pn + Pn.T)
        if np.max(np.abs(Pn - P)) < tol * max(1.0, np.max(np.abs(Pn))):
            P = Pn
            break
        P = Pn
    return P, np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)


def lqr_gains(model, q_e, r_u, q_v=0.0):
    """状态反馈 u = −k_p·e − k_d·v：最小化 Σ(q_e·e² + q_v·v² + r_u·u²)，返回 (k_p, k_d)."""
    _, K = dare(model.A, model.B, np.diag([q_e, q_v]), r_u)
    return float(K[0, 0]), float(K[0, 1])


def lqi_gains(model, q_i, q_e, r_u, q_v=0.0):
    """带积分状态的 LQR（LQI）：z⁺ = z + T·e，返回 PID 形式的 (k_p, k_i, k_d)."""
    A = np.zeros((3, 3))
    A[:2, :2] = model.A
    A[2, 0], A[2, 2] = model.dt, 1.0
    B = np.array([model.B[0], model.B[1], 0.0])
    _, K = dare(A, B, np.diag([q_e, q_v, q_i]), r_u)
    return float(K[0, 0]), float(K[0, 2]), float(K[0, 1])


def kalman_gain(model, sigma_d, sigma_y, sigma_v=0.0, sigma_e=0.0):
    """
    稳态卡尔曼增益（当前估计器形式）.

    sigma_d：扰动 d 每拍的随机游走标准差；sigma_v / sigma_e：速度 / 位置的过程噪声；
    sigma_y：测量噪声标准差。只有比值 sigma_d / sigma_y 等决定增益。
    """
    A, C = model.Aa, model.C.reshape(1, 3)
    Q = np.diag([sigma_e ** 2, sigma_v ** 2, sigma_d ** 2])
    P, _ = dare(A.T, C.T, Q, np.array([[sigma_y ** 2]]))
    return (P @ C.T / (C @ P @ C.T + sigma_y ** 2)).ravel()


def pi_triple_pole(k_in):
    """PI 整定：闭环 s³ + k·s² + k·k_p·s + k·k_i 的三个极点重合于 −k/3，返回 (k_p, k_i)."""
    return k_in / 3.0, k_in ** 2 / 27.0


def pid_pole_placement(k_in, omega, zeta=1.0):
    """
    PID 极点配置：闭环 s³ + k(1 + k_d)s² + k·k_p·s + k·k_i = (s + ω)(s² + 2ζω·s + ω²).

    返回 (k_p, k_i, k_d)；k_d 作用在速度（测量的微分）上。
    """
    c2 = (1.0 + 2.0 * zeta) * omega
    c1 = (1.0 + 2.0 * zeta) * omega ** 2
    c0 = omega ** 3
    return c1 / k_in, c0 / k_in, c2 / k_in - 1.0


# ---------------------------------------------------------------------------
# 单轴控制律
# ---------------------------------------------------------------------------
class AxisP:
    """比例保持 u = −k_p·y − d_ff（现有的定点保持）."""

    def __init__(self, kp, u_max=math.inf):
        self.kp, self.u_max = kp, u_max

    def reset(self):
        pass

    def update(self, y, d_ff=0.0, steps=1):
        return clamp(-self.kp * y - d_ff, self.u_max) if y is not None else 0.0

    def rescale(self, u, scaled, d_ff=0.0):
        pass

    def get_state(self):
        return np.zeros(0)

    def set_state(self, x):
        pass

    @property
    def disturbance(self):
        return 0.0


class AxisPID:
    """
    离散 PID：积分用后向欧拉，微分作用在测量上并经一阶低通；反算式抗积分饱和.

    u = −(k_p·y + I + k_d·v̂) − d_ff，I⁺ = I + k_i·T·y − (T/T_t)·(u_sat − u)。
    """

    def __init__(self, kp, ki, kd=0.0, dt=0.02, u_max=math.inf, tau_d=0.02, anti_windup=True):
        self.kp, self.ki, self.kd, self.dt, self.u_max = kp, ki, kd, dt, u_max
        self.tau_d = tau_d if kd != 0.0 else 0.0
        self.anti_windup = anti_windup and kp > 0.0
        self.reset()

    def reset(self):
        self.i = 0.0
        self.v = 0.0
        self.y_prev = None
        self.k_aw = 0.0

    def rescale(self, u, scaled, d_ff=0.0):
        """指令 u 在限幅之后又被缩小为 scaled：反算到积分项，与限幅时相同."""
        self.i -= self.k_aw * (scaled - u)

    def update(self, y, d_ff=0.0, steps=1):
        if y is None:
            y = self.y_prev if self.y_prev is not None else 0.0
        if self.y_prev is None or steps > MAX_STEPS:
            self.y_prev, self.v, steps = y, 0.0, 1
        dt = steps * self.dt
        alpha = self.tau_d / (self.tau_d + dt)
        self.v = alpha * self.v + (1.0 - alpha) * (y - self.y_prev) / dt
        self.y_prev = y
        i_new = self.i + self.ki * dt * y
        u_raw = -(self.kp * y + i_new + self.kd * self.v) - d_ff
        u = clamp(u_raw, self.u_max)
        self.k_aw = min(1.0, dt * self.ki / self.kp) if self.anti_windup else 0.0
        self.i = i_new - self.k_aw * (u - u_raw)
        return u

    def get_state(self):
        return np.array([self.i, self.v, self.y_prev or 0.0])

    def set_state(self, x):
        self.i, self.v, self.y_prev = float(x[0]), float(x[1]), float(x[2])

    @property
    def disturbance(self):
        """积分项即折算到输入端的扰动估计."""
        return self.i


class DisturbanceObserver:
    """
    扩张状态观测器：估计 (e, v, d)，d 为折算到输入端的剩余扰动.

    gain 为固定增益 L（3 维，带宽参数化或稳态卡尔曼增益），也可以给出函数 gain(n)，返回
    间隔 n 拍时的增益；kalman 给出 (q, r0[, p0]) 时
    改用协方差递推（q 为每拍过程噪声方差的对角线，r0 为默认测量方差），这时允许某一拍
    没有测量（只预测）或测量方差逐次不同，用于低速率、带噪声的墙面相对测量。给出 p0 时
    表示保持开始时的偏差已知为 0（方差 p0），不用第一帧带噪声的测量做初值。
    """

    def __init__(self, model, gain=None, kalman=None):
        self.m = model
        self._gain = gain if callable(gain) or gain is None else (lambda n: gain)
        self._gains = {}
        self.kalman = kalman
        if (gain is None) == (kalman is None):
            raise ValueError('give either a fixed gain or Kalman covariances')
        self.reset()

    def reset(self, e=0.0, variance=None):
        """以偏差 e 初始化；卡尔曼形式下 variance 为 e 的方差（默认取测量方差 r0）."""
        self.x = np.array([e, 0.0, 0.0])
        if self.kalman is not None:
            r = self.kalman[1] if variance is None else variance
            self.P = np.diag([r, 1e-4, 1e-2])

    def predict(self, u):
        """用实际作用在对象上的输入 u（含已知扰动）推进一拍."""
        self.x = self.m.Aa @ self.x + self.m.Ba * u
        if self.kalman is not None:
            self.P = self.m.Aa @ self.P @ self.m.Aa.T + np.diag(self.kalman[0])

    def gain(self, steps=1):
        """间隔 steps 拍时的固定增益（按需计算并保存）."""
        if steps not in self._gains:
            self._gains[steps] = np.asarray(self._gain(steps), dtype=float)
        return self._gains[steps]

    def correct(self, y, r=None, steps=1):
        """用测量 y 修正；steps 为距上一次修正的拍数（卡尔曼形式由协方差体现，不用它）."""
        if self.kalman is None:
            self.x = self.x + self.gain(steps) * (y - self.x[0])
            return
        r = self.kalman[1] if r is None else r
        k = self.P[:, 0] / (self.P[0, 0] + r)
        self.x = self.x + k * (y - self.x[0])
        ikc = np.eye(3) - np.outer(k, self.m.C)
        self.P = ikc @ self.P @ ikc.T + r * np.outer(k, k)       # Joseph 形式

    def ahead(self, inputs):
        """按给定的未来输入序列向前预测，返回预测状态（不改变滤波器状态）."""
        x = self.x
        for u in inputs:
            x = self.m.Aa @ x + self.m.Ba * u
        return x


class AxisDOB:
    """
    基于扰动观测器的保持律 u = −k_p·ê − k_d·v̂ − d̂ − d_ff.

    delay_steps：测量到指令生效的整拍延迟；predict_ahead 为真时用延迟期间已下发的指令把
    估计预测到指令生效的时刻。观测器始终用限幅后的指令推进。gain 可以是函数（见
    DisturbanceObserver），给出不同测量间隔下的增益。
    """

    def __init__(self, model, kp, kd=0.0, gain=None, kalman=None, u_max=math.inf,
                 delay_steps=1, predict_ahead=True):
        self.m, self.kp, self.kd, self.u_max = model, kp, kd, u_max
        self.n = int(delay_steps)
        self.predict_ahead = predict_ahead
        self.obs = DisturbanceObserver(model, gain, kalman)
        self.reset()

    def reset(self):
        self.obs.reset()
        self.buf = [0.0] * (self.n + 1)     # 已下发的 (u + d_ff)：buf[0] 最旧
        self.started = False
        self.unseen = 0                     # 上一次修正之后没有测量的拍数

    def update(self, y, d_ff=0.0, r=None, steps=1):
        """
        一个控制周期，返回速度指令.

        y 为本拍的偏差测量（None 表示本拍没有测量），steps 为距上一次调用的拍数：其间最后
        一条指令一直有效。
        """
        if not self.started:
            if y is None:
                return clamp(-d_ff, self.u_max)
            kal = self.obs.kalman
            if kal is not None and len(kal) > 2:
                self.obs.reset(0.0, kal[2])
                self.obs.correct(y, r)
            else:
                self.obs.reset(y, r)
            self.started = True
        elif steps > MAX_STEPS and y is not None:
            # 空档太长：保留扰动估计，假定底盘在最后一条指令下已处于稳态
            d = self.disturbance
            self.obs.reset(y, r)
            self.obs.x[1:] = self.buf[-1] + d, d
            self.buf = self.buf[-1:] * (self.n + 1)
            self.unseen = 0
        else:
            self.obs.predict(self.buf[0])
            for _ in range(steps - 1):
                self.buf = self.buf[1:] + self.buf[-1:]
                self.obs.predict(self.buf[0])
            self.unseen += steps
            if y is not None:
                self.obs.correct(y, r, min(self.unseen, MAX_STEPS))
                self.unseen = 0
        x = self.obs.ahead(self.buf[1:]) if self.predict_ahead else self.obs.x
        u = clamp(-self.kp * x[0] - self.kd * x[1] - x[2] - d_ff, self.u_max)
        self.buf = self.buf[1:] + [u + d_ff]
        return u

    def rescale(self, u, scaled, d_ff=0.0):
        """指令 u 又被缩小为 scaled：观测器改用实际下发的指令推进."""
        self.buf[-1] = scaled + d_ff

    def get_state(self):
        return np.concatenate([self.obs.x, self.buf])

    def set_state(self, x):
        self.obs.x = np.array(x[:3], dtype=float)
        self.buf = [float(v) for v in x[3:]]
        self.started = True

    @property
    def disturbance(self):
        return float(self.obs.x[2])


def state_space(ctrl):
    """
    控制律在线性区（不限幅、每拍都有测量、d_ff = 0）的状态空间 (A, B, C, D)：y → u.

    直接对实现逐个状态分量求响应得到，分析用的模型与运行的代码因此是同一个。
    """
    u_max, ctrl.u_max = ctrl.u_max, math.inf
    n = len(ctrl.get_state())
    A, B, C = np.zeros((n, n)), np.zeros(n), np.zeros(n)
    try:
        for j in range(n + 1):
            x0, y = np.zeros(n), 0.0
            if j < n:
                x0[j] = 1.0
            else:
                y = 1.0
            ctrl.set_state(x0)
            u = ctrl.update(y)
            if j < n:
                A[:, j], C[j] = ctrl.get_state(), u
            else:
                B[:], D = ctrl.get_state(), u
    finally:
        ctrl.u_max = u_max
        ctrl.reset()
    return A, B, C, D


# ---------------------------------------------------------------------------
# 三轴保持控制器
# ---------------------------------------------------------------------------
MODES = ('p', 'pi', 'pid', 'dob', 'lqg')


class PlanarHold:
    """
    平面三轴 (x, y, ψ) 的定点保持控制器.

    update() 的输入是机体系下的偏差（当前位姿 − 保持点），输出速度指令 (v_x, v_y, ω)。
    mode：
      'p'    比例（k_p），与现有定点保持相同；
      'pi'   比例积分，默认按三重极点整定；
      'pid'  极点配置（pid_omega 默认 0.4·k_in，pid_zeta）；
      'dob'  扰动观测器，观测器带宽 observer_bandwidth（rad/s），反馈增益 k_p、k_d；
      'lqg'  扰动观测器取稳态卡尔曼增益（noise_ratio = σ_d / σ_y），反馈取 LQR（lqr_q、lqr_r）。
    friction_force（N）：轮地摩擦允许的总驱动力 μ·M·g；给出时三轴指令共同满足
    M·k_in·|u_xy| + I_z·k_in·|u_ψ| / lever ≤ friction_force（静止附近驱动力与速度指令成正比），
    超出时按比例缩小，观测器用缩小后的指令推进。这是各向同性近似：按辊子轴向传力，纯平移只能用到
    0.707·μ·M·g，切割时的力旋量所需的摩擦约被低估 12 %。None = 只有各轴的 limits。
    """

    def __init__(self, mode='p', dt=0.02, kp=(5.0, 5.0, 6.0), kd=(0.0, 0.0, 0.0),
                 limits=(0.1, 0.1, 0.5), k_in=(20.0, 20.0, 20.0), mass=30.5, inertia=0.92,
                 ki=None, pid_omega=None, pid_zeta=1.0, observer_bandwidth=40.0,
                 noise_ratio=0.5, lqr_q=None, lqr_r=1.0, delay_steps=1, predict_ahead=True,
                 anti_windup=True, kalman=None, friction_force=None, lever=0.386):
        if mode not in MODES:
            raise ValueError(f'unknown hold mode: {mode}')
        self.mode, self.dt = mode, dt
        self.kp, self.limits = tuple(kp), tuple(limits)
        self.k_in = tuple(k_in)
        self.inertia = (mass, mass, inertia)
        self.friction_force, self.lever = friction_force, lever
        self.axes = []
        for i in range(3):
            model = AxisModel(k_in[i], dt)
            if mode == 'p':
                ax = AxisP(kp[i], limits[i])
            elif mode == 'pi':
                p, k = pi_triple_pole(k_in[i]) if ki is None else (kp[i], ki[i])
                ax = AxisPID(p, k, 0.0, dt, limits[i], anti_windup=anti_windup)
            elif mode == 'pid':
                w = pid_omega[i] if pid_omega is not None else 0.4 * k_in[i]
                p, k, d = pid_pole_placement(k_in[i], w, pid_zeta)
                ax = AxisPID(p, k, d, dt, limits[i], anti_windup=anti_windup)
            elif mode == 'dob':
                kw = dict(kalman=kalman[i]) if kalman is not None else \
                    dict(gain=lambda n, k=k_in[i]:
                         bandwidth_gain(AxisModel(k, n * dt), observer_bandwidth))
                ax = AxisDOB(model, kp[i], kd[i], u_max=limits[i], delay_steps=delay_steps,
                             predict_ahead=predict_ahead, **kw)
            else:
                q = lqr_q[i] if lqr_q is not None else kp[i] ** 2
                p, d = lqr_gains(model, q, lqr_r)
                ax = AxisDOB(model, p, d, u_max=limits[i], delay_steps=delay_steps,
                             predict_ahead=predict_ahead,
                             gain=lambda n, k=k_in[i]: kalman_gain(
                                 AxisModel(k, n * dt), noise_ratio * math.sqrt(n), 1.0))
            self.axes.append(ax)

    def reset(self):
        for ax in self.axes:
            ax.reset()

    def feedforward(self, wrench):
        """已知外力 (F_x, F_y, M_z)（机体系）→ 折算到输入端的扰动 d_ff（每轴）."""
        if wrench is None:
            return (0.0, 0.0, 0.0)
        return tuple(w / (m * k) for w, m, k in zip(wrench, self.inertia, self.k_in))

    def update(self, dev, ff_wrench=None, variance=None, steps=1):
        """
        一个控制周期；steps 为距上一次调用的拍数（测量丢帧或较慢时大于 1）.

        dev：(e_x, e_y, e_ψ)，某一分量为 None 表示该轴本拍没有测量（仅 dob / lqg 的卡尔曼
        形式利用这一点，其余控制律沿用上一拍的值）；ff_wrench：由规划预知的外力；
        variance：各轴本拍测量的方差（仅卡尔曼形式）。
        """
        d_ff = self.feedforward(ff_wrench)
        out = []
        for i, ax in enumerate(self.axes):
            if isinstance(ax, AxisDOB) and variance is not None:
                out.append(ax.update(dev[i], d_ff[i], variance[i], steps=steps))
            else:
                out.append(ax.update(dev[i], d_ff[i], steps=steps))
        return self._within_friction(out, d_ff)

    def drive_demand(self, u):
        """速度指令 u 在静止附近要求的总驱动力（N，力矩按 lever 折算）."""
        f = [m * k * v for m, k, v in zip(self.inertia, self.k_in, u)]
        return math.hypot(f[0], f[1]) + abs(f[2]) / self.lever

    def _within_friction(self, u, d_ff):
        """按摩擦限制缩小三轴指令，并告知各轴控制律实际下发的值."""
        if self.friction_force is None:
            return tuple(u)
        demand = self.drive_demand(u)
        if demand <= self.friction_force:
            return tuple(u)
        s = self.friction_force / demand
        for ax, v, f in zip(self.axes, u, d_ff):
            ax.rescale(v, s * v, f)
        return tuple(s * v for v in u)

    def disturbance_estimate(self):
        """估计的外力 (F_x, F_y, M_z)（不含前馈部分）."""
        return tuple(ax.disturbance * m * k
                     for ax, m, k in zip(self.axes, self.inertia, self.k_in))
