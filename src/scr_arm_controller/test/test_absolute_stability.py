"""
饱和与延迟同时存在时的绝对稳定性：精对位控制律与带限幅的观测器定点保持.

回路写成线性环节 L(z) 与扇区 (0, K] 内的静态非线性的反馈；L 在 z = 1 处有一个单极点。离散
圆判据（Tsypkin）：min Re L(e^{jωT}) > −1/K 且线性闭环稳定 ⇒ 全局渐近稳定。L 由运行时的
控制律逐状态求响应得到。

断言的数值来自 docs/experiments：精对位见 fine_alignment/README.md 第 2.4 节；墙外的定点保持为
cutting_force/README.md 第 12.5 节的“设计模型”两行。切割中的定点保持在这里用简化对象（一拍
延迟、刚性机械臂、不含编码器的速度低通），数值与 12.5 节的表略有不同，不能用来核对该表；该表
所用的线性模型由最后一组测试与非线性仿真模型的数值线性化对照。
"""
import importlib.util
import math
import os

import numpy as np
import pytest

from scr_arm_controller import cutting_force as cf
from scr_arm_controller import disturbance_observer as do
from scr_arm_controller.docking_control import sqrt_controller

T, K_IN = 0.02, 20.0        # 定点保持：50 Hz，底盘速度环增益 20 /s
KP_LAT, KP_YAW = 5.0, 6.0   # base_hold.py 的默认增益
OMEGA_O = 40.0
TAU_BASE = 0.05             # 精对位的底盘速度环滞后
PLANT_SIM = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'docs',
                         'experiments', 'cutting_force', 'plant_sim.py')


def zoh(A, B, h):
    """零阶保持离散化（矩阵指数的缩放 + 平方）."""
    n, m = B.shape
    Z = np.zeros((n + m, n + m))
    Z[:n, :n], Z[:n, n:] = A * h, B * h
    F, term = np.eye(n + m), np.eye(n + m)
    for i in range(1, 16):
        term = term @ (Z / 2 ** 12) / i
        F = F + term
    for _ in range(12):
        F = F @ F
    return F[:n, :n], F[:n, n:]


def min_real(A, B, C, dt):
    """频率响应实部的最小值：min Re C(e^{jωT}I − A)⁻¹B，0 < ω ≤ π/T."""
    w = np.concatenate([np.logspace(-3, 0, 60), np.linspace(1.0, math.pi / dt, 1500)])
    n = len(A)
    Z = np.exp(1j * w * dt)[:, None, None] * np.eye(n) - A
    return float((np.linalg.solve(Z, np.broadcast_to(B[:, None], (len(w), n, 1)))[:, :, 0]
                  @ C).real.min())


def radius(A, B, C, K=1.0):
    """非线性换成增益 K 时闭环的最大特征值模."""
    return max(abs(np.linalg.eigvals(A - K * np.outer(B, C))))


def docking_loop(dt, exact=True):
    """积分器 + 速度环滞后 + 一拍指令延迟；exact = False 为 e⁺ = e + T·v 的近似."""
    a = math.exp(-dt / TAU_BASE)
    g = TAU_BASE * (1.0 - a) if exact else dt
    A = np.array([[1.0, g, dt - g], [0.0, a, 1.0 - a], [0.0, 0.0, 0.0]])
    return A, np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0])


def hold_loop(kp, k_true=K_IN, slope=0.0, tau=0.25):
    """
    在限幅处断开的观测器定点保持（一拍延迟）：输入为 −sat(·)，输出为 −u.

    slope：切削过程的阻尼（折算到加速度，1/s）；刀片速度经 tau 的低通后产生阻力。
    """
    Ac = np.array([[0.0, 1.0, 0.0], [0.0, -k_true, slope], [0.0, -1.0 / tau, -1.0 / tau]])
    Ap, Bp = zoh(Ac, np.array([[0.0], [k_true], [0.0]]), T)
    model = do.AxisModel(K_IN, T)
    ctrl = do.AxisDOB(model, kp, gain=do.bandwidth_gain(model, OMEGA_O), delay_steps=1)
    a, b, c, d = do.state_space(ctrl)
    a[-1], b[-1] = 0.0, 0.0         # 缓冲的最新一格由限幅后的指令写入
    n = 3 + len(a)
    A, B, C = np.zeros((n, n)), np.zeros(n), np.zeros(n)
    A[:3, :3], A[:3, -1] = Ap, Bp[:, 0]     # 对象受上一拍的指令作用
    A[3:, 3:], A[3:, 0] = a, b
    B[-1] = 1.0
    C[3:], C[0] = c, d
    return A, B, -C


def yaw_process_slope(feed):
    """横槽切削的偏航过程阻尼：(dM_z/dv)·x_c / I_z（1/s）."""
    pf, blade, h = cf.Platform(), cf.BladeParams(), 1e-3 * feed
    mz = [cf.cut_wrench(blade, pf, cf.SLOT_DEPTH, v, 'horizontal').mz
          for v in (feed - h, feed + h)]
    x_c = pf.standoff + cf.SLOT_DEPTH - blade.radius
    return abs(mz[1] - mz[0]) / (2.0 * h) * x_c / pf.inertia_z


def test_docking_law_stays_in_the_sector():
    k, a, v_max = 2.0, 0.15, 0.15
    e = np.linspace(1e-4, 2.0, 4000)
    v = np.array([min(sqrt_controller(x, k, a), v_max) for x in e])
    assert np.all(v > 0.0) and np.all(v / e <= k + 1e-9)        # 扇区 (0, k]
    dv = np.diff(v) / np.diff(e)
    assert np.all(dv >= -1e-9) and np.all(dv <= k + 1e-6)       # 单调，斜率不超过 k


@pytest.mark.parametrize('dt, exact, bound', [
    (0.05, True, 8.00), (0.10, True, 5.00), (0.05, False, 6.49), (0.10, False, 3.76)])
def test_docking_sector_bound_covers_the_gain(dt, exact, bound):
    A, B, C = docking_loop(dt, exact)
    assert -1.0 / min_real(A, B, C, dt) == pytest.approx(bound, abs=0.01)
    assert bound > 2.0 and radius(A, B, C, 2.0) < 1.0


def test_docking_loop_tolerates_a_varying_period():
    """
    周期在运行中变化（第 2.4 节“周期变化”）.

    线性区：12–260 ms 之间的每个周期都使同一个二次型减小，所以任意变化的周期序列都收敛。饱和时没有
    证明，这里只检验随机的周期序列：由远处出发，运行时的控制律都收敛到零。
    """
    P = np.array([[1.0, 0.0606, 0.2082], [0.0606, 0.0072, 0.0132], [0.2082, 0.0132, 0.0885]])
    R = np.linalg.cholesky(P).T
    for dt in np.arange(0.012, 0.2605, 0.002):
        A, B, C = docking_loop(dt)
        assert np.linalg.norm(R @ (A - 2.0 * np.outer(B, C)) @ np.linalg.inv(R), 2) < 1.0, dt
    rng = np.random.default_rng(3)
    loops = [docking_loop(dt) for dt in (0.02, 0.05, 0.07, 0.12, 0.23)]
    for _ in range(50):
        x = np.array([rng.uniform(-1.0, 1.0), 0.0, 0.0])
        for i in rng.integers(len(loops), size=400):
            A, B, _ = loops[i]
            v = math.copysign(min(abs(sqrt_controller(x[0], 2.0, 0.15)), 0.15), x[0])
            x = A @ x - B * v
        assert abs(x[0]) < 1e-6


@pytest.mark.parametrize('kp, ratio, expected', [
    (KP_YAW, 0.5, -0.712), (KP_YAW, 1.0, -0.360), (KP_YAW, 2.0, -0.336), (KP_YAW, 4.0, -0.527),
    (KP_LAT, 0.5, -0.634), (KP_LAT, 1.0, -0.300), (KP_LAT, 2.0, -0.314), (KP_LAT, 4.0, -0.500)])
def test_saturated_hold_out_of_the_cut(kp, ratio, expected):
    A, B, C = hold_loop(kp, K_IN * ratio)
    # 过程状态 vf 没有接入回路；z = 1 处只有位置积分器一个极点（扰动状态不在回路里）
    assert np.sum(np.abs(np.linalg.eigvals(A)) > 1.0 - 1e-6) == 1
    assert min_real(A, B, C, T) == pytest.approx(expected, abs=0.005)
    assert radius(A, B, C) < 1.0


def test_criterion_is_only_sufficient_for_a_weak_velocity_loop():
    A, B, C = hold_loop(KP_YAW, 0.25 * K_IN)
    assert min_real(A, B, C, T) == pytest.approx(-1.26, abs=0.01)       # 判据不通过
    assert radius(A, B, C) < 1.0                                        # 但线性闭环稳定


@pytest.mark.parametrize('feed, expected', [(0.0055, -0.956), (0.0088, -0.950)])
def test_saturated_hold_in_the_cut_passes_by_a_few_percent(feed, expected):
    """简化对象：说明余量只有几个百分点，不对应 README 表中的数值."""
    slope = yaw_process_slope(feed)
    assert slope / K_IN > 45.0          # 过程阻尼远大于速度环自身的阻尼
    A, B, C = hold_loop(KP_YAW, slope=slope)
    assert min_real(A, B, C, T) == pytest.approx(expected, abs=0.005)
    assert radius(A, B, C) < 1.0


@pytest.mark.parametrize('load', [0.0, 0.9])
def test_saturated_hold_recovers_from_large_deviations(load):
    """带限幅的运行时控制律从远超线性区的偏差出发，在 90 % 限幅的常值扰动下仍收敛."""
    u_max, model = 0.5, do.AxisModel(K_IN, T)
    for e0 in (1.0, -2.0):
        ctrl = do.AxisDOB(model, KP_YAW, gain=do.bandwidth_gain(model, OMEGA_O), u_max=u_max)
        x, y, saturated = np.array([e0, 0.0]), e0, 0
        for _ in range(6000):
            u = ctrl.update(y)
            y = x[0]                    # 测量延迟一拍
            x = model.A @ x + model.B * (u + load * u_max)
            saturated += abs(u) >= u_max - 1e-12
        assert saturated > 50 and abs(x[0]) < 1e-6
        assert ctrl.disturbance == pytest.approx(load * u_max, abs=1e-6)


@pytest.fixture(scope='module')
def plant_sim():
    """离线模型 docs/experiments/cutting_force/plant_sim.py（只有源码树中才有）."""
    if not os.path.isfile(PLANT_SIM):
        pytest.skip('docs/ is not in this tree')
    spec = importlib.util.spec_from_file_location('plant_sim', PLANT_SIM)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def loop_gap(model, reference, hz=(0.5, 1.0, 2.0, 5.0, 10.0, 15.0)):
    """两个回路在各频率处 L 的最大相对偏差."""
    w = 2.0 * math.pi * np.array(hz)
    return float(np.abs(model.frequency(w)[0] / reference.frequency(w)[0] - 1.0).max())


@pytest.mark.parametrize('feed', [None, 0.0055, 0.0088])
def test_linear_hold_loop_matches_the_simulated_plant(plant_sim, feed):
    """第 12.3、12.5 节的线性模型与 ForcePlant + CoupledCut 的数值线性化相差 5 % 以内."""
    reference = plant_sim.NumericLoop('DOB', feed=feed)
    assert reference.residual < 1e-10
    model = plant_sim.HoldLoop('DOB', feed=feed)
    assert loop_gap(model, reference) < 0.05
    fast, ref = (next(m for m in plant_sim.modes(x.poles()) if m[0] > 5.0)
                 for x in (model, reference))
    assert fast[0] == pytest.approx(ref[0], rel=0.03)
    assert fast[1] == pytest.approx(ref[1], abs=0.004)
    # 把真实位姿当作测量（漏掉编码器的速度低通）时偏差超过 30 %，这一检查能发现它
    model.C = np.eye(2, len(model.A))
    assert loop_gap(model, reference) > 0.3


def test_linear_hold_loop_converges_to_the_simulated_plant(plant_sim):
    """积分步长由 1 ms 减到 0.1 ms，偏差随之减小到 1 % 以内：差别来自步长，不是漏项."""
    model = plant_sim.HoldLoop('DOB', feed=0.0055)
    coarse, fine = (loop_gap(model, plant_sim.NumericLoop('DOB', feed=0.0055, dt=dt))
                    for dt in (1e-3, 1e-4))
    assert fine < 0.01 < coarse


def test_low_velocity_loop_gain_is_linearly_unstable_in_the_cut(plant_sim):
    """速度环增益减半时，切割中的线性回路自身不稳定（第 12.5 节）；标称增益时稳定."""
    kw = dict(feed=0.0055)
    assert max(abs(plant_sim.HoldLoop('DOB', **kw).poles())) < 1.0
    weak = dict(kw, k_in=0.5 * K_IN)
    assert max(abs(plant_sim.HoldLoop('DOB', **weak).poles())) > 1.0
    damping = next(m[1] for m in plant_sim.modes(plant_sim.NumericLoop('DOB', **weak).poles())
                   if m[0] > 5.0)
    assert damping < 0.0
