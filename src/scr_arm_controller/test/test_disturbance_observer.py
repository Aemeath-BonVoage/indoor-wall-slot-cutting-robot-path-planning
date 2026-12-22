"""定点保持控制律单元测试：离散化、观测器极点、稳态与抗饱和、前馈、卡尔曼形式、丢帧."""
import math

import numpy as np
import pytest

from scr_arm_controller import disturbance_observer as do

T, K = 0.02, 20.0


def simulate(ctrl, d, n=600, k_true=K, delay=1, noise=None, measure_every=1, d_ff=0.0):
    """单轴闭环：输入端扰动 d(k)，测量延迟 delay 拍；返回 (偏差序列, 指令序列)."""
    m = do.AxisModel(k_true, T)
    x = np.zeros(2)
    ys = [0.0] * (delay + 1)
    es, us = [], []
    for k in range(n):
        dk = d(k) if callable(d) else d
        y = ys[0] + (noise[k] if noise is not None else 0.0)
        if measure_every > 1 and k % measure_every:
            y = None
        ff = d_ff(k) if callable(d_ff) else d_ff
        u = ctrl.update(y, ff) if ff else ctrl.update(y)
        x = m.A @ x + m.B * (u + dk)
        ys = ys[1:] + [x[0]]
        es.append(x[0])
        us.append(u)
    return np.array(es), np.array(us)


def make(mode, **kw):
    m = do.AxisModel(K, T)
    if mode == 'p':
        return do.AxisP(5.0, kw.get('u_max', math.inf))
    if mode == 'pi':
        return do.AxisPID(*do.pi_triple_pole(K), 0.0, T, **kw)
    if mode == 'pid':
        return do.AxisPID(*do.pid_pole_placement(K, 0.4 * K), T, **kw)
    return do.AxisDOB(m, 5.0, 0.0, gain=do.bandwidth_gain(m, 40.0), **kw)


def test_zoh_model_matches_continuous_integration():
    m = do.AxisModel(K, T)
    x = np.array([0.01, -0.02])
    u, d, h = 0.3, 0.1, 1e-5
    e, v = x
    for _ in range(int(round(T / h))):
        e, v = e + h * v, v + h * K * (u + d - v)
    assert m.A @ x + m.B * (u + d) == pytest.approx([e, v], abs=5e-5)
    assert m.Aa @ np.array([x[0], x[1], d]) + m.Ba * u == pytest.approx([e, v, d], abs=5e-5)


def test_observer_gain_places_poles():
    m = do.AxisModel(K, T)
    for poles in ([0.5, 0.5, 0.5], [0.6, 0.4 + 0.2j, 0.4 - 0.2j]):
        L = do.observer_gain(m, poles)
        eig = np.linalg.eigvals((np.eye(3) - np.outer(L, m.C)) @ m.Aa)
        assert np.poly(eig) == pytest.approx(np.real(np.poly(poles)), abs=1e-4)
    L = do.bandwidth_gain(m, 40.0)
    eig = np.linalg.eigvals((np.eye(3) - np.outer(L, m.C)) @ m.Aa)
    assert np.abs(eig) == pytest.approx([math.exp(-40.0 * T)] * 3, abs=5e-3)


def test_tuning_rules_give_the_designed_poles():
    kp, ki = do.pi_triple_pole(K)
    assert np.roots([1.0, K, K * kp, K * ki]) == pytest.approx([-K / 3] * 3, abs=1e-3)
    kp, ki, kd = do.pid_pole_placement(K, 8.0, 0.8)
    roots = sorted(np.roots([1.0, K * (1 + kd), K * kp, K * ki]), key=lambda z: z.imag)
    assert roots[1] == pytest.approx(-8.0)
    assert abs(roots[0]) == pytest.approx(8.0) and -roots[0].real / 8.0 == pytest.approx(0.8)


def test_steady_state_under_constant_disturbance():
    d = 0.05
    e, _ = simulate(make('p'), d)
    assert e[-1] == pytest.approx(d / 5.0, rel=1e-3)        # e_ss = d / k_p
    for mode in ('pi', 'pid', 'dob'):
        e, u = simulate(make(mode), d)
        assert abs(e[-1]) < 1e-6 and u[-1] == pytest.approx(-d, abs=1e-5), mode


def test_observer_estimates_the_disturbance_force():
    hold = do.PlanarHold('dob', dt=T, limits=(1.0, 1.0, 10.0))
    wrench = (12.0, -20.0, 5.0)
    d = hold.feedforward(wrench)
    assert d == pytest.approx((12.0 / (30.5 * K), -20.0 / (30.5 * K), 5.0 / (0.92 * K)))
    plants = [do.AxisModel(K, T) for _ in range(3)]
    xs = [np.zeros(2) for _ in range(3)]
    prev = (0.0, 0.0, 0.0)
    for _ in range(500):
        u = hold.update(prev)
        prev = tuple(x[0] for x in xs)
        xs = [m.A @ x + m.B * (ui + di) for m, x, ui, di in zip(plants, xs, u, d)]
    assert hold.disturbance_estimate() == pytest.approx(wrench, rel=1e-3)
    assert max(abs(x[0]) for x in xs) < 1e-6


@pytest.mark.parametrize('mode', ['pi', 'pid', 'dob'])
def test_state_space_matches_the_implementation(mode):
    ctrl = make(mode)
    A, B, C, D = do.state_space(ctrl)
    rng = np.random.default_rng(3)
    ys = rng.normal(0.0, 1e-3, 80)
    ctrl.reset()
    ctrl.set_state(np.zeros(len(A)))
    x = np.zeros(len(A))
    for y in ys:
        assert ctrl.update(y) == pytest.approx(float(C @ x + D * y), abs=1e-12)
        x = A @ x + B * y


@pytest.mark.parametrize('mode', ['p', 'pi', 'pid', 'dob'])
@pytest.mark.parametrize('ratio', [0.5, 1.0, 2.0])
def test_stable_with_delay_and_gain_mismatch(mode, ratio):
    e, _ = simulate(make(mode), lambda k: 0.05 if k >= 10 else 0.0, n=1500, k_true=K * ratio)
    assert np.all(np.isfinite(e))
    # 比例保持收敛到 d / k_p，其余收敛到 0
    assert e[-1] == pytest.approx(0.05 / 5.0 if mode == 'p' else 0.0, abs=1e-5)
    assert np.ptp(e[-200:]) < 1e-5


def test_dob_rejects_a_step_faster_than_pid_and_pi():
    peak = {m: np.abs(simulate(make(m), 0.05)[0]).max() for m in ('p', 'pi', 'pid', 'dob')}
    assert peak['dob'] < peak['pid'] < peak['pi'] < peak['p'] * 1.01


def test_anti_windup():
    # 扰动超过限幅 8 s 后消失：无抗饱和的 PI 积分累积，释放后回到 1 mm 内明显更慢
    def d(k):
        return 0.3 if 50 <= k < 450 else 0.0

    def recovery(ctrl):
        e, u = simulate(ctrl, d, n=3000)
        assert np.abs(u).max() <= 0.2 + 1e-12
        over = np.where(np.abs(e[450:]) > 1e-3)[0]
        return (over[-1] + 1) * T if len(over) else 0.0
    t_none = recovery(make('pi', u_max=0.2, anti_windup=False))
    t_aw = recovery(make('pi', u_max=0.2))
    t_dob = recovery(make('dob', u_max=0.2))
    assert t_aw < 0.5 * t_none and t_dob < 0.5 * t_none
    # 限幅期间观测器仍给出正确的扰动估计
    ctrl = make('dob', u_max=0.2)
    simulate(ctrl, 0.3, n=400)
    assert ctrl.disturbance == pytest.approx(0.3, rel=1e-3)


def test_feedforward_cancels_a_known_disturbance():
    def d(k):
        return 0.05 if k >= 50 else 0.0
    plain = np.abs(simulate(make('dob'), d)[0]).max()
    ctrl = make('dob')
    exact = np.abs(simulate(ctrl, d, d_ff=d)[0]).max()
    assert exact < 1e-9 and abs(ctrl.disturbance) < 1e-9
    # 前馈低估 30 %：观测器只需补上剩余部分，瞬态按比例减小
    ctrl = make('dob')
    part = np.abs(simulate(ctrl, d, d_ff=lambda k: 0.7 * d(k))[0]).max()
    assert part == pytest.approx(0.3 * plain, rel=0.05)
    assert ctrl.disturbance == pytest.approx(0.015, rel=1e-3)


def test_kalman_form_with_slow_noisy_measurements():
    m = do.AxisModel(50.0, T)
    sigma = 1.3e-3
    ctrl = do.AxisDOB(m, 2.0, 0.0, kalman=((0.0, (2e-4) ** 2, (3.5e-4) ** 2), sigma ** 2))
    rng = np.random.default_rng(1)
    noise = rng.normal(0.0, sigma, 3000)
    e, _ = simulate(ctrl, 0.003, n=3000, k_true=50.0, noise=noise, measure_every=5)
    assert abs(np.mean(e[-2000:])) < 3e-4            # 无稳态偏差（P 保持时为 d / k_p = 1.5 mm）
    assert np.std(e[-2000:]) < 0.6 * sigma           # 偏差的抖动小于单帧测量噪声
    assert ctrl.disturbance == pytest.approx(0.003, abs=1e-3)
    # 协方差保持对称正定
    assert np.allclose(ctrl.obs.P, ctrl.obs.P.T) and np.all(np.linalg.eigvalsh(ctrl.obs.P) > 0)


def test_lqr_lqi_and_kalman_designs():
    m = do.AxisModel(K, T)
    kp, kd = do.lqr_gains(m, 25.0, 1.0)
    assert kp > 0 and kd > 0
    assert np.abs(np.linalg.eigvals(m.A - np.outer(m.B, [kp, kd]))).max() < 1.0
    # 连续时间极限：k_p → sqrt(q / r)
    assert kp == pytest.approx(5.0, rel=0.06)
    kp, ki, kd = do.lqi_gains(m, 2500.0, 100.0, 1.0)
    assert min(kp, ki, kd) > 0
    L = do.kalman_gain(m, 2.0, 1.0)
    assert np.abs(np.linalg.eigvals((np.eye(3) - np.outer(L, m.C)) @ m.Aa)).max() < 1.0
    # 扰动噪声越大（越不信任模型），增益越高
    assert do.kalman_gain(m, 8.0, 1.0)[2] > L[2] > do.kalman_gain(m, 0.5, 1.0)[2]


def test_planar_hold_p_mode_is_the_existing_law():
    hold = do.PlanarHold('p')
    dev = (0.004, -0.03, 0.2)
    assert hold.update(dev) == pytest.approx((-0.02, 0.1, -0.5))     # −5·e、−6·e 并限幅
    assert hold.disturbance_estimate() == (0.0, 0.0, 0.0)


def test_planar_hold_modes_and_errors():
    for mode in do.MODES:
        hold = do.PlanarHold(mode)
        out = hold.update((1e-3, -1e-3, 1e-3))
        assert len(out) == 3 and all(math.isfinite(v) for v in out)
        hold.reset()
    with pytest.raises(ValueError):
        do.PlanarHold('mpc')
    with pytest.raises(ValueError):
        do.DisturbanceObserver(do.AxisModel(K, T))


def _hold(mode, seen, wrench=lambda k: (0.0, 0.0, 0.0), n=900, one_period_per_frame=False):
    """
    三轴底盘（一阶速度环、一拍延迟）的定点保持，只有 seen(k) 为真的拍收到里程计.

    返回各拍的 (e_x, e_y, e_ψ)；one_period_per_frame：不论间隔多长都按一拍计算。
    """
    hold = do.PlanarHold(mode, dt=T, limits=(0.25, 0.25, 4.0))
    m = do.AxisModel(K, T)
    x, cmd, sent, last, trace = np.zeros((3, 2)), np.zeros(3), np.zeros(3), None, []
    for k in range(n):
        if seen(k):
            steps = 1 if last is None or one_period_per_frame else k - last
            sent, last = np.array(hold.update(tuple(x[:, 0]), steps=steps)), k
        d = np.array(wrench(k)) / (np.array(hold.inertia) * K)
        for i in range(3):
            x[i] = m.A @ x[i] + m.B * (cmd[i] + d[i])
        cmd = sent
        trace.append(x[:, 0].copy())
    return np.array(trace)


@pytest.mark.parametrize('mode, every', [
    (m, n) for m in ('pi', 'pid', 'dob', 'lqg') for n in ((2, 5) if m == 'pid' else (2, 5, 10))])
def test_hold_on_slow_odometry_removes_a_constant_disturbance(mode, every):
    dev = _hold(mode, lambda k: k % every == 0, lambda k: (10.0, -10.0, 2.0))
    proportional = _hold('p', lambda k: True, lambda k: (10.0, -10.0, 2.0))[-1]
    assert np.abs(proportional[2]) > math.radians(0.9)       # 只用比例项时的稳态偏差
    assert np.max(np.abs(dev[-100:, :2])) < 1e-5
    assert np.max(np.abs(dev[-100:, 2])) < 1e-4
    assert np.max(np.abs(dev[:, 2])) < math.radians(4.0)


def test_one_period_per_frame_oscillates_on_slow_odometry():
    slow = dict(seen=lambda k: k % 5 == 0, wrench=lambda k: (0.0, 0.0, 2.0 * (k < 300)))
    wrong, right = _hold('dob', one_period_per_frame=True, **slow), _hold('dob', **slow)
    assert np.max(np.abs(wrong[-100:, 2])) > math.radians(2.0)
    assert np.max(np.abs(right[-100:, 2])) < math.radians(0.01)


@pytest.mark.parametrize('dropped', [0.3, 0.5, 0.8])
def test_lost_frames_leave_no_offset_after_the_load_changes(dropped):
    rng = np.random.default_rng(4)
    keep = rng.random(900) >= dropped

    def wrench(k):                       # 外力在 4 s 与 8 s 变号，10 s 后消失
        return (0.0, 0.0, 0.0) if k >= 500 else tuple(
            f * (-1.0 if 200 <= k < 400 else 1.0) for f in (-5.0, 8.0, 1.5))
    dev = _hold('dob', lambda k: bool(keep[k]), wrench)
    full = _hold('dob', lambda k: True, wrench)
    assert np.max(np.abs(dev[-100:])) < 1e-5
    assert np.max(np.abs(dev[:, 2])) < 5.0 * np.max(np.abs(full[:, 2]))


def test_gap_longer_than_the_limit_keeps_the_disturbance_estimate():
    gap = range(300, 300 + 2 * do.MAX_STEPS)
    dev = _hold('dob', lambda k: k not in gap, lambda k: (10.0, -10.0, 2.0))
    assert np.max(np.abs(dev[290:, 2])) < math.radians(0.01)
    assert np.max(np.abs(dev[290:, :2])) < 1e-5


@pytest.mark.parametrize('friction', [None, 60.0])
@pytest.mark.parametrize('ff', [(0.0, 0.0, 0.0), (6.0, -4.0, 1.0)])
def test_observer_reproduces_the_plant_over_irregular_intervals(friction, ff):
    """模型准确、外力恰好等于前馈时，不论间隔多长、指令是否被摩擦限幅，预测都等于下一次测量."""
    hold = do.PlanarHold('dob', dt=T, limits=(0.25, 0.25, 4.0), friction_force=friction)
    m, x, d = do.AxisModel(K, T), np.zeros((3, 2)), np.array(hold.feedforward(ff))
    x[:, 0] = (0.02, -0.01, 0.1)
    old = new = -d                       # 指令晚一拍生效：间隔内第一拍仍是上一条指令
    last = 1
    for n in (1, 3, 1, 7, 1, 2, 10, 1, 5):
        u = np.array(hold.update(tuple(x[:, 0]), ff, steps=last))
        for i, ax in enumerate(hold.axes):
            assert ax.obs.x == pytest.approx([x[i, 0], x[i, 1], 0.0], abs=1e-9)
        old, new, last = new, u, n
        for j in range(n):
            for i in range(3):
                x[i] = m.A @ x[i] + m.B * ((old if j == 0 else new)[i] + d[i])


@pytest.mark.parametrize('delay', [1, 2])
def test_state_after_a_gap_longer_than_the_limit(delay):
    """扰动估计不变，速度取最后一条指令下的稳态值，更早的指令不再使用."""
    m = do.AxisModel(K, T)
    ax = do.AxisDOB(m, 5.0, gain=do.bandwidth_gain(m, 40.0), delay_steps=delay)
    for y in (0.010, 0.012, 0.013, 0.013):
        ax.update(y)
    d, last = ax.disturbance, ax.buf[-1]
    assert abs(d) > 1e-3
    u = ax.update(0.02, steps=do.MAX_STEPS + 1)
    assert list(ax.obs.x) == pytest.approx([0.02, last + d, d])
    assert ax.buf == pytest.approx([last] * delay + [u])


@pytest.mark.parametrize('steps', [1, 5])
def test_pid_derivative_uses_the_elapsed_time(steps):
    ax = do.AxisPID(5.0, 0.0, 1.0, T)
    for k in range(200):
        ax.update(0.03 * k * steps * T, steps=steps)
    assert ax.v == pytest.approx(0.03, rel=1e-3)
    ax.update(0.5, steps=do.MAX_STEPS + 1)      # 空档太长：两次测量之差不再当作速度
    assert ax.v == 0.0


@pytest.mark.parametrize('mode', do.MODES)
def test_friction_limit_applies_in_every_mode(mode):
    limit = 0.3 * 30.5 * 9.81
    hold = do.PlanarHold(mode, dt=T, limits=(0.25, 0.25, 4.0), friction_force=limit)
    assert hold.drive_demand(hold.update((0.02, -0.01, 0.4))) == pytest.approx(limit)


def test_gain_is_retuned_for_the_interval():
    m, ax = do.AxisModel(K, T), do.PlanarHold('dob', dt=T).axes[0]
    for n in (1, 2, 5, 10):
        eig = np.linalg.eigvals((np.eye(3) - np.outer(ax.obs.gain(n), m.C))
                                @ np.linalg.matrix_power(m.Aa, n))
        assert np.poly(eig) == pytest.approx(np.poly([math.exp(-40.0 * n * T)] * 3), abs=1e-4)


def test_shared_friction_limit_scales_all_axes_and_the_observer_input():
    limit = 0.3 * 30.5 * 9.81
    hold = do.PlanarHold('dob', dt=T, limits=(0.25, 0.25, 4.0), friction_force=limit)
    free = do.PlanarHold('dob', dt=T, limits=(0.25, 0.25, 4.0))
    dev = (0.02, -0.01, 0.4)
    u, u0 = hold.update(dev), free.update(dev)
    assert free.drive_demand(u0) > limit
    assert hold.drive_demand(u) == pytest.approx(limit)
    ratio = [a / b for a, b in zip(u, u0)]
    assert ratio == pytest.approx([ratio[0]] * 3)          # 方向不变，只按比例缩小
    assert [ax.buf[-1] for ax in hold.axes] == pytest.approx(list(u))
    small = (0.001, 0.0, 0.01)
    hold.reset()
    free.reset()
    assert hold.update(small) == pytest.approx(free.update(small))


def test_friction_limited_hold_recovers_from_a_large_moment():
    """力矩在摩擦限制之内时稳态无偏差；指令受限期间观测器用实际指令推进，不积分饱和."""
    limit = 0.3 * 30.5 * 9.81
    hold = do.PlanarHold('dob', dt=T, limits=(0.25, 0.25, 4.0), friction_force=limit)
    m, d, x, u_prev = do.AxisModel(20.0, T), 20.0 / (0.92 * 20.0), np.zeros(2), 0.0
    a = math.exp(-m.k_in * T)
    for _ in range(800):
        u = hold.update((0.0, 0.0, float(x[0])))[2]
        v_in = u_prev + d
        x = np.array([x[0] + v_in * T + (x[1] - v_in) * (1 - a) / m.k_in,
                      v_in + (x[1] - v_in) * a])
        u_prev = u
    assert abs(x[0]) < math.radians(0.02)


@pytest.mark.parametrize('mode', ['pi', 'pid', 'dob'])
def test_overload_beyond_the_friction_limit_does_not_wind_up(mode):
    """外力矩短时超过摩擦上限：过载结束后底盘回到保持点，不被积分项推到另一侧很远."""
    limit, lever, h = 0.3 * 30.5 * 9.81, 0.386, 1e-3
    hold = do.PlanarHold(mode, dt=T, limits=(0.25, 0.25, 4.0), friction_force=limit, lever=lever)
    inertia, yaw, rate, u, sent, trace = 0.92, 0.0, 0.0, 0.0, 0.0, []
    for k in range(5000):
        if k % 20 == 0:                                 # 50 Hz，指令延迟一拍生效
            u, sent = sent, hold.update((0.0, 0.0, yaw))[2]
        drive = do.clamp(inertia * K * (u - rate), limit * lever)
        load = 0.0 if k < 200 else (45.0 if 1500 <= k < 1800 else 15.0)
        rate += h * (drive + load) / inertia
        yaw += h * rate
        trace.append(yaw)
    peak, after = max(trace[1500:2500]), min(trace[1800:])
    assert peak > math.radians(5.0)                     # 过载确实超出了摩擦上限
    assert after > -0.25 * peak
    assert abs(trace[-1]) < math.radians(0.2)
