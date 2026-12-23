#!/usr/bin/env python3
"""
饱和与延迟同时存在时的绝对稳定性：精对位控制律与带限幅的观测器定点保持（不需要 ROS）.

  python3 docs/experiments/fine_alignment/absolute_stability.py

两个回路都写成“线性环节 + 静态非线性”的反馈（Lur'e 形式）::

    x⁺ = A·x − B·φ(y),   y = C·x,   L(z) = C(zI − A)⁻¹B

非线性 φ 不随时间变化，满足 0 < φ(y)/y ≤ K（扇区 (0, K]）。A 在单位圆上只有 z = 1 处的单极点
（位置积分器，留数为正），其余特征值都在单位圆内。离散圆判据（Tsypkin 判据）：若

    Re L(e^{jωT}) + 1/K > 0，  0 < ω ≤ π/T（含 ω → 0 的极限）                      (1)

且 φ(y) = K·y 时闭环稳定，则原点全局渐近稳定。证明是构造二次型 V = xᵀP·x：由离散 KYP 引理，
(1) 等价于存在 P 使 ΔV ≤ −2φ(y)·(y − φ(y)/K)；(A, C) 能观且线性闭环稳定保证 P > 0。(1) 是严格
不等式，可以换成略大的 K，这时右端只在 y = 0 处为零；ΔV ≡ 0 即 y ≡ 0，由能观性 x ≡ 0。
z = 1 处的极点只使 L 的虚部趋于无穷，实部的极限有限，不影响这一论证。lyapunov_matrix() 解
Riccati 方程得到 P，check() 验证上面的矩阵不等式，作为独立于频率扫描的检查。

φ 时不变、单调且斜率不超过 K 时可以用 Jury–Lee 判据，V 中加入 q·∫φ，条件放宽为

    Re[(1 + q(z − 1))·L(z)] + 1/K − (max(q, 0)·K/2)·|(z − 1)·L(z)|² > 0            (2)

以上各式假设周期固定。周期在运行中变化时，精对位回路的线性区另用共同的二次型检查：
varying_period() 对每个周期 T 计算同一个 V = xᵀP·x 在一拍内的最大比值，小于 1 即任意变化的周期序列
都收敛；饱和区没有包含在内。

输出：absolute_stability.csv、varying_period.csv、fig_absolute_stability.png / .pdf。
"""
import csv
import math
import os
import sys

os.environ.setdefault('OMP_NUM_THREADS', '1')       # 矩阵很小，多线程 BLAS 只会更慢
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cutting_force'))
sys.path.insert(0, os.path.join(HERE, '..', '..'))

import plant_sim as ps  # noqa: E402
from plant_sim import do  # noqa: E402

DOCK_TAU = 0.05         # s，底盘速度环一阶滞后（与 analysis.py 相同）
DOCK_K = 2.0            # 1/s，alignment.k_lin / k_ang
KP = {'y': ps.KP[1], 'psi': ps.KP[2]}
Q_GRID = np.concatenate([[0.0], np.logspace(-2, 2, 81), -np.logspace(-2, 2, 81)])


def frequencies(T, n=6000):
    """(0, π/T] 上的频率（rad/s）：低端对数、高端线性."""
    top = math.pi / T
    return np.unique(np.concatenate([np.logspace(-3, math.log10(top), n),
                                     np.linspace(top / n, top, n)]))


def docking_loop(T, tau=DOCK_TAU, exact=True):
    """
    精对位单通道：积分器 + 速度环一阶滞后 + 一拍指令延迟；输入为 −φ(e)，输出为偏差 e.

    exact = True 为零阶保持的精确离散化；False 为 README 第 2.4 节所用的近似 e⁺ = e + T·v。
    """
    a = math.exp(-T / tau)
    g = tau * (1.0 - a) if exact else T
    h = T - g if exact else 0.0
    A = np.array([[1.0, g, h], [0.0, a, 1.0 - a], [0.0, 0.0, 0.0]])
    return A, np.array([[0.0], [0.0], [1.0]]), np.array([[1.0, 0.0, 0.0]])


def hold_loop(axes=('psi',), dead_time=ps.DEAD_TIME, nominal=False, **plant):
    """
    观测器定点保持在限幅处断开的线性部分：输入为限幅后的指令（取负号），输出为 −u.

    观测器用限幅后的指令推进，所以断开点之后的线性部分同时包含对象与观测器；扰动状态的积分
    环节因此不出现在回路中，z = 1 处只剩对象自身的位置积分。nominal = True 时对象取设计模型
    （AxisModel，一拍延迟）；否则取 plant_sim.linear_plant（速度滤波、机械臂、切削过程），
    偏差取里程计的读数（plant_sim.measurement）。
    """
    idx = [('y', 'psi').index(a) for a in axes]
    m = len(axes)
    if nominal:
        model = do.AxisModel(plant.get('k_in', ps.K_IN), ps.T)
        Ap, B1 = np.kron(np.eye(m), model.A), np.kron(np.eye(m), model.B[:, None])
        B2, C = np.zeros_like(B1), np.eye(2 * m)[::2]
    else:
        # 单轴分析时固定另一个自由度；只保留与回路有关的状态
        A, B, _ = ps.linear_plant(lateral='y' in axes, yaw='psi' in axes, **plant)
        used = {'q', 'qd', 'qi'} | ({'vf'} if plant.get('feed') is not None else set())
        for a in axes:
            used |= {'y': {'y', 'vy', 'vy_f'}, 'psi': {'psi', 'w', 'w_f'}}[a]
        keep = [i for i, x in enumerate(ps.LIN_STATES) if x in used]
        A, B = A[np.ix_(keep, keep)], B[np.ix_(keep, idx)]
        A1, B_old = ps.zoh(A, B, dead_time)
        A2, B2 = ps.zoh(A, B, ps.T - dead_time)
        Ap, B1 = A2 @ A1, A2 @ B_old
        C = ps.measurement([ps.LIN_STATES[i] for i in keep])[idx]      # 里程计，含速度低通
    # 状态：对象、各轴观测器 (ê, v̂, d̂, 指令缓冲 × 2)；缓冲的最新一格就是上一拍的指令
    n = len(Ap)
    N = n + 5 * m
    F, G, H = np.zeros((N, N)), np.zeros((N, m)), np.zeros((m, N))
    F[:n, :n], G[:n] = Ap, B2
    model = do.AxisModel(ps.K_IN, ps.T)
    for i, ax in enumerate(axes):
        a, b, c, d = do.state_space(do.AxisDOB(model, KP[ax],
                                               gain=do.bandwidth_gain(model, 40.0)))
        a[-1], b[-1] = 0.0, 0.0             # 指令缓冲的最新一格由限幅后的指令写入
        s = slice(n + 5 * i, n + 5 * i + 5)
        F[s, s], F[s, :n] = a, np.outer(b, C[i])
        F[:n, s.stop - 1] = B1[:, i]
        G[s.stop - 1, i] = 1.0
        H[i, s], H[i, :n] = c, d * C[i]
    full, w = (F, G, -H), frequencies(ps.T, 60)
    L = response(full, w, ps.T)
    for tol in (1e-6, 1e-7, 1e-8, 1e-9, 1e-10):     # 能复现 L 的最小模型
        small = minimal(full, tol)
        gap = np.abs(L - response(small, w, ps.T)).max(axis=(1, 2))
        if np.all(gap < 1e-6 * np.abs(L).max(axis=(1, 2))):
            return small
    return full


def response(loop, w, T):
    """L(e^{jωT})：(频率, m, m)."""
    A, B, C = loop
    lam, V = np.linalg.eig(A)
    if np.linalg.cond(V) < 1e8:
        Cv, Bv = C @ V, np.linalg.solve(V, B)
        return np.einsum('ik,wk,kj->wij', Cv, 1.0 / (np.exp(1j * w * T)[:, None] - lam), Bv)
    return np.array([C @ np.linalg.solve(np.exp(1j * x * T) * np.eye(len(A)) - A, B) for x in w])


def scaling(loop):
    """
    两轴回路的对角加权 S：使 z = 1 处的留数矩阵 S·R·S⁻¹ 对称.

    各轴的限幅相互独立，V 中允许每个通道乘以各自的正数，等价于对 L 做对角相似变换；留数不
    对称时 Re L 在 ω → 0 趋于负无穷，因此这个比例由留数唯一确定。对称化后的留数须正定（单
    通道时为正），判据对 z = 1 处的极点才适用，否则报错。
    """
    A, B, C = loop
    m, eps = B.shape[1], 1e-7
    R = eps * C @ np.linalg.solve((1.0 + eps) * np.eye(len(A)) - A, B)
    k = R[0, 1] / R[1, 0] if m == 2 else 1.0
    S = np.diag([1.0, math.sqrt(max(k, 1e-12))][:m])
    R = S @ R @ np.linalg.inv(S)
    if k <= 0.0 or np.linalg.eigvalsh(0.5 * (R + R.T))[0] <= 0.0:
        raise ValueError('the residue at z = 1 is not positive definite')
    return S


def min_real(loop, T, w=None):
    """圆判据的量：Re L（多通道时为加权后厄米部分的最小特征值）的最小值及其频率（Hz）."""
    w = frequencies(T) if w is None else w
    S = scaling(loop)
    L = S @ response(loop, w, T) @ np.linalg.inv(S)
    e = np.linalg.eigvalsh(0.5 * (L + np.conj(np.transpose(L, (0, 2, 1)))))[:, 0]
    i = int(np.argmin(e))
    return float(e[i]), float(w[i] / (2 * math.pi))


def bisect(test, hi=1000.0):
    """满足 test(K) 的最大 K（test 对小 K 成立、对大 K 不成立）；到上界仍成立时返回 inf."""
    if test(hi):
        return math.inf
    lo = 0.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if test(mid) else (lo, mid)
    return lo


def jury_lee_limit(loop, T):
    """Jury–Lee 判据 (2) 通过的最大扇区 K（对 q 取最优）；只用于单通道."""
    w = frequencies(T, 2000)
    L, dz = response(loop, w, T)[:, 0, 0], np.exp(1j * w * T) - 1.0
    q = Q_GRID[:, None]
    linear = ((1.0 + q * dz) * L).real
    square = 0.5 * np.maximum(q, 0.0) * np.abs(dz * L) ** 2
    return bisect(lambda K: K > 0.0 and np.max(np.min(1.0 / K + linear - K * square,
                                                      axis=1)) > 0.0)


def closed_radius(loop, K=1.0):
    """φ(y) = K·y 时闭环的最大特征值模."""
    A, B, C = loop
    return float(max(abs(np.linalg.eigvals(A - K * B @ C))))


def unit_poles(loop):
    """A 在单位圆上（含以外）的特征值个数."""
    return int(np.sum(np.abs(np.linalg.eigvals(loop[0])) > 1.0 - 1e-6))


def minimal(loop, tol):
    """
    去掉不能控 / 不能观的状态，返回最小实现.

    例如标称模型下与对象极点抵消的观测器极点：它们不影响 L(z)，但使 P 只是半正定。状态先按
    能控子空间中的幅值归一，避免单位不同造成误判。
    """
    A, B, C = loop
    for _ in range(2):
        blocks = [B]
        for _ in range(len(A) - 1):
            blocks.append(A @ blocks[-1])
        d = np.sqrt(np.sum(np.hstack(blocks) ** 2, axis=1))
        keep = d > 1e-12 * d.max()
        d = d[keep]
        A, B, C = A[np.ix_(keep, keep)] * d / d[:, None], B[keep] / d[:, None], C[:, keep] * d
        block, blocks = B, []
        for _ in range(len(A)):
            blocks.append(block / np.linalg.norm(block))
            block = A @ blocks[-1]
        U, sv, _ = np.linalg.svd(np.hstack(blocks))
        Q = U[:, :int(np.sum(sv > tol * sv[0]))]
        A, B, C = (Q.T @ A @ Q).T, (C @ Q).T, (Q.T @ B).T       # 对偶：第二次处理能观性
    return A, B, C


def lyapunov_matrix(loop, K, iters=60):
    """
    V = xᵀP·x 的 P（单通道）：解 P = AᵀPA + g·gᵀ/(2/K − BᵀPB)，g = AᵀPB − Cᵀ.

    写成以 φ = (K/2)·y 闭合的回路 Â = A − (K/2)·B·C 上的标准 Riccati 方程，用保结构倍增法
    （每步相当于把迭代次数翻倍）求最小解；条件 (1) 不成立时迭代发散，返回 None。
    """
    A, B, C = loop
    n, k = len(A), 0.5 * K
    X, G, H = A - k * B @ C, -k * B @ B.T, k * C.T @ C
    for _ in range(iters):
        W = np.linalg.solve(np.eye(n) + G @ H, np.hstack([X, G]))
        dH = X.T @ H @ W[:, :n]
        G, X, H = G + X @ W[:, n:] @ X.T, X @ W[:, :n], H + dH
        if not np.all(np.isfinite(H)) or np.max(np.abs(H)) > 1e12:
            return None
        if np.max(np.abs(dH)) < 1e-14 * np.max(np.abs(H)):
            break
    return 0.5 * (H + H.T)


def check(loop, K, P):
    """
    矩阵不等式的检查：P 与耗散矩阵的最小特征值（相对最大特征值；应为 > 0 与 ≥ 0，舍入误差内）.

    状态先按 P 的对角元归一，使结果不依赖各状态的单位。
    """
    A, B, C = loop
    M = np.block([[P - A.T @ P @ A, A.T @ P @ B - C.T],
                  [(A.T @ P @ B - C.T).T, 2.0 / K - B.T @ P @ B]])
    d = np.sqrt(np.diag(P))
    out = []
    for X, s in ((P, d), (M, np.append(d, 1.0))):
        e = np.linalg.eigvalsh(0.5 * (X + X.T) / np.outer(s, s))
        out.append(float(e[0] / e[-1]))
    return tuple(out)


def docking_rows():
    rows = []
    for T in (0.05, 0.1):
        for exact in (True, False):
            loop = docking_loop(T, exact=exact)
            m, f = min_real(loop, T)
            k_c = -1.0 / m
            P = lyapunov_matrix(loop, 0.98 * k_c)
            p_min, lmi = check(loop, 0.98 * k_c, P)
            rows.append(dict(
                loop='docking', T_ms=1e3 * T, model='exact ZOH' if exact else 'e+ = e + T v',
                delay_ms=1e3 * T, gain_K=DOCK_K, min_re_L=round(DOCK_K * m, 4), at_hz=round(f, 3),
                circle_margin=round(1.0 + DOCK_K * m, 4), unit_poles=unit_poles(loop),
                closed_loop_radius=round(closed_radius(loop, DOCK_K), 4),
                sector_circle=round(k_c, 2), sector_jury_lee=round(jury_lee_limit(loop, T), 2),
                sector_linear=round(bisect(lambda K: closed_radius(loop, K) < 1.0), 2),
                lyapunov_P_min_eig=f'{p_min:.2e}', lyapunov_lmi_min_eig=f'{lmi:.1e}'))
    return rows


# 线性区、周期变化时的共同 Lyapunov 矩阵，状态 (e, 速度, 上一拍的指令)，k = DOCK_K。由数值寻优
# 得到并取四位小数，是否成立由 varying_period() 直接检验
P_VARYING = np.array([[1.0, 0.0606, 0.2082], [0.0606, 0.0072, 0.0132], [0.2082, 0.0132, 0.0885]])


def docking_step(T, k=DOCK_K, tau=DOCK_TAU):
    """线性区一拍的闭环映射：周期 T 内执行上一拍算出的指令（零阶保持的精确离散化）."""
    a = math.exp(-T / tau)
    g = tau * (1.0 - a)
    return np.array([[1.0, g, T - g], [0.0, a, 1.0 - a], [-k, 0.0, 0.0]])


def varying_period(periods, P=P_VARYING):
    """各周期下 √(V⁺/V) 的最大值；对全部周期都小于 1 时，任意变化的周期序列都使 V 衰减."""
    C = np.linalg.cholesky(P)
    Ci = np.linalg.inv(C)
    return np.array([np.linalg.norm(C.T @ docking_step(T) @ Ci.T, 2) for T in periods])


def varying_period_rows():
    fine = np.arange(0.005, 0.35, 0.0005)
    ok = fine[varying_period(fine) < 1.0]
    print(f'周期变化时共同 Lyapunov 函数成立的范围：{1e3 * ok.min():.1f}–{1e3 * ok.max():.1f} ms，'
          f'连续：{len(ok) == round((ok.max() - ok.min()) / 0.0005) + 1}')
    grid = np.array([15, 20, 30, 50, 70, 100, 120, 150, 200, 230, 250, 260]) / 1e3
    return [dict(T_ms=round(1e3 * T), max_ratio_of_sqrt_V=round(float(r), 4),
                 largest_pole=round(float(max(abs(np.linalg.eigvals(docking_step(T))))), 4),
                 circle_limit_per_s=round(1.0 / (1.5 * T + DOCK_TAU), 2))
            for T, r in zip(grid, varying_period(grid))]


def hold_cases():
    """(轴, 说明列, hold_loop 的参数)."""
    out = []
    for ax in ('psi', 'y'):
        for nominal in (True, False):
            for q in (0.25, 0.5, 1.0, 2.0, 4.0):
                out.append(((ax,), dict(
                    model='design model' if nominal else 'filter + arm', delay_ms=20 if nominal
                    else 1e3 * ps.DEAD_TIME, k_in_ratio=q),
                    dict(k_in=q * ps.K_IN, **(dict(nominal=True) if nominal else {}))))
    for ax in (('psi',), ('y', 'psi')):
        def add(feed=0.0055, q=1.0, gain=1.0, tau=ps.VELOCITY_TAU, delay=ps.DEAD_TIME, ax=ax):
            out.append((ax, dict(
                model='filter + arm', delay_ms=1e3 * delay, k_in_ratio=q, feed_mm_s=1e3 * feed,
                material_gain=gain, velocity_tau_s=tau),
                dict(feed=feed, k_in=q * ps.K_IN, gain=gain, tau=tau, dead_time=delay)))
        for v in (0.001, 0.0025, 0.0055, 0.0088):
            add(feed=v)
        for kw in (dict(q=0.5), dict(q=2.0), dict(q=4.0), dict(gain=0.5), dict(gain=1.5),
                   dict(tau=0.1), dict(tau=0.5), dict(delay=0.02)):
            add(**kw)
    return out


def hold_rows():
    rows = []
    for axes, label, kw in hold_cases():
        loop = hold_loop(axes, **dict(kw))
        m, f = min_real(loop, ps.T)
        row = dict(loop='hold ' + '+'.join(axes), T_ms=1e3 * ps.T, **label, gain_K=1.0,
                   min_re_L=round(m, 4), at_hz=round(f, 3), circle_margin=round(1.0 + m, 4),
                   unit_poles=unit_poles(loop), closed_loop_radius=round(closed_radius(loop), 4),
                   sector_linear=round(bisect(lambda K: closed_radius(loop, K) < 1.0), 3))
        if len(axes) == 1:
            row.update(sector_circle=round(-1.0 / m, 3),
                       sector_jury_lee=round(jury_lee_limit(loop, ps.T), 3))
            if m > -1.0:
                # 扇区略大于 1 时求 P：对限幅函数（扇区 (0, 1]）留下严格的不等式
                K = min(0.5 * (1.0 - 1.0 / m), 1.02)
                P = lyapunov_matrix(loop, K)
                if P is not None:
                    p_min, lmi = check(loop, K, P)
                    row.update(lyapunov_P_min_eig=f'{p_min:.2e}',
                               lyapunov_lmi_min_eig=f'{lmi:.1e}')
        rows.append(row)
    return rows


def figure(path):
    import figstyle as fs
    fig, ax = fs.subplots(1, 3, width='double', height=2.5)

    def curve(a, loop, T, K, label, role):
        w = frequencies(T, 2000)
        L = K * response(loop, w, T)[:, 0, 0]
        a.plot(L.real, L.imag, label=label, **fs.line(role))

    for T, role in ((0.05, 'proposed'), (0.1, 'baseline')):
        curve(ax[0], docking_loop(T), T, DOCK_K, f'T = {1e3 * T:.0f} ms', role)
    for q, role in ((0.25, 'alt2'), (0.5, 'alt'), (1.0, 'proposed'), (4.0, 'alt3')):
        curve(ax[1], hold_loop(('psi',), k_in=q * ps.K_IN), ps.T, 1.0,
              f'$k_{{in}}$ × {q:g}', role)
    for v, role in ((0.001, 'alt2'), (0.0055, 'proposed'), (0.0088, 'alt')):
        curve(ax[2], hold_loop(('psi',), feed=v), ps.T, 1.0, f'{v * 1e3:g} mm/s', role)
    for a in ax:
        a.axvline(-1.0, **fs.line('reference', lw=0.8))
        a.axhline(0.0, color=fs.GREY, lw=0.4)
        a.set_xlabel('Re L')
        a.set_ylabel('Im L')
        a.set_xlim(-1.5, 0.75)
        a.set_ylim(-3.0, 1.2)
        a.legend(loc='lower right')
        fs.note(a, 'critical line', x=0.235, y=0.985, ha='left')
    fs.panel_labels(ax, ['Docking law, k = 2 1/s', 'Observer hold (yaw), out of the wall',
                         'Observer hold (yaw), in the cut'])
    fs.save(fig, path)


def main():
    rows = docking_rows() + hold_rows()
    fields = []
    for x in rows:
        fields += [k for k in x if k not in fields]
    with open(os.path.join(HERE, 'absolute_stability.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    for x in rows:
        print('  '.join(f'{k}={v}' for k, v in x.items()))
    varying = varying_period_rows()
    with open(os.path.join(HERE, 'varying_period.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(varying[0]))
        w.writeheader()
        w.writerows(varying)
    figure(os.path.join(HERE, 'fig_absolute_stability.png'))


if __name__ == '__main__':
    main()
