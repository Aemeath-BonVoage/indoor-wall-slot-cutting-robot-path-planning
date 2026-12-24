# -*- coding: utf-8 -*-
"""多条槽互相挡住时的第二阶段：协商式布线与无解证明.

逐条规划（task_plan 的第一阶段）把先定的槽当作障碍，后面的槽可能被堵死；它找不到方案不等于
方案不存在。这里给出两件工具，都不放松任何规则：

  negotiated_routes   让全部槽同时存在、用逐轮上涨的价格协商间距区，找一组都合规的槽线；
  RouteClasses        证明某些墙上不可能有合规方案：每条槽单独的合规走法按“从对方端点的哪一侧
                      绕过”（模 2）分类，若任何一种搭配都使两条槽必然相交，则无解。

solve 把两者合起来；都不成立的墙只能标为“未知”。
"""
import functools
import itertools
import random
from dataclasses import dataclass

import numpy as np

import slot_plan as sp
import task_plan as tp
import wall_rules as wr


# ---------------------------------------------------------------------------
# 第二阶段：协商式多槽布线（逐条规划找不到方案时才用）
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Negotiation:
    """协商式布线的参数；代价的单位与规范代价 J 相同（1 = 竖槽 1 cm）."""
    restarts: int = 4        # 重启次数（每次换一组规划顺序与高低偏好）
    iterations: int = 60     # 每次重启的最大轮数
    present: float = 0.5     # 侵入其他槽间距区的每格代价，第一轮
    growth: float = 1.35     # 每轮乘的倍数
    history: float = 0.6     # 每轮给仍有冲突的格累加的历史代价
    radius: int = 3          # 历史代价的涂抹半径（格）
    bias: float = 0.04       # 高低偏好：每离开高 / 低边 1 格、每格槽线的代价


def _row_span(scene, free):
    """各槽可通行格（与两端点）占的行范围；其余行全部不可通行，裁掉不影响结果."""
    rows = np.flatnonzero(np.logical_or.reduce([g.any(axis=1) for g in free]))
    ys = [p[1] for t in sp.scene_tasks(scene) for p in t[:2]] + [int(y) for y in rows]
    return min(ys), max(ys)


def _clear_margin(scene, j, k):
    return (wr.SLOT_SPACING if scene.circuit_of(j) == scene.circuit_of(k)
            else wr.WEAK_CURRENT_SPACING)


def negotiated_routes(scene, robot, planner, restrict_to_reach=True, opt=Negotiation(),
                      restarts=None, stats=None):
    """协商式布线（PathFinder，McMurchie & Ebeling 1995）→ 全部槽都合规的槽线列表，或 None.

    每条槽都规划，间距区不再是障碍而是代价：第 k 条槽每进入一格其他槽的间距区（弯管圆弧占的
    格也算），付“当前拥挤价 present × growth^轮次 + 该格的历史价”。每轮重布有冲突的槽，仍冲突
    的格历史价上涨，直到各槽自己让开。墙面障碍、线盒、高度带与单槽规范始终是硬约束。
    价格只用来引导搜索，返回前必须通过独立检查 plan_violations（间距、弯管圆弧、自交，全部
    为 0），否则继续；重启次数与轮数用完返回 None，这只说明没有找到，不说明无解。

    结果是确定的：随机数由固定种子产生，不使用墙钟限时。restarts：要跑的重启序号（默认全部）。
    """
    tasks, K = sp.scene_tasks(scene), len(sp.scene_tasks(scene))
    st = stats if stats is not None else {}
    for key in ('restarts', 'iterations', 'searches'):
        st.setdefault(key, 0)
    grids = [sp.route_grid(scene, k, [], robot, restrict_to_reach) for k in range(K)]
    lo, hi = _row_span(scene, [g < 253 for g in grids])
    grids = [g[lo:hi + 1] for g in grids]
    H, W = grids[0].shape
    params = scene.params()
    height = np.arange(H, dtype=float)[:, None] * np.ones((1, W))

    def mask(corners, m):
        out = np.zeros((H, W), dtype=bool)
        for x0, x1, y0, y1 in tp.seg_boxes(corners):
            out[max(0, y0 - lo - m):max(0, y1 - lo + m + 1), max(0, x0 - m):x1 + m + 1] = True
        return out

    for restart in range(opt.restarts) if restarts is None else restarts:
        st['restarts'] += 1
        rng = random.Random(restart)
        # 第 0 次重启用规范代价本身，之后给每条槽一个随机的“偏高 / 偏低 / 不偏”，换布局
        lean = [0 if restart == 0 else rng.choice((-1, 0, 1)) for _ in range(K)]
        base = [opt.bias * (height if d < 0 else H - 1 - height) if d else np.zeros((H, W))
                for d in lean]
        hist = [np.zeros((H, W)) for _ in range(K)]
        slots, corners = [None] * K, [None] * K
        present, todo = opt.present, list(range(K))
        for _ in range(opt.iterations):
            st['iterations'] += 1
            rng.shuffle(todo)
            for k in todo:
                layer = base[k].copy()
                for j in range(K):
                    if j != k and corners[j] is not None:
                        z = mask(corners[j], _clear_margin(scene, j, k))
                        layer[z] += present
                layer += np.where(layer > base[k], hist[k], 0.0)
                (sx, sy), (gx, gy) = tasks[k][:2]
                res = planner.plan(grids[k], (sx, sy - lo), (gx, gy - lo), cell_cost=layer,
                                   **params)
                st['searches'] += 1
                if not res['ok']:               # 单独都不可行：没有必要继续
                    return None
                res['corners'] = [(x, y + lo) for x, y in res['corners']]
                slots[k], corners[k] = sp.make_slot(scene, k, res), res['corners']
            bad, crossed = set(), False
            for k in range(K):
                path = np.array(wr.densify(corners[k])) - (0, lo)
                arcs = np.array([c for arc in tp.bend_arcs(corners[k]) for c in arc],
                                dtype=int).reshape(-1, 2) - (0, lo)
                hot = np.zeros((H, W), dtype=bool)
                for j in range(K):
                    if j == k:
                        continue
                    z = mask(corners[j], _clear_margin(scene, j, k))
                    on_path = path[z[path[:, 1], path[:, 0]]]
                    on_arc = arcs[z[arcs[:, 1], arcs[:, 0]]]
                    if len(on_path) or len(on_arc):
                        bad |= {j, k}
                        crossed = crossed or bool(len(on_path))
                        for x, y in np.concatenate((on_path, on_arc)):
                            hot[max(0, y - opt.radius):y + opt.radius + 1,
                                max(0, x - opt.radius):x + opt.radius + 1] = True
                hist[k][hot] += opt.history
                if tp.self_conflicts(corners[k]):   # 自交：给这条槽现在占的格加价，换走法
                    bad.add(k)
                    base[k] = base[k] + opt.history * mask(corners[k], 0)
            if not crossed and sum(tp.plan_violations(scene, slots, robot,
                                                      restrict_to_reach).values()) == 0:
                return slots
            if not bad:
                break
            present *= opt.growth
            todo = sorted(bad)
    return None


# ---------------------------------------------------------------------------
# 无解证明：单槽合规走法的拓扑类别
# ---------------------------------------------------------------------------
MAX_SLOTS = 5              # 类别数为 2^(K-1)，类别的位集需要 2^(K-1) 位；再多时不做证明


@functools.lru_cache(maxsize=None)
def _flip_table(n_class):
    """table[f, m]：类别位集 m 中每个类别 c 都换成 c ^ f 之后的位集."""
    m = np.arange(1 << n_class, dtype=np.uint32)
    table = np.zeros((n_class, 1 << n_class), dtype=np.uint32)
    for f in range(n_class):
        for c in range(n_class):
            table[f] |= (m >> c & 1) << (c ^ f)
    return table.astype(np.uint16)


class RouteClasses:
    """一面墙上每条槽的全部合规走法所能取到的拓扑类别（模 2），以及两两相容的条件.

    从每个端点 e 引一条竖直向上的射线到高度带外（射线取在相邻两列之间，槽线只会横穿它）。
    c_ab = 槽 a 横穿“槽 b 的两个端点的射线”的总次数 mod 2。把两条槽各自连同它两端的射线看成
    圆盘上连接边界两点的曲线，它们的交点数 mod 2 等于四个落点是否交错（J_ab）；射线之间不相交，
    所以槽 a、b 不相交时必有

        c_ab + c_ba ≡ J_ab (mod 2)                                          (*)

    masks[a] 是一个位集：第 c 位为 1 表示存在一条单独合规的槽 a（其余槽的线盒为障碍，横槽
    长度、弯曲半径、圆弧净空、高度带全部满足），其类别向量 (c_ab)_b 编码为 c。它由状态
    (x, y, 上一段方向, 类别) 上的可达性不动点求得，不丢 1 cm 栅格上的任何走法（允许自交，是
    松弛）。若不存在一组类别使所有槽对都满足 (*)，这面墙在该栅格上就没有合规方案。
    """

    def __init__(self, scene, robot, restrict_to_reach=True, params=None):
        self.scene, self.tasks = scene, sp.scene_tasks(scene)
        self.K = len(self.tasks)
        self.params = scene.params() if params is None else dict(params)
        if self.K > MAX_SLOTS:
            raise ValueError(f'at most {MAX_SLOTS} slots')
        self.grids = [sp.route_grid(scene, k, [], robot, restrict_to_reach) < 253
                      for k in range(self.K)]
        self.lo, hi = _row_span(scene, self.grids)
        self.grids = [g[self.lo:hi + 1] for g in self.grids]
        # 端点 (x, y) 的射线在第 x 列与第 x + 1 列之间；同列的几个端点共用一条列缝，低的靠右，
        # 射线之间仍不相交，落点按 (x, -y) 排序
        self.land = {(k, i): (t[i][0], -t[i][1]) for k, t in enumerate(self.tasks)
                     for i in (0, 1)}
        self.others = [[j for j in range(self.K) if j != k] for k in range(self.K)]
        self.masks = [self._reach(k) for k in range(self.K)]

    def crossing_parity(self, a, b):
        """J_ab：槽 a、b 的四个射线落点是否交错."""
        p, q = sorted((self.land[a, 0], self.land[a, 1]))
        return int((p < self.land[b, 0] < q) != (p < self.land[b, 1] < q))

    def route_class(self, k, corners):
        """一条已知折线（栅格拐点）的类别编码."""
        c = 0
        for i, j in enumerate(self.others[k]):
            n = 0
            for (x0, y0), (x1, y1) in zip(corners[:-1], corners[1:]):
                n += sum(min(x0, x1) <= x < max(x0, x1) and y0 >= y
                         for x, y in self.tasks[j][:2]) if y0 == y1 else 0
            c |= (n & 1) << i
        return c

    def compatible(self, a, ca, b, cb):
        """条件 (*)：类别 ca 的槽 a 与类别 cb 的槽 b 可以不相交."""
        ia, ib = self.others[a].index(b), self.others[b].index(a)
        return ((ca >> ia) + (cb >> ib)) % 2 == self.crossing_parity(a, b)

    def _reach(self, k):
        free, (start, goal) = self.grids[k], self.tasks[k][:2]
        H, W = free.shape
        p, lo = self.params, self.lo
        r = int(p.get('bend_radius', 0))
        lim = (p.get('max_run_x', 0) or W, p.get('max_run_y', 0) or H)
        flip = _flip_table(1 << (self.K - 1))
        # cum[y, x]：从第 0 列横走到第 x 列累计穿过的射线（按位异或）
        step = np.zeros((H, W), dtype=np.uint8)
        for i, j in enumerate(self.others[k]):
            for x, y in self.tasks[j][:2]:
                step[y - lo:, x + 1] ^= 1 << i
        cum = np.bitwise_xor.accumulate(step, axis=1)
        run = [self._free_run(free, d) for d in range(4)]
        arc = {(a, b): self._arc_free(free, a, b, r) for a in range(4) for b in range(4)
               if a % 2 != b % 2}

        def slide(m, d, first, last, out):
            """位集 m 中的状态沿方向 d 走 first … last 格，结果并入 out."""
            dx, dy = wr.DIRS[d]
            for n in range(first, min(last, W if dx else H) + 1):
                src = np.where(run[d] >= n, m, 0)
                if not src.any():
                    if not (run[d] >= n).any():
                        break
                    continue
                a = (slice(max(0, dy * n), H + min(0, dy * n)),
                     slice(max(0, dx * n), W + min(0, dx * n)))
                b = (slice(max(0, -dy * n), H + min(0, -dy * n)),
                     slice(max(0, -dx * n), W + min(0, -dx * n)))
                moved = src[b]
                if dx:
                    moved = flip[cum[a] ^ cum[b], moved]
                out[a] |= moved

        seed = np.zeros((H, W), dtype=np.uint16)
        seed[start[1] - lo, start[0]] = 1
        allow = (p.get('allow_x', 1), p.get('allow_y', 1))
        at = [np.zeros((H, W), dtype=np.uint16) for _ in range(4)]   # 以方向 d 结束、可以转弯
        done = np.zeros((H, W), dtype=np.uint16)                     # 走到终点的末段
        for d in range(4):
            if allow[d % 2]:
                slide(seed, d, max(r, 1), lim[d % 2], at[d])
                slide(seed, d, 1, lim[d % 2], done)
        new = [a.copy() for a in at]
        while any(a.any() for a in new):
            nxt = [np.zeros((H, W), dtype=np.uint16) for _ in range(4)]
            for d in range(4):
                if not allow[d % 2]:
                    continue
                m = np.zeros((H, W), dtype=np.uint16)
                for h in ((d + 1) % 4, (d + 3) % 4):
                    m |= np.where(arc[h, d], new[h], 0)
                if m.any():
                    slide(m, d, max(2 * r, 1), lim[d % 2], nxt[d])
                    slide(m, d, max(r, 1), lim[d % 2], done)
            new = [n & ~a for n, a in zip(nxt, at)]
            at = [a | n for a, n in zip(at, new)]
        return int(done[goal[1] - lo, goal[0]])

    @staticmethod
    def _free_run(free, d):
        """从每格出发沿方向 d 能连续走多少格（不含自身）."""
        dx, dy = wr.DIRS[d]
        f = free if dx else free.T
        if dx + dy > 0:
            f = f[:, ::-1]
        out = np.zeros(f.shape, dtype=np.int32)
        for i in range(1, f.shape[1]):
            out[:, i] = np.where(f[:, i - 1], out[:, i - 1] + 1, 0)
        if dx + dy > 0:
            out = out[:, ::-1]
        return out if dx else out.T

    @staticmethod
    def _arc_free(free, a, b, r):
        H, W = free.shape
        out = np.ones((H, W), dtype=bool)
        for dx, dy in wr.arc_cells(a, b, r):
            ok = np.zeros((H, W), dtype=bool)
            ys, xs = slice(max(0, -dy), H - max(0, dy)), slice(max(0, -dx), W - max(0, dx))
            ok[ys, xs] = free[max(0, dy):H + min(0, dy), max(0, dx):W + min(0, dx)]
            out &= ok
        return out

    # -- 判定 -------------------------------------------------------------
    def blocked_pairs(self):
        """单看两条槽就已矛盾的槽对."""
        out = []
        for a, b in itertools.combinations(range(self.K), 2):
            if not any(self.compatible(a, ca, b, cb) for ca in self.classes(a)
                       for cb in self.classes(b)):
                out.append((a, b))
        return out

    def classes(self, k):
        return [c for c in range(1 << (self.K - 1)) if self.masks[k] >> c & 1]

    def assignments(self):
        """所有槽对都满足 (*) 的类别组合."""
        def extend(pre):
            if len(pre) == self.K:
                yield tuple(pre)
                return
            k = len(pre)
            for c in self.classes(k):
                if all(self.compatible(j, cj, k, c) for j, cj in enumerate(pre)):
                    yield from extend(pre + [c])
        return list(extend([]))

    @property
    def infeasible(self):
        return not self.assignments()


# ---------------------------------------------------------------------------
# 第二阶段入口
# ---------------------------------------------------------------------------
def solve(scene, robot, planner, restrict_to_reach=True, opt=Negotiation(), stats=None):
    """→ (槽线列表或 None, 'solved' / 'infeasible' / 'unknown').

    先协商一次（多数可解的墙到此为止），不成再求无解证明，证明不了才做其余的重启。
    """
    args = (scene, robot, planner, restrict_to_reach, opt)
    slots = negotiated_routes(*args, restarts=range(1), stats=stats)
    if slots is None:
        if len(sp.scene_tasks(scene)) <= MAX_SLOTS and \
                RouteClasses(scene, robot, restrict_to_reach).infeasible:
            return None, 'infeasible'
        slots = negotiated_routes(*args, restarts=range(1, opt.restarts), stats=stats)
    return slots, 'unknown' if slots is None else 'solved'
