# -*- coding: utf-8 -*-
"""协商式多槽布线、无解证明与扩展后的合规检查的测试."""
import itertools
import math
import os
import random
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'python'))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))

import multi_route as mr  # noqa: E402
import plan_alternatives as pa  # noqa: E402
import shared_window_check as sw  # noqa: E402
import slot_plan as sp  # noqa: E402
import task_plan as tp  # noqa: E402
import wall_gen as wg  # noqa: E402
import wall_rules as wr  # noqa: E402
from scr_planner_py import OrientedAStar  # noqa: E402

ROBOT = sp.RobotModel()
WALL = sp.WallFrame((0.0, 0.0), (6.0, 0.0))
TM = sp.TimeModel()
# 逐条规划无解、协商可解的墙（取自 1000–1399 基准以外的种子）
NEGOTIABLE = (2020, 2047, 2116)
# 逐条规划无解且可证明无解：两条槽的端点在墙底交错
PROVEN = 2215


@pytest.fixture(scope='module')
def planner():
    return OrientedAStar()


def wall(seed, planner):
    return wg.residential_wall(seed, routable=tp.standalone_routable(planner, ROBOT))[0]


def slot(corners, circuit='strong'):
    return sp.Slot('t', 'success', cut_path=sp.corners_to_m(corners), circuit=circuit)


def paths(slots):
    return [tp.path_cells(s) for s in slots]


# --- 扩展后的检查器 ---------------------------------------------------------------
def test_self_conflicts():
    # 普通阶梯：相隔一段的两段相距 24 cm，不算自近
    assert tp.self_conflicts([(20, 30), (60, 30), (60, 54), (100, 54), (100, 30)]) == 0
    # 首尾相交的回环
    loop = [(20, 60), (70, 60), (70, 36), (46, 36), (46, 75)]
    assert tp.self_conflicts(loop) >= 1
    # 不相交但只隔 4 cm，小于同类槽间距
    near = [(20, 60), (70, 60), (70, 36), (46, 36), (46, 56)]
    assert tp.self_conflicts(near) == 1
    assert tp.self_conflicts(near[:-1] + [(46, 54)]) == 0


def test_checker_counts_arcs_against_other_slots():
    """弯管圆弧碰到另一条槽：只要存在一个规划顺序就合规，互相挡住才算违规."""
    scene = wr.WallScene(300, 280, False, [], tasks=[((50, 30), (90, 70), 'a', 'b')] * 2,
                         circuits=['strong', 'strong'])
    ell = [(50, 30), (50, 60), (90, 60)]                  # 在 (50, 60) 处转弯，圆弧在内侧
    inner = [(57, 45), (57, 53), (90, 53)]                # 贴着 ell 内侧走，间距 6 cm
    hits = tp.arc_hits([slot(ell), slot(inner)])
    assert hits[0][1] == 1                                # ell 的圆弧切过 inner 的拐角
    order, stuck = tp.planning_order([slot(ell), slot(inner)])
    assert not stuck and order == (0, 1)                  # 先定 ell、后定 inner 即可
    v = tp.plan_violations(scene, [slot(ell), slot(inner)], ROBOT)
    assert v['spacing'] == 0 and v['arc'] == 0


def test_planning_order_detects_cycle(monkeypatch):
    """planning_order 的判定等价于“K! 个顺序中存在一个可行”."""
    rng = random.Random(5)
    for _ in range(300):
        K = rng.randrange(2, 5)
        hits = [[0 if i == j or rng.random() < 0.55 else 1 for j in range(K)] for i in range(K)]
        monkeypatch.setattr(tp, 'arc_hits', lambda slots, h=hits: h)
        order, stuck = tp.planning_order([None] * K)

        def ok(p):
            return not any(hits[p[i]][p[j]] for i in range(K) for j in range(i))

        exists = any(ok(p) for p in itertools.permutations(range(K)))
        assert exists == (not stuck)
        if exists:
            assert ok(order)


def test_checker_counts_arc_on_foreign_box():
    task = ((50, 30), (90, 60), 'a', 'b')
    scene = wr.WallScene(300, 280, False, [], tasks=[task, ((200, 30), (58, 51), 'c', 'd')])
    ell = slot([(50, 30), (50, 60), (90, 60)])
    far = slot([(200, 30), (200, 54), (240, 54)])
    scene.task_boxes = [(), (wr.Rect(57, 50, 2, 2, 'box'),)]     # 在圆弧与直角之间
    v = tp.plan_violations(scene, [ell, far], ROBOT)
    assert v['arc'] == 1 and v['box'] == 0
    scene.task_boxes = [(), (wr.Rect(80, 40, 2, 2, 'box'),)]
    assert tp.plan_violations(scene, [ell, far], ROBOT)['arc'] == 0


# --- 协商式布线 -------------------------------------------------------------------
def test_negotiation_solves_walls_sequential_planning_cannot(planner):
    for seed in NEGOTIABLE:
        scene = wall(seed, planner)
        assert tp.joint_routes(scene, WALL, ROBOT, planner, TM, 1.0, negotiate=False) == \
            (None, None)
        assert pa.routable(scene, ROBOT, planner) is None
        st = {}
        slots, plan = tp.joint_routes(scene, WALL, ROBOT, planner, TM, 1.0, stats=st)
        assert st['verdict'] == 'solved' and st['source'].startswith('negotiated')
        assert plan.status == 'success' and plan.unreachable_length == 0.0
        assert sum(tp.plan_violations(scene, slots, ROBOT).values()) == 0
        assert not tp.planning_order(slots)[1]
        for s, t in zip(slots, scene.tasks):
            assert (tp.path_cells(s)[0], tp.path_cells(s)[-1]) == (t[0], t[1])
        assert plan.prediction['t_total'] >= \
            tp.lower_bound(scene, ROBOT, planner, TM, 1.0)['t_total'] - 0.05
        # 确定性：同一面墙两次规划逐格相同
        again, _ = tp.joint_routes(scene, WALL, ROBOT, planner, TM, 1.0)
        assert paths(again) == paths(slots)


def test_second_stage_leaves_solved_walls_unchanged(planner):
    n = 0
    for seed in range(16):
        scene = wall(seed, planner)
        old, plan0 = tp.joint_routes(scene, WALL, ROBOT, planner, TM, 1.0, negotiate=False)
        if old is None or any(tp.self_conflicts(c) for c in paths(old)):
            continue
        st = {}
        new, plan1 = tp.joint_routes(scene, WALL, ROBOT, planner, TM, 1.0, stats=st)
        assert paths(new) == paths(old) and plan1.prediction == plan0.prediction
        assert 'restarts' not in st                         # 没有进入第二阶段
        n += 1
    assert n >= 10


def test_self_crossing_route_is_replaced(planner):
    """种子 1248：逐条规划的最优候选里有一条槽与自己重叠."""
    scene = wall(1248, planner)
    old, _ = tp.joint_routes(scene, WALL, ROBOT, planner, TM, 2.0, phases=(0, 1),
                             negotiate=False)
    assert tp.plan_violations(scene, old, ROBOT)['self_cross'] > 0
    new, plan = tp.joint_routes(scene, WALL, ROBOT, planner, TM, 2.0, phases=(0, 1))
    assert plan is not None and sum(tp.plan_violations(scene, new, ROBOT).values()) == 0


def test_plan_wall_slots_reports_violations(planner, tmp_path):
    """命令行规划后的独立检查：规则路线自交的墙会被报出来，联合规划则没有违规."""
    import plan_wall_slots as pw
    task = tmp_path / 'wall.yaml'
    task.write_text(yaml.safe_dump(wg.scene_to_config(wall(1229, planner)), allow_unicode=True),
                    encoding='utf-8')
    _, plan = pw.plan_file(str(task), routes='rule')
    assert plan.status == 'success' and set(pw.violations(str(task), plan)) == {'self_cross'}
    _, plan = pw.plan_file(str(task), routes='joint')
    assert plan.status == 'success' and pw.violations(str(task), plan) == {}


def test_self_crossing_fallback_is_not_reported_as_success(planner, monkeypatch):
    """第二阶段也失败时，自交的规则路线不能以 success 输出."""
    scene = wall(1229, planner)
    assert sp.plan_task(scene, WALL, ROBOT, planner, start_u=1.0).status == 'success'
    monkeypatch.setattr(mr, 'solve', lambda *a, **k: (None, 'unknown'))
    plan = sp.plan_task(scene, WALL, ROBOT, planner, start_u=1.0, routes='joint')
    assert plan.verdict == 'unknown' and plan.status == 'no path'
    old = sp.plan_task(scene, WALL, ROBOT, planner, start_u=1.0, routes='joint', negotiate=False)
    assert old.verdict == 'solved' and old.status == 'success'


def test_fallback_uses_negotiated_plan(planner):
    scene = wall(NEGOTIABLE[0], planner)
    plan, alt, alts = pa.plan_with_fallback(scene, WALL, ROBOT, planner, start_u=1.0)
    assert not alt.changes and not alts                     # 不需要改任务
    assert sum(pa.check(alt, scene, ROBOT).values()) == 0


# --- 无解证明 ---------------------------------------------------------------------
def crossing_scene():
    """两条同高的槽，端点沿墙交错：a0 < b0 < a1 < b1，全部在插座高度."""
    ends = [((100, 30), (180, 30)), ((140, 30), (220, 30))]
    scene = wr.WallScene(320, 280, False, [], tasks=[e + ('a', 'b') for e in ends],
                         circuits=['strong', 'strong'])
    scene.task_boxes = [(wg.box_at(*s, 'a'), wg.box_at(*g, 'b')) for s, g in ends]
    return scene


def test_interleaved_sockets_are_proven_infeasible(planner):
    scene = crossing_scene()
    rc = mr.RouteClasses(scene, ROBOT)
    assert all(rc.masks) and rc.crossing_parity(0, 1) == 1
    assert rc.infeasible and rc.blocked_pairs() == [(0, 1)]
    st = {}
    assert tp.joint_routes(scene, WALL, ROBOT, planner, TM, 1.0, stats=st) == (None, None)
    assert st['verdict'] == 'infeasible'
    # 互换起点后不再交错 → 可行
    s = crossing_scene()
    (a0, a1, *_), (b0, b1, *_) = s.tasks
    s.tasks = [(b0, a1, 'a', 'b'), (a0, b1, 'a', 'b')]
    s.task_boxes = [(wg.box_at(*t[0], 'a'), wg.box_at(*t[1], 'b')) for t in s.tasks]
    assert not mr.RouteClasses(s, ROBOT).infeasible


def test_proof_on_generated_walls(planner):
    st = {}
    assert tp.joint_routes(wall(PROVEN, planner), WALL, ROBOT, planner, TM, 1.0,
                           stats=st) == (None, None)
    assert st['verdict'] == 'infeasible'
    for seed in NEGOTIABLE:
        assert not mr.RouteClasses(wall(seed, planner), ROBOT).infeasible


def test_compliant_plans_satisfy_the_parity_condition(planner):
    """任何合规方案都满足证明所用的条件：类别在可达集合里，且两两相容."""
    checked = 0
    for seed in list(range(40)) + list(NEGOTIABLE):
        scene = wall(seed, planner)
        if scene.load_bearing or len(scene.tasks) < 2:
            continue
        slots = pa.routable(scene, ROBOT, planner)
        if slots is None and seed in NEGOTIABLE:
            slots = mr.negotiated_routes(scene, ROBOT, planner)
        if slots is None:
            continue
        rc = mr.RouteClasses(scene, ROBOT)
        cls = [rc.route_class(k, c) for k, c in enumerate(paths(slots))]
        assert all(rc.masks[k] >> c & 1 for k, c in enumerate(cls)), seed
        for a, b in itertools.combinations(range(rc.K), 2):
            assert rc.compatible(a, cls[a], b, cls[b]), seed
        assert not rc.infeasible
        checked += 1
    assert checked >= 8


def test_parity_condition_holds_for_random_disjoint_paths(planner):
    """证明的核心：任意两条不相交的路径都满足 c_ab + c_ba ≡ J_ab（含端点同列的情形）."""
    rng = random.Random(9)
    n = same_column = both = 0
    classes = set()
    for _ in range(300):
        W, H = 48, 44
        pts = rng.sample([(x, y) for x in range(12, W - 12) for y in range(12, H - 12)], 4)
        if rng.random() < 0.4:                      # 两条槽各有一个端点在同一列
            pts[2] = (pts[0][0], pts[2][1])
        if len(set(pts)) < 4:
            continue
        scene = wr.WallScene(W, H, False, [], tasks=[(pts[0], pts[1], 'a', 'b'),
                                                     (pts[2], pts[3], 'c', 'd')])
        scene.task_boxes = [tuple(wr.Rect(x, y, 1, 1, 'pier') for x, y in t[:2])
                            for t in scene.tasks]
        rc = mr.RouteClasses(scene, ROBOT, restrict_to_reach=False, params={})
        found = []
        for k in (0, 1):
            grid = np.where(rc.grids[k], 0, 254).astype(np.uint8)
            for x, y in (wr.densify(found[0]) if found else ()):
                grid[y - rc.lo, x] = 254            # 第二条不得碰第一条
            (sx, sy), (gx, gy) = scene.tasks[k][:2]
            noise = np.array([[rng.choice((0.0, 0.0, 6.0)) for _ in range(grid.shape[1])]
                              for _ in range(grid.shape[0])])
            res = planner.plan(grid, (sx, sy - rc.lo), (gx, gy - rc.lo), cell_cost=noise,
                               turn_penalty=0.0)
            if not res['ok']:
                break
            found.append([(x, y + rc.lo) for x, y in res['corners']])
        if len(found) < 2:
            continue
        a, b = (rc.route_class(k, c) for k, c in enumerate(found))
        assert rc.masks[0] >> a & 1 and rc.masks[1] >> b & 1
        assert rc.compatible(0, a, 1, b)
        n += 1
        same_column += pts[2][0] == pts[0][0]
        classes.add((a, b, rc.crossing_parity(0, 1)))
        both += rc.crossing_parity(0, 1)
    assert n >= 200 and same_column >= 50 and both >= 40
    assert len(classes) == 4                        # (*) 的四种相容组合都出现过


def test_single_slot_without_route_is_proven_infeasible(planner):
    scene = wr.WallScene(300, 280, False, [wr.Rect(140, 0, 6, 280, 'pier')],
                         tasks=[((80, 30), (200, 55), 'a', 'b')], circuits=['strong'])
    st = {}
    assert tp.joint_routes(scene, WALL, ROBOT, planner, TM, 1.0, stats=st) == (None, None)
    assert st['verdict'] == 'infeasible'
    scene.obstacles = []
    assert tp.joint_routes(scene, WALL, ROBOT, planner, TM, 1.0, stats=st)[1] is not None
    assert st['verdict'] == 'solved' and not mr.RouteClasses(scene, ROBOT).infeasible


def reference_classes(rc, k, r, lim):
    """逐格行走的独立实现：状态 (x, y, 方向, 已走段长, 是否首段, 类别)，返回到达终点的类别集."""
    free, lo = rc.grids[k], rc.lo
    H, W = free.shape
    (sx, sy), (gx, gy) = rc.tasks[k][:2]
    arcs = {(a, b): wr.arc_cells(a, b, r) for a in range(4) for b in range(4) if a % 2 != b % 2}

    def ok(x, y):
        return 0 <= x < W and 0 <= y - lo < H and free[y - lo, x]

    def cross(x0, x1, y):
        c = 0
        for i, j in enumerate(rc.others[k]):
            for x, ye in rc.tasks[j][:2]:
                if min(x0, x1) == x and x0 != x1 and y >= ye:
                    c ^= 1 << i
        return c

    seen, todo, out = set(), [], set()

    def push(x, y, d, n, first, c):
        dx, dy = wr.DIRS[d]
        x1, y1 = x + dx, y + dy
        if n + 1 > lim[d % 2] or not ok(x1, y1):
            return
        s = (x1, y1, d, n + 1, first, c ^ cross(x, x1, y))
        if s not in seen:
            seen.add(s)
            todo.append(s)

    for d in range(4):
        push(sx, sy, d, 0, True, 0)
    while todo:
        x, y, d, n, first, c = todo.pop()
        if (x, y) == (gx, gy) and (first or n >= r):
            out.add(c)
        push(x, y, d, n, first, c)
        if n >= (r if first else 2 * r):
            for e in ((d + 1) % 4, (d + 3) % 4):
                if all(ok(x + ax, y + ay) for ax, ay in arcs[d, e]):
                    push(x, y, e, 0, False, c)
    return out


def test_reachable_classes_match_cellwise_search():
    """可达类别集合与逐格搜索完全一致（随机小墙、随机弯曲半径与横槽长度）."""
    rng = random.Random(3)
    seen = set()
    for trial in range(24):
        W, H = rng.randrange(44, 56), rng.randrange(40, 50)
        pts = rng.sample([(x, y) for x in range(13, W - 13, 4) for y in range(13, H - 13, 4)], 4)
        scene = wr.WallScene(W, H, False, [], tasks=[(pts[0], pts[1], 'a', 'b'),
                                                     (pts[2], pts[3], 'c', 'd')])
        scene.obstacles = [wr.Rect(rng.randrange(12, W - 14), rng.randrange(12, H - 14), 2, 3,
                                   'pier') for _ in range(3)]
        # 奇数次试验里线盒一直接到墙底：槽线只能从上方绕过，类别被限制住
        scene.task_boxes = [tuple(wr.Rect(x, 0, 1, y + 1, 'pier') if trial % 2 else
                                  wr.Rect(x, y, 1, 1, 'pier') for x, y in t[:2])
                            for t in scene.tasks]
        r, run = rng.choice((0, 1, 2, 3)), rng.choice((7, 9, 14))
        rc = mr.RouteClasses(scene, ROBOT, restrict_to_reach=False,
                             params=dict(bend_radius=r, max_run_x=run))
        for k in (0, 1):
            ref = reference_classes(rc, k, r, (run, H))
            assert set(rc.classes(k)) == ref, (trial, k)
            seen |= {len(ref)}
    assert seen >= {1, 2}


# --- 就近接线 ---------------------------------------------------------------------
def test_nearest_feeds(planner):
    routable = tp.standalone_routable(planner, ROBOT)

    def total(s):
        return sum(abs(a[0] - b[0]) + abs(a[1] - b[1]) for a, b, _, _ in s.tasks)

    changed = 0
    for seed in range(30):
        a = wall(seed, planner)
        b = wg.nearest_feeds(a, routable)
        assert [t[1] for t in b.tasks] == [t[1] for t in a.tasks]       # 新点位不变
        assert b.circuits == a.circuits
        assert total(b) <= total(a)
        assert len({t[0] for t in b.tasks}) == len(b.tasks)             # 一个点位只引一条槽
        assert all(routable(b, k) for k in range(len(b.tasks)))
        for t, boxes in zip(b.tasks, b.task_boxes):                     # 线盒与起点一致
            assert (boxes[0].x + wg.BOX // 2, boxes[0].y + wg.BOX // 2) == t[0]

        def boxes(s):
            return sorted((o.x, o.y, o.w, o.h) for o in
                          s.obstacles + [x for t in s.task_boxes for x in t])

        assert boxes(a) == boxes(b)                                     # 墙上的线盒一个不多不少
        changed += b.tasks != a.tasks
    assert changed >= 5


def test_negotiation_parameters_are_finite():
    opt = mr.Negotiation()
    assert math.isfinite(opt.present * opt.growth ** opt.iterations)


# --- 停靠站划分的共用窗口边界 ---------------------------------------------------------
def test_separate_partition_matches_brute_force():
    """各横段可在不同位置分界时的精确划分（shared_window_check）与枚举全部站位一致."""
    rng = random.Random(7)
    checked = 0
    for _ in range(250):
        w, width = rng.choice((2, 3, 4)), rng.randrange(4, 11)
        runs = [tuple(sorted(rng.sample(range(width), 2))) for _ in range(rng.randrange(1, 5))]
        verts = [rng.randrange(width) for _ in range(rng.randrange(0, 3))]
        t_station, t_piece = rng.choice((1.0, 3.0, 5.0)), rng.choice((0.5, 2.0, 4.0))
        start, speed = rng.uniform(-2, width + 2), rng.choice((0.5, 2.0, 10.0))

        def travel(first, last):
            return (min(abs(start - first), abs(start - last)) + last - first) / speed

        xs = [x for r in runs for x in r] + verts
        lo, hi = min(xs), max(xs)
        if hi - lo <= w:                # 一站放得下，站位在可行范围内滑动，另行处理
            continue
        t, wins = sw.separate_optimum(runs, verts, w, t_station, t_piece, travel)
        best = math.inf
        for k in range(1, hi - lo + w + 2):
            if k * t_station + t_piece * (len(runs) + len(verts)) >= best:
                break
            for pos in itertools.combinations(range(lo - w, hi + 1), k):
                n = sw.pieces_needed(pos, runs, verts, w)
                if n is not None:
                    best = min(best, k * t_station + t_piece * n + travel(pos[0], pos[-1]))
        assert t == pytest.approx(best, abs=1e-9), (runs, verts, w)
        assert sw.pieces_needed(wins, runs, verts, w) is not None
        checked += 1
    assert checked > 150
