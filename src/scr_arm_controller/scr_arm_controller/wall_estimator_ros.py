"""
墙面相对状态估计的 ROS 接口：里程计预测 + 激光 / 定位标记更新（WallEKF），带延迟补偿.

延迟补偿（与 Nav2 opennav_docking 把检测位姿按时间戳经 TF 变换到固定系的做法相同）：
每个测量都带采集时间戳 t_m。保存里程计位姿历史，插值得到 t_m 与当前时刻的底盘位姿，
把测量从 t_m 时刻的 base_link 变换到当前时刻的 base_link 后再做更新。这样滤波器状态
始终对应“最新里程计时刻”，相机 / 激光 / 处理延迟不会在运动中引入滞后偏差。

标记短时丢失（遮挡、出视野）时只做里程计预测与激光更新，σ_u 随运动距离增长；
控制环继续运行，σ_u 超过阈值或丢失时间过长时由调用方停车。

多标记：标记地图（tag_map.TagMap）给出每个标记在墙面坐标中的位置，画面中的每个地图内
标记都参与更新；odom_since_fix 记录自上次接受标记更新以来的沿墙里程计行程，供任务层
判断是否需要回到标记重新对位。每个周期的估计发布在 /task_skills/wall_estimate。

数据时效：odom_age() 与 wall_age() 给出里程计历史、墙面更新距当前时刻的滞后，墙面闭环据此
停车或中止（task_skills.run_wall_servo）。订阅应挂在独立线程的节点上（background_node）。

标记地图在线估计（estimate_tag_map，默认开启）：非参考标记的沿墙位置作为 EKF 状态
（tag_map_slam.TagMapEKF），地图中的位置只作先验；估计（均值 + 协方差）按 map_output
定期写成地图 YAML，下一遍作业把它作为 tag_map 载入即为带协方差的先验。
"""
import bisect
import math
import os
import threading
from collections import deque

import numpy as np
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.time import Time

from scr_arm_controller.tag_map import TagMap
from scr_arm_controller.tag_map_slam import TagMapEKF
from scr_arm_controller.wall_ekf import WallEKF

try:
    from scr_interfaces.msg import WallEstimate
except ImportError:            # 只用纯算法部分（单元测试）时不需要消息包
    WallEstimate = None


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def relative_pose(a, b):
    """位姿 a → b 的相对变换，表示在 a 的机体系中：(dx, dy, dyaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    ex, ey = b[0] - a[0], b[1] - a[1]
    dyaw = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
    return c * ex + s * ey, -s * ex + c * ey, dyaw


class WallStateEstimator:
    """
    挂在节点上：订阅里程计（默认 /odom）建立位姿历史，step() 时预测并融合新测量.

    里程计回调与 step() 可以在不同线程：位姿历史由 _lock 保护。
    """

    # 里程计队列深度：处理不过来时只留最新的两帧，不积压成滞后；位姿历史按时间戳插值，缺几帧
    # 没有影响。接收线程得不到处理器时间的部分另计，实际滞后以 odom_age() 为准
    ODOM_DEPTH = 2
    # 激光与图像比最新一帧里程计新出不超过这么多秒时按最近的速度外推；更新的帧留待里程计追上
    MAX_AHEAD = 0.05
    # 视场内只有一个平面时，墙面拟合残差在相邻光束间的相关系数（多帧平均）低于此值
    SINGLE_PLANE_CORR = 0.15

    def __init__(self, node, servo, history=4.0, odom_topic='/odom', tag_map=None,
                 estimate_scale=False, scale_init=0.0, scale_sigma=0.05,
                 estimate_topic='/task_skills/wall_estimate', estimate_tag_map=False,
                 map_prior_sigma=None, map_prior_cov=None, map_output=None,
                 map_save_period=5.0, map_floor=0.0):
        self.node = node
        self.servo = servo
        self.tag_map = tag_map if tag_map is not None else TagMap.single(servo.tag_id)
        self.estimate_tag_map = bool(estimate_tag_map) and len(self.tag_map) > 1
        if self.estimate_tag_map:
            self.ekf = TagMapEKF(self.tag_map, prior_sigma=map_prior_sigma,
                                 prior_cov=map_prior_cov, map_floor=map_floor,
                                 estimate_scale=estimate_scale,
                                 scale_init=scale_init, scale_sigma=scale_sigma)
        else:
            self.ekf = WallEKF(estimate_scale=estimate_scale, scale_init=scale_init,
                               scale_sigma=scale_sigma)
        self.map_output = os.path.expanduser(map_output) if map_output else None
        self.map_save_period = float(map_save_period)
        self._map_saved_at = None
        self._map_dirty = False
        self.odom_since_fix = 0.0          # 自上次接受标记更新以来的沿墙里程计行程（米）
        self.tag_ids_seen = set()          # 自上次 reset_tag_log() 以来接受过更新的标记
        self.odom_bias = (0.0, 0.0, 0.0)   # 实验用：与任务节点相同的里程计漂移注入
        self.history = history
        self._hist = deque()               # (t 秒, (x, y, yaw), twist (vx, vy, wz))
        self._lock = threading.Lock()
        # 判断数据时效用的时钟：取各节点仿真时钟中最新的一个（单个节点的 /clock 也可能滞后）
        self.time_sources = [node]
        self.last_scan_time = None         # 最近一帧用于拟合墙面的激光的时间戳（秒）
        self.last_wall_time = None         # 其中最近一次被滤波器接受的激光帧的时间戳（秒）
        self.odom_since_wall = 0.0         # 自上次接受墙面更新以来的里程计行程（米）
        self._refused = []                 # 自那以后被拒收的拟合与估计之差 (Δd, Δψ, 残差相关)
        self.reset_lag_stats()
        self._last_pose = None
        self._last_wall = None
        self._last_tag = None
        self.use_tag = True                # False：只用里程计 + 激光（多站执行的站间移动）
        self.u_known = False               # 是否已由标记确定过沿墙位置
        self.last_tag_time = None          # 最近一次接受标记更新的时刻（秒）
        self.tag_reject_streak = 0
        self.reacquire_after = 15          # 连续拒收这么多帧标记后重新初始化 u
        node.create_subscription(Odometry, odom_topic, self._on_odom, self.ODOM_DEPTH)
        self._pub = (node.create_publisher(WallEstimate, estimate_topic, 10)
                     if WallEstimate is not None and estimate_topic else None)

    # ---------- 里程计历史 ----------
    def _on_odom(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        p = msg.pose.pose
        bx, by, byaw = self.odom_bias
        pose = (p.position.x + bx, p.position.y + by, _yaw(p.orientation) + byaw)
        tw = msg.twist.twist
        with self._lock:
            self._hist.append((t, pose, (tw.linear.x, tw.linear.y, tw.angular.z)))
            while self._hist and t - self._hist[0][0] > self.history:
                self._hist.popleft()

    def _snapshot(self):
        """位姿历史的副本：读取期间里程计回调可能正在改写 deque."""
        with self._lock:
            return list(self._hist)

    def pose_at(self, t, hist=None):
        """
        插值得到 t 时刻的里程计位姿；超出历史范围返回 None.

        t 比最新一帧新、但不超过 MAX_AHEAD 时按最近 0.1 s 的平均速度外推（直接取最新一帧等于
        忽略这段时间的运动，0.15 m/s 时相差可达 7 mm）。
        """
        hist = self._snapshot() if hist is None else hist
        if not hist:
            return None
        ts = [h[0] for h in hist]
        if t > ts[-1] + self.MAX_AHEAD or t < ts[0]:
            return None
        i = bisect.bisect_left(ts, t)
        if i >= len(ts):
            (x, y, a), dt = hist[-1][1], t - ts[-1]
            vx, vy, wz = self.velocity(0.1, hist)
            c, s = math.cos(a), math.sin(a)
            return x + (c * vx - s * vy) * dt, y + (s * vx + c * vy) * dt, a + wz * dt
        if i == 0 or ts[i] == t:
            return hist[i][1]
        (t0, a, _), (t1, b, _) = hist[i - 1], hist[i]
        w = (t - t0) / max(t1 - t0, 1e-9)
        dyaw = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
        return (a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1]), a[2] + w * dyaw)

    def velocity(self, window=0.5, hist=None):
        """
        底盘实测速度 (vx, vy, wz)（base_link）：最近 window 秒里程计位移 / 时间.

        不直接用 /odom 的 twist：力控底盘插件的 twist 取自连杆瞬时速度，静止时也有
        ±7 mm/s、±0.3°/s 的抖动（关节 PID 与接触力引起的微振动，位移只有微米级），
        用它判断“已静止”会一直不成立。位移差分相当于 window 内的平均速度。
        """
        hist = self._snapshot() if hist is None else hist
        if not hist:
            return (0.0, 0.0, 0.0)
        t1, p1, _ = hist[-1]
        p0 = self.pose_at(t1 - window, hist)
        if p0 is None:
            t0, p0, _ = hist[0]
            window = t1 - t0
        if window <= 1e-6:
            return (0.0, 0.0, 0.0)
        dx, dy, dyaw = relative_pose(p0, p1)
        return dx / window, dy / window, dyaw / window

    def now(self):
        hist = self._snapshot()
        return hist[-1][0] if hist else None

    # ---------- 数据时效 ----------
    def clock_now(self):
        """各时间源中最新的仿真时间（秒）."""
        return max(n.get_clock().now().nanoseconds * 1e-9 for n in self.time_sources)

    def odom_age(self):
        """最新一帧里程计距当前时刻的滞后（秒）；没有里程计时为无穷大."""
        t = self.now()
        return math.inf if t is None else max(self.clock_now() - t, 0.0)

    def scan_age(self):
        """最近一帧用于拟合墙面的激光距当前时刻的时间（秒），不论是否被接受；没有时为无穷大."""
        return (math.inf if self.last_scan_time is None
                else max(self.clock_now() - self.last_scan_time, 0.0))

    def wall_age(self):
        """最近一次被接受的墙面更新距当前时刻的时间（秒）；还没有时为无穷大."""
        return (math.inf if self.last_wall_time is None
                else max(self.clock_now() - self.last_wall_time, 0.0))

    def reset_lag_stats(self):
        self._lag = [0, 0, 0.0]            # 周期数、里程计滞后超过 0.1 s 的周期数、最大滞后

    def lag_stats(self):
        """自上次清零以来 step() 时的里程计滞后：(周期数, 超过 0.1 s 的周期数, 最大值 秒)."""
        return tuple(self._lag)

    # ---------- 控制 ----------
    def tag_u(self, tag_id):
        """标记的沿墙位置：在线估计时取当前估计，否则取地图."""
        return self.ekf.tag_u(tag_id) if self.estimate_tag_map else self.tag_map.u[tag_id]

    def save_map(self, force=False):
        """把在线估计的地图（均值 + 协方差）写到 map_output（未开启或未设置时不做）."""
        if not (self.estimate_tag_map and self.map_output) or not (self._map_dirty or force):
            return None
        t = self.now()
        if not force and self._map_saved_at is not None and t is not None and \
                t - self._map_saved_at < self.map_save_period:
            return None
        import yaml
        est = self.ekf.map_estimate()
        d = os.path.dirname(self.map_output)
        if d:
            os.makedirs(d, exist_ok=True)
        tmp = self.map_output + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write('# 标记地图在线估计（均值 + 协方差），可直接作为下一遍的 tag_map 先验\n')
            yaml.safe_dump(est.to_dict(), f, allow_unicode=True, sort_keys=False)
        os.replace(tmp, self.map_output)
        self._map_saved_at, self._map_dirty = t, False
        items = [f'ID {i} u = {m:.4f} ± {s * 1000:.2f} mm'
                 for i, m, s in zip(est.ids, est.mean, est.sigma())]
        self.node.get_logger().info('标记地图估计：' + ', '.join(items)
                                    + f'（首次观测重新初始化累计 {self.ekf.reinit_count} 次）')
        return self.map_output

    def flush_map(self):
        """
        立即写出尚未写出的地图估计（不受 map_save_period 限制）；没有新更新时不写.

        save_map() 按 map_save_period 限频，且只在接受了非参考标记的周期被调用：一段作业中
        最后几次更新若落在限频窗口内就不会写出。Gazebo 验证中最后一站才第一次看到的标记
        （ID 4）因此在输出文件中停留在先验值。技能结束、每站测量残差之后与节点关闭时调用本函数。
        """
        return self.save_map(force=True) if self._map_dirty else None

    def reset(self):
        """开始新一次对位：清空 (d, u, ψ)（横移比例修正 s 与在线估计的地图保留）."""
        self.flush_map()
        self.ekf.clear()
        self.odom_since_fix = 0.0
        # 计数清零但保留全部键：TagMapEKF 另有 tag_pair / tag_init，整体替换成两个键会使
        # 之后首次观测的重新初始化抛出 KeyError（Gazebo 验证中两个标记、不估计比例时出现）
        self.ekf.stats = {k: ([0, 0] if isinstance(v, list) else 0)
                          for k, v in self.ekf.stats.items()}
        self._last_pose = None
        self._last_wall = None
        self._last_tag = None
        self.last_wall_time = None
        self.odom_since_wall = 0.0
        self._refused = []
        self.u_known = False
        self.last_tag_time = None
        self.tag_reject_streak = 0

    def set_offset(self, d=0.0, u=0.0, psi=0.0):
        """零位标定偏置（传感器指示值 − 真值，见 WallEKF）."""
        self.ekf.offset = np.array([d, u, psi], dtype=float)

    def rebase_u(self, u=0.0):
        """把当前位置的沿墙坐标设为 u（第一版语义：以停车位姿为参照原点）."""
        if self.ekf.initialized:
            self.ekf.x[1] = u
            self.ekf.P[1, :] = 0.0
            self.ekf.P[:, 1] = 0.0
            self.ekf.P[1, 1] = 1e-8
            self.u_known = True

    def state(self):
        """(d, u, ψ) 的估计；未初始化时为 None."""
        return None if not self.ekf.initialized else self.ekf.x[:3].copy()

    def unseen_rotation(self, n=8):
        """
        最近 n 帧墙面拟合连续被拒收，且说明底盘有里程计没有反映的转动 → 朝向差（rad），否则 None.

        依据：视场内只有一个平面，离墙距离与估计相近而朝向不同。门扇、壁柱与墙面平行，全部
        进入视场后只有距离不同；它们的边缘在视场内时有两个面，拟合残差在相邻光束间相关。
        """
        if len(self._refused) < n:
            return None
        dd, dpsi, corr = np.mean(self._refused[-n:], axis=0)
        same_wall = corr < self.SINGLE_PLANE_CORR and abs(dd) < 0.03
        return float(dpsi) if same_wall and abs(dpsi) > math.radians(1.0) else None

    def reconcile_wall(self, fits):
        """
        底盘静止期间的一组墙面拟合（step() 的 info['fit']）与估计不一致时，改用这组拟合.

        单帧检验（99 % 门限）只拒收 1.2° 以上的朝向偏差，更小的偏差时有一两帧通过，估计几乎
        不动；n 帧平均后噪声降到 1/√n，0.3° 左右即可分辨。不一致时按平均值重新确定 d 与 ψ
        （u 没有新的测量，保留），返回改动量 (Δd, Δψ)。一致时，或视场内不止一个平面（门扇、
        壁柱的边缘，拟合本身有偏差，平均不能消除）时不改动，返回 None。
        """
        if len(fits) < 3 or not self.ekf.initialized:
            return None
        if np.mean([f[3] for f in fits]) > self.SINGLE_PLANE_CORR:
            return None
        dist, phi = np.mean([f[:2] for f in fits], axis=0)
        R = np.mean([f[2] for f in fits], axis=0) / len(fits)
        diff, nis = self.ekf.check_wall(dist, phi, R)
        if nis <= self.ekf.gate:
            return None
        self.ekf.set_wall(dist, phi, R)
        return float(diff[0]), float(-diff[1])

    def reset_tag_log(self):
        """开始统计新一段（例如一个停靠站）中接受过更新的标记."""
        self.tag_ids_seen = set()

    # ---------- 主循环一步 ----------
    def _to_now(self, stamp, now_pose):
        """t_m 时刻 base_link → 当前 base_link 的变换 (R 2×2, t 2)，或 None."""
        t_m = stamp.nanoseconds * 1e-9
        pm = self.pose_at(t_m)
        if pm is None:
            return None
        dx, dy, dyaw = relative_pose(now_pose, pm)     # t_m 位姿在当前机体系中
        dy = self.ekf.correct_increment(dy)              # 横移比例修正（估计 s 时）
        c, s = math.cos(dyaw), math.sin(dyaw)
        return np.array([[c, -s], [s, c]]), np.array([dx, dy])

    def step(self):
        """预测 + 融合本周期的新测量. 返回 (状态 or None, 状态说明 dict)."""
        info = {'wall': None, 'tag': None}
        hist = self._snapshot()
        if not hist:
            return None, info
        now_pose = hist[-1][1]
        ekf = self.ekf
        age = max(self.clock_now() - hist[-1][0], 0.0)
        self._lag[0] += 1
        self._lag[1] += age > 0.1
        self._lag[2] = max(self._lag[2], age)

        if ekf.initialized and self._last_pose is not None:
            u0, step = ekf.x[1], relative_pose(self._last_pose, now_pose)
            ekf.predict(*step)
            self.odom_since_fix += abs(ekf.x[1] - u0)
            self.odom_since_wall += math.hypot(step[0], step[1])
        self._last_pose = now_pose

        # 激光墙面：取能与里程计对齐的最新一帧
        newest = hist[-1][0] + self.MAX_AHEAD
        scan = self.servo.newest_scan(newest)
        if scan is None:
            wall, why = None, '没有能与里程计对齐的激光'
        else:
            self.last_scan_time = Time.from_msg(scan.header.stamp).nanoseconds * 1e-9
            wall, why = self.servo.wall_in_base(scan)
        if wall is not None and (self._last_wall is None or wall['stamp'] > self._last_wall):
            T = self._to_now(wall['stamp'], now_pose)
            if T is not None:
                self._last_wall = wall['stamp']
                R, t = T
                n = R @ np.array(wall['normal'])
                dist = wall['distance'] + float(n @ t)
                phi = math.atan2(n[1], n[0])
                info['fit'] = (dist, phi, wall['cov'], wall['corr'])
                if not ekf.initialized:
                    d, u, psi, _ = WallEKF.init_from((dist, phi), offset=ekf.offset)
                    ekf.reset(d, u, psi)
                    ok, info['wall'] = True, 'init'
                else:
                    diff, _ = ekf.check_wall(dist, phi, wall['cov'])
                    ok, nis = ekf.update_wall(dist, phi, wall['cov'])
                    info['wall'] = 'ok' if ok else f'rejected (NIS {nis:.1f})'
                    self._refused.append((diff[0], -diff[1], wall['corr']))
                if ok:
                    self.last_wall_time = wall['stamp'].nanoseconds * 1e-9
                    self.odom_since_wall = 0.0
                    self._refused = []
            else:
                info['wall'] = '时间戳超出里程计历史'
        elif wall is None:
            info['wall'] = why

        if not ekf.initialized or not self.use_tag:
            self._publish(info)
            return self.state(), info

        # 定位标记（AprilTag：地图内全部标记；色块：只有参考标记）
        if self.servo.detector == 'apriltag':
            ms, why = self.servo.tags_in_base(stamp_after=self._last_tag, not_after=newest)
        elif wall is not None:
            m, why = self.servo.blob_in_base(wall, stamp_after=self._last_tag)
            ms = [] if m is None else [dict(m, id=self.tag_map.reference_id)]
        else:
            ms, why = [], '无墙面，色块无法求交'
        ms = [m for m in ms if m['id'] in self.tag_map]
        if not ms:
            info['tag'] = why or '画面中没有地图内的标记'
            self._publish(info)
            return self.state(), info
        self._last_tag = ms[0]['stamp']
        T = self._to_now(ms[0]['stamp'], now_pose)
        if T is None:
            info['tag'] = '时间戳超出里程计历史'
            self._publish(info)
            return self.state(), info
        R, t = T
        obs = []
        for m in ms:
            obs.append((m['id'], R @ m['p'][:2] + t, R @ m['cov'][:2, :2] @ R.T))
        if not self.u_known:
            # 首次看到标记：保留激光给出的 d、ψ，由离画面中心最近的标记反解 u
            i0, p0, _ = min(obs, key=lambda o: abs(o[1][1]))
            _, u, _, _ = WallEKF.init_from((ekf.x[0] + ekf.offset[0], -(ekf.x[2] + ekf.offset[2])),
                                           p0, offset=ekf.offset, u_tag=self.tag_u(i0))
            ekf.x[1] = u
            ekf.P[1, :] = 0.0
            ekf.P[:, 1] = 0.0
            ekf.P[1, 1] = 0.01 ** 2
            self.u_known = True
        accepted, nis_max = [], 0.0
        for i, p, cov in obs:
            if self.estimate_tag_map:
                ok, nis = ekf.update_tag_id(p, cov, i)
            else:
                ok, nis = ekf.update_tag(p, cov, u_tag=self.tag_map.u[i],
                                         sigma_map=self.tag_map.sigma(i))
            nis_max = max(nis_max, nis)
            if ok:
                accepted.append(i)
        info['tag_obs'] = [(i, p, i in accepted) for i, p, _ in obs]
        info['tag_ids'] = accepted
        if accepted:
            self.tag_reject_streak = 0
            self.last_tag_time = self.now()
            self.odom_since_fix = 0.0
            self.tag_ids_seen.update(accepted)
            info['tag'] = 'ok'
            if self.estimate_tag_map and any(i != self.tag_map.reference_id for i in accepted):
                self._map_dirty = True
                self.save_map()
        else:
            self.tag_reject_streak += 1
            info['tag'] = f'rejected (NIS {nis_max:.1f})'
            if self.tag_reject_streak >= self.reacquire_after:
                # 持续不一致：认为滤波器的 u 已失效（例如被外力推动），由标记重新初始化
                self.u_known = False
                self.tag_reject_streak = 0
                info['tag'] = 'reacquire'
        self._publish(info)
        return self.state(), info

    def _publish(self, info):
        """发布本周期的估计（实验记录与数据包用）."""
        if self._pub is None or not self.ekf.initialized:
            return
        ekf = self.ekf
        msg = WallEstimate()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        sig = ekf.sigma()
        msg.d, msg.u, msg.psi = (float(v) for v in ekf.x[:3])
        msg.sigma_d, msg.sigma_u, msg.sigma_psi = (float(v) for v in sig)
        msg.scale_estimated = ekf.estimate_scale
        msg.lateral_scale, msg.sigma_scale = ekf.scale
        msg.odom_since_fix = float(self.odom_since_fix)
        msg.u_known = bool(self.u_known)
        msg.wall_ok = info.get('wall') in ('ok', 'init')
        msg.tag_state = str(info.get('tag'))
        for i, p, ok in info.get('tag_obs', []):
            msg.tag_ids.append(int(i))
            msg.tag_positions.append(Point(x=float(p[0]), y=float(p[1]), z=0.0))
            msg.tag_accepted.append(bool(ok))
        self._pub.publish(msg)
