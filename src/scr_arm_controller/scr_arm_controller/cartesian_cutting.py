#!/usr/bin/env python3
"""笛卡尔空间切割控制 - 指定相对于base_link的坐标进行切割"""

import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration as DurationMsg
from builtin_interfaces.msg import Time as TimeMsg
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from trajectory_msgs.msg import JointTrajectoryPoint

from scr_arm_controller.arm_trajectory import plan_trajectory


class CartesianCuttingController(Node):
    RESULT_MARGIN = 10.0        # 秒：等待接受 / 等待结果超出轨迹时长的余量

    def __init__(self):
        super().__init__('cartesian_cutting_controller')
        self.should_abort = None        # 调用方的中止请求（返回 bool 的函数），等待期间检查

        # 创建Action客户端
        self._action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )

        self.get_logger().info('等待action服务器...')
        self._action_client.wait_for_server()
        self.get_logger().info('已连接到action服务器')

        # 关节名称
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']

        # 控制器状态（连续轨迹的起点与时间基准）。控制器以 50 Hz 发布，时间戳取自 /clock，
        # 因此也受 /clock 节拍的限制（gazebo_ros 默认 10 Hz，本项目设为 100 Hz）。队列深度 1：
        # 本节点只在等待动作结果时处理回调，其间积压的旧消息不需要保留
        self._arm_state = None          # (时间戳 秒, [j1, j2, j3, j4])
        self._arm_state_count = 0
        self.create_subscription(JointTrajectoryControllerState,
                                 '/arm_controller/controller_state', self._on_arm_state, 1)

        # 关节限位
        self.joint_limits = {
            'joint1': (-0.35, 0.2),
            'joint2': (-0.08, 0.06),
            'joint3': (-0.045, 0.02),
            'joint4': (-1.57, 1.57)
        }

        # 计算笛卡尔空间的工作范围（相对于base_link）
        # 初始位置: X=0.537m, Y≈0m, Z=0.507m
        self.x0 = 0.53677
        self.y0 = -0.00015
        self.z0 = 0.50679

        # 笛卡尔空间限位（基于关节限位计算）
        # 与 inverse_kinematics 一致：x = x0 - j3，y = y0 - j2（已用 TF 实测验证）
        self.cartesian_limits = {
            'x': (self.x0 - self.joint_limits['joint3'][1],     # joint3控制X，反向
                  self.x0 - self.joint_limits['joint3'][0]),
            'y': (self.y0 - self.joint_limits['joint2'][1],     # joint2控制Y，反向
                  self.y0 - self.joint_limits['joint2'][0]),
            'z': (self.z0 + self.joint_limits['joint1'][0],     # joint1控制Z
                  self.z0 + self.joint_limits['joint1'][1])
        }

        self.get_logger().info('笛卡尔空间工作范围（相对于base_link）:')
        self.get_logger().info(f'  X: [{self.cartesian_limits["x"][0]:.4f}, '
                               f'{self.cartesian_limits["x"][1]:.4f}] m')
        self.get_logger().info(f'  Y: [{self.cartesian_limits["y"][0]:.4f}, '
                               f'{self.cartesian_limits["y"][1]:.4f}] m')
        self.get_logger().info(f'  Z: [{self.cartesian_limits["z"][0]:.4f}, '
                               f'{self.cartesian_limits["z"][1]:.4f}] m')

    def inverse_kinematics(self, x, y, z, rotation=0.0):
        """
        逆运动学求解

        输入: 相对于base_link的目标位置 (x, y, z) 和旋转角度
        输出: 关节值 [j1, j2, j3, j4] 或 None（如果无解）

        根据正向运动学分析：
        - joint1 影响 Z 轴
        - joint2 影响 Y 轴
        - joint3 影响 X 轴
        - joint4 是旋转
        """
        # 计算需要的关节位移
        # joint3 控制 X 轴（关节值增加 → X减少）
        j3 = -(x - self.x0)

        # joint2 控制 Y 轴（关节值增加 → Y减少）
        j2 = -(y - self.y0)

        # joint1 控制 Z 轴（关节值增加 → Z增加）
        j1 = z - self.z0

        # joint4 是旋转
        j4 = rotation

        # 检查关节限位（增加小容差避免浮点数精度问题）
        joints = [j1, j2, j3, j4]
        tolerance = 0.001  # 1mm 或 0.001 rad 的容差
        for i, (joint_name, value) in enumerate(zip(self.joint_names, joints)):
            lower, upper = self.joint_limits[joint_name]
            if value < (lower - tolerance) or value > (upper + tolerance):
                self.get_logger().error(
                    f'{joint_name} 超出限位: {value:.4f} (范围: [{lower}, {upper}])'
                )
                # 同时显示笛卡尔空间的限位
                if joint_name == 'joint1':
                    self.get_logger().error(
                        f'  对应Z轴范围: [{self.cartesian_limits["z"][0]:.4f}, '
                        f'{self.cartesian_limits["z"][1]:.4f}]'
                    )
                elif joint_name == 'joint2':
                    self.get_logger().error(
                        f'  对应Y轴范围: [{self.cartesian_limits["y"][0]:.4f}, '
                        f'{self.cartesian_limits["y"][1]:.4f}]'
                    )
                elif joint_name == 'joint3':
                    self.get_logger().error(
                        f'  对应X轴范围: [{self.cartesian_limits["x"][0]:.4f}, '
                        f'{self.cartesian_limits["x"][1]:.4f}]'
                    )
                return None

            # 如果超出但在容差内，钳制到限位
            if value < lower:
                joints[i] = lower
            elif value > upper:
                joints[i] = upper

        return joints

    def check_reachability(self, x, y, z, rotation=0.0):
        """检查目标点是否可达"""
        joints = self.inverse_kinematics(x, y, z, rotation)
        if joints is None:
            return False, None
        return True, joints

    def print_workspace_info(self):
        """打印工作空间信息"""
        self.get_logger().info('\n' + '='*60)
        self.get_logger().info('机械臂工作空间信息')
        self.get_logger().info('='*60)
        self.get_logger().info('\n初始位置（所有关节=0）:')
        self.get_logger().info(f'  X = {self.x0:.5f} m')
        self.get_logger().info(f'  Y = {self.y0:.5f} m')
        self.get_logger().info(f'  Z = {self.z0:.5f} m')

        self.get_logger().info('\n笛卡尔空间工作范围:')
        x_range = self.cartesian_limits['x']
        y_range = self.cartesian_limits['y']
        z_range = self.cartesian_limits['z']
        self.get_logger().info(f'  X: [{x_range[0]:.5f}, {x_range[1]:.5f}] m (范围: '
                               f'{x_range[1]-x_range[0]:.5f} m)')
        self.get_logger().info(f'  Y: [{y_range[0]:.5f}, {y_range[1]:.5f}] m (范围: '
                               f'{y_range[1]-y_range[0]:.5f} m)')
        self.get_logger().info(f'  Z: [{z_range[0]:.5f}, {z_range[1]:.5f}] m (范围: '
                               f'{z_range[1]-z_range[0]:.5f} m)')

        self.get_logger().info('\n关节限位:')
        for joint_name, (lower, upper) in self.joint_limits.items():
            self.get_logger().info(f'  {joint_name}: [{lower:+.5f}, {upper:+.5f}]')
        self.get_logger().info('='*60 + '\n')

    def move_to_joints(self, joint_positions, duration=3.0):
        """移动到指定关节位置"""
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = joint_positions
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration - int(duration)) * 1e9)

        goal_msg.trajectory.points = [point]

        self.get_logger().info(f'发送目标: {joint_positions}')
        marks = [self._mark()]
        outcome, _ = self._execute_goal(goal_msg, duration, marks)
        if outcome == 'done':
            self._log_timing(duration, marks)
        return outcome == 'done'

    def _wait(self, future, sim_limit, should_abort=None):
        """
        处理本节点回调直到 future 完成 → 'done' / 'aborted' / 'timeout'.

        时限按仿真时间计；另有 10 倍的墙钟上限，仿真时钟停走时也能返回。
        """
        w0, s0 = self._mark()
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            if should_abort is not None and should_abort():
                return 'aborted'
            w, s = self._mark()
            if s - s0 > sim_limit or w - w0 > 10.0 * sim_limit:
                return 'timeout'
        return 'done' if future.done() else 'aborted'

    def _execute_goal(self, goal_msg, duration, marks, on_accept=None, should_abort=None):
        """
        发送一个轨迹目标并等到结束 → (结局, error_code).

        结局：'done'（控制器报告成功）/ 'rejected' / 'failed'（控制器报告失败）/
        'aborted'（should_abort() 为真，目标已请求取消）/ 'timeout'。
        等待接受与等待结果都有时限（RESULT_MARGIN）：动作的响应偶尔晚到约 3 s，时限取在它
        之上；真正丢失的响应不会让技能一直等下去。
        """
        log = self.get_logger()
        should_abort = should_abort or self.should_abort
        future = self._action_client.send_goal_async(goal_msg)
        state = self._wait(future, self.RESULT_MARGIN)
        marks.append(self._mark())
        if state != 'done':
            log.error(f'等待控制器接受目标：{state}')
            self._cancel_late_goal(future, should_abort)
            return state, None
        goal_handle = future.result()
        if not goal_handle.accepted:
            log.error('目标被拒绝')
            return 'rejected', None
        if on_accept is not None:
            on_accept()
        result_future = goal_handle.get_result_async()
        state = self._wait(result_future, duration + self.RESULT_MARGIN, should_abort)
        marks.append(self._mark())
        if state != 'done':
            goal_handle.cancel_goal_async()
            if state == 'timeout':
                log.error(f'轨迹结果超时（时长 {duration:.1f} s + {self.RESULT_MARGIN:.0f} s），已取消')
            return state, None
        code = result_future.result().result.error_code
        if (result_future.result().status != GoalStatus.STATUS_SUCCEEDED
                or code != FollowJointTrajectory.Result.SUCCESSFUL):
            log.error(f'轨迹执行失败：status = {result_future.result().status}，'
                      f'error_code = {code}')
            return 'failed', code
        return 'done', code

    def _cancel_late_goal(self, future, should_abort=None):
        """
        时限内没有等到应答的目标：再等一段时间，被接受就立即取消，不留下无人等待的运动.

        本节点只在等待期间处理回调，挂在 future 上的回调要到下一次等待才会执行，因此先在
        返回之前再等一段；仍没有应答或已请求取消时才留给回调处理。
        """
        def cancel(f):
            if f.result() is not None and f.result().accepted:
                self.get_logger().warn('目标在时限之后才被接受，请求取消')
                return f.result().cancel_goal_async()
            return None

        if self._wait(future, 2.0 * self.RESULT_MARGIN, should_abort) == 'done':
            request = cancel(future)
            if request is not None:
                self._wait(request, 1.0)
        else:
            self.get_logger().error('控制器始终没有应答，无法确认目标是否已被接受')
            future.add_done_callback(cancel)

    def _mark(self):
        """(墙钟, 仿真时间) 秒，用于轨迹目标往返的计时."""
        clock = getattr(self, 'time_source', self).get_clock()
        return time.time(), clock.now().nanoseconds * 1e-9

    def _log_timing(self, duration, marks):
        """
        一个轨迹目标的往返计时：发送 → 被接受 → 收到结果，墙钟与仿真时间各一组.

        逐点执行时每个点一个目标；“结果 − 发送”的仿真时间减去轨迹时长即这一点的额外耗时。
        与控制器日志（Received / Accepted new action goal、Goal reached）按墙钟对齐后，
        可以看出额外的时间花在哪一段（docs/experiments/execution_issues 第 3 节）。
        """
        (w0, s0), (w1, s1), (w2, s2) = marks
        self.get_logger().info(
            f'轨迹计时: 时长 {duration:.3f} s，发送→接受 {1e3 * (w1 - w0):.0f} ms 墙钟 / '
            f'{1e3 * (s1 - s0):.0f} ms 仿真，接受→结果 {w2 - w1:.3f} s 墙钟 / '
            f'{s2 - s1:.3f} s 仿真，额外 {s2 - s0 - duration:+.3f} s 仿真 '
            f'(发送 {s0:.3f}，结果 {s2:.3f})')

    def _on_arm_state(self, msg):
        try:
            q = [msg.feedback.positions[msg.joint_names.index(n)] for n in self.joint_names]
        except (ValueError, IndexError):
            return
        self._arm_state = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, q)
        self._arm_state_count += 1

    def wait_arm_state(self, timeout=2.0):
        """等调用之后收到的第一条控制器状态，返回 (时间戳 秒, 实际关节位置) 或 None."""
        n0, t_end = self._arm_state_count, time.monotonic() + timeout
        while rclpy.ok() and self._arm_state_count == n0:
            if time.monotonic() > t_end:
                return None
            rclpy.spin_once(self, timeout_sec=0.02)
        return self._arm_state

    def follow_points(self, points, is_cut, limits, start_lead=0.15, on_start=None,
                      should_abort=None):
        """
        把一组笛卡尔点（base_link 系，(x, y, z, rotation)）作为一条连续轨迹执行.

        轨迹由 arm_trajectory.plan_trajectory 生成，一次发给 joint_trajectory_controller。
        轨迹的起始时刻取“最新控制器状态的时间戳 + start_lead”写进消息头，因此各段的起止
        时刻在仿真时间上是确定的：目标被接受后调用 on_start(起始时刻, 轨迹)，调用方据此
        提前给出各段的时间表（阶段标注），不依赖执行期间的回调时序。控制器状态有滞后（一个
        发布周期；/clock 为 10 Hz 时最多 0.1 s），start_lead 须大于它，轨迹才从头执行。
        should_abort() 为真时取消轨迹（控制器保持当前位置）。
        返回 (是否完成, ArmTrajectory 或 None)。
        """
        waypoints = []
        for x, y, z, rotation in points:
            joints = self.inverse_kinematics(x, y, z, rotation)
            if joints is None:
                self.get_logger().error('逆运动学求解失败，目标不可达')
                return False, None
            waypoints.append(joints)
        state = self.wait_arm_state()
        if state is None:
            self.get_logger().error('没有收到机械臂控制器状态，无法生成轨迹')
            return False, None
        stamp, q_now = state
        traj = plan_trajectory(q_now, waypoints, is_cut, limits)
        t_start = stamp + start_lead

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names
        ns = int(round(t_start * 1e9))
        goal_msg.trajectory.header.stamp = TimeMsg(sec=ns // 1000000000,
                                                   nanosec=ns % 1000000000)
        for t, q, qd, qdd in traj.knots():
            point = JointTrajectoryPoint()
            point.positions = [float(v) for v in q]
            point.velocities = [float(v) for v in qd]
            if qdd is not None:
                point.accelerations = [float(v) for v in qdd]
            ns = int(round(t * 1e9))
            point.time_from_start = DurationMsg(sec=ns // 1000000000, nanosec=ns % 1000000000)
            goal_msg.trajectory.points.append(point)
        self.get_logger().info(
            f'连续轨迹：{len(waypoints)} 个点，{len(goal_msg.trajectory.points)} 个结点，'
            f'时长 {traj.duration:.2f} s，起始时刻 {t_start:.3f} s')

        marks = [self._mark()]
        accept = None if on_start is None else (lambda: on_start(t_start, traj))
        # 连续轨迹从 t_start 开始，时限与额外耗时都按它计
        total = traj.duration + (t_start - marks[0][1])
        outcome, _ = self._execute_goal(goal_msg, total, marks, accept, should_abort)
        if outcome != 'done':
            return False, traj
        self._log_timing(total, marks)
        return True, traj

    def move_to_cartesian(self, x, y, z, rotation=0.0, duration=3.0):
        """移动到笛卡尔坐标"""
        self.get_logger().info(f'目标位置: X={x:.4f}, Y={y:.4f}, Z={z:.4f}, R={rotation:.4f}')

        joints = self.inverse_kinematics(x, y, z, rotation)
        if joints is None:
            self.get_logger().error('逆运动学求解失败，目标不可达')
            return False

        self.get_logger().info(f'关节值: {[f"{j:.4f}" for j in joints]}')
        return self.move_to_joints(joints, duration)

    def cut_rectangle(self, points, rotation=0.0):
        """
        按照矩形四个点进行切割

        points: 四个点的列表，每个点是 (x, y, z) 元组
        """
        if len(points) != 4:
            self.get_logger().error(f'需要4个点，但提供了{len(points)}个')
            return False

        self.get_logger().info('='*60)
        self.get_logger().info('开始矩形切割任务')
        self.get_logger().info('='*60)

        # 检查所有点是否可达
        self.get_logger().info('\n检查所有点的可达性...')
        for i, (x, y, z) in enumerate(points):
            reachable, joints = self.check_reachability(x, y, z, rotation)
            if not reachable:
                self.get_logger().error(f'点{i+1} ({x}, {y}, {z}) 不可达！')
                return False
            self.get_logger().info(f'点{i+1}: X={x:.4f}, Y={y:.4f}, Z={z:.4f} ✓')

        self.get_logger().info('\n所有点都可达，开始执行...\n')

        # 1. 回到初始位置
        self.get_logger().info('步骤1: 回到初始位置')
        if not self.move_to_joints([0.0, 0.0, 0.0, rotation], duration=3.0):
            return False

        # 2. 依次移动到四个点
        for i, (x, y, z) in enumerate(points):
            self.get_logger().info(f'\n步骤{i+2}: 移动到点{i+1}')
            if not self.move_to_cartesian(x, y, z, rotation, duration=3.0):
                return False

        # 3. 回到第一个点（闭合）
        self.get_logger().info('\n步骤6: 回到点1（闭合矩形）')
        x, y, z = points[0]
        if not self.move_to_cartesian(x, y, z, rotation, duration=3.0):
            return False

        # 4. 回到初始位置
        self.get_logger().info('\n步骤7: 回到初始位置')
        if not self.move_to_joints([0.0, 0.0, 0.0, rotation], duration=3.0):
            return False

        self.get_logger().info('\n' + '='*60)
        self.get_logger().info('矩形切割任务完成！')
        self.get_logger().info('='*60)

        return True


def main(args=None):
    rclpy.init(args=args)

    controller = CartesianCuttingController()

    # 显示工作空间信息
    controller.print_workspace_info()

    # 示例：定义一个矩形的四个点（相对于base_link）
    center_x = controller.x0
    center_y = controller.y0
    center_z = controller.z0

    size = 0.05  # 5cm

    # 定义四个角点（逆时针）
    points = [
        (center_x, center_y - size/2, center_z - size/2),  # 左下
        (center_x, center_y + size/2, center_z - size/2),  # 右下
        (center_x, center_y + size/2, center_z + size/2),  # 右上
        (center_x, center_y - size/2, center_z + size/2),  # 左上
    ]

    controller.get_logger().info('示例：在初始位置附近画5cm×5cm矩形')
    controller.get_logger().info(f'矩形中心: X={center_x:.5f}, Y={center_y:.5f}, Z={center_z:.5f}')

    # 执行切割
    success = controller.cut_rectangle(points, rotation=0.0)

    if success:
        controller.get_logger().info('任务成功完成！')
    else:
        controller.get_logger().error('任务失败！')

    controller.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
