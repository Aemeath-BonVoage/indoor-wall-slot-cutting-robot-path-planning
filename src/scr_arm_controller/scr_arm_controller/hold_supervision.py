"""
切割期间对定点保持的监督（纯算法）：底盘离开保持点时给出原因，技能层据此中止切割并退刀.

机械臂按时间表进给，不知道底盘是否还停在原处。两种失效由不同的传感器发现：

- 被推开：反力超出驱动力所能抵抗的范围，底盘带着轮子移动，里程计看得到。刀尖随底盘偏离保持点
  超过 max_tip_error 时中止；
- 打滑：底盘相对轮子滑移，里程计读数不变，定点保持也就不动作，但激光看得到。激光测得的离墙距离与
  朝向自切割开始以来的变化，减去里程计报告的部分，超出机械臂可以补偿的范围
  （slot_execution.residual_is_compensable）时中止。沿墙方向的打滑激光看不到。视场内有门扇、
  壁柱的边缘时，逐帧的拟合会在两个面之间跳动，所以整个切割期间只用开始时落在主平面上的光束
  （visual_servo.plane_beams）。

里程计或激光中断超过 max_age 时，上面两种失效都看不到，同样中止。
上限远大于正常切割时的偏移，只用来在底盘失去控制时停下，不保证成槽精度。
"""
import math
from collections import deque

import numpy as np

from scr_arm_controller.cutting_force import Platform
from scr_arm_controller.slot_execution import residual_is_compensable


class HoldSupervisor:
    """一次切割用一个对象；发现失效后 fault 为原因，不再改变."""

    # 激光单帧拟合的朝向噪声约 0.26°，取这么多帧（10 Hz，即 1 s）的平均值作比较
    WINDOW = 10

    def __init__(self, max_tip_error, max_age=2.0):
        self.max_tip_error = max_tip_error      # 米
        self.max_age = max_age                  # 秒
        self.fault = None
        self.slipped = False                    # 中止的原因是打滑：里程计外推的位置不再可信
        self._unseen = deque(maxlen=self.WINDOW)
        self._start = None

    def check_age(self, odom_age, wall_age):
        """odom_age、wall_age：最近一帧里程计、最近一次墙面拟合距现在的时间（秒）."""
        if self.fault:
            return
        for what, age in (('里程计', odom_age), ('激光测墙', wall_age)):
            if age > self.max_age:
                self.fault = f'{what}中断 {age:.1f} s，无法判断底盘是否停在保持点'
                return

    def check_odometry(self, offset):
        """offset：里程计给出的底盘相对保持点的偏差 (e_x, e_y, e_ψ)，机体系；没有在保持时为 None."""
        if self.fault or offset is None:
            return
        tip = math.hypot(offset[0], offset[1] + Platform().standoff * offset[2])
        if tip > self.max_tip_error:
            self.fault = (f'底盘被推离保持点，刀尖偏移 {tip * 1000:.0f} mm，'
                          f'超过上限 {self.max_tip_error * 1000:.0f} mm')

    def check_wall(self, distance, psi, offset):
        """distance、psi：一帧激光拟合出的离墙距离（米）与底盘朝向（rad，逆时针为正）."""
        if self.fault or offset is None:
            return
        self._unseen.append((distance + offset[0], psi - offset[2]))
        if len(self._unseen) < self.WINDOW:
            return
        mean = np.mean(self._unseen, axis=0)
        if self._start is None:                 # 切割开始时的平均值，作为之后比较的基准
            self._start = mean
        moved, turned = mean - self._start
        if not residual_is_compensable(0.0, moved, turned):
            self.slipped = True
            self.fault = (f'轮子打滑：激光测得离墙距离变化 {moved * 1000:+.0f} mm、朝向变化 '
                          f'{math.degrees(turned):+.1f}°，里程计没有反映')
