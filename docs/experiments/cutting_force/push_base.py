#!/usr/bin/env python3
"""
切割中推一下底盘（第 13.4 节）：第 --cut 刀到达全切深 --after 秒后，经插件的 test_wrench 施加外力.

  python3 push_base.py --cut 5 --force -120 0 0 --duration 0.4 --out push.yaml

由 run_station_test.py --push 启动，与整墙运行同时进行；外力表示在 base_link 系，x 指向墙面。用来检查
底盘离开保持点时执行层是否中止切割、退刀并重做这一站，与切削力模型无关。时间为仿真时间。
"""
import argparse

from geometry_msgs.msg import Wrench
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64
import yaml

FULL = 0.034                # m，切深超过它视为到达全切深


class PushBase(Node):

    def __init__(self, args):
        super().__init__('push_base', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.args, self.cuts, self.at_depth, self.start = args, 0, None, None
        self.pub = self.create_publisher(Wrench, 'cutting_force/test_wrench', 10)
        self.create_subscription(Float64, 'cutting_force/engagement', self.on_depth, 10)
        self.create_timer(0.01, self.tick)
        self.done = False

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_depth(self, msg):
        if msg.data <= 0.0:
            self.at_depth = None
        elif msg.data >= FULL and self.at_depth is None:
            self.at_depth = self.now()
            self.cuts += 1

    def tick(self):
        t = self.now()
        if self.start is None:
            if self.cuts != self.args.cut or self.at_depth is None:
                return
            if t - self.at_depth < self.args.after:
                return
            self.start = t
            self.get_logger().info(f'第 {self.cuts} 刀，施加外力 {self.args.force}')
        pushing = t - self.start < self.args.duration
        w = Wrench()
        if pushing:
            w.force.x, w.force.y, w.torque.z = self.args.force
        self.pub.publish(w)
        if not pushing and not self.done:
            self.done = True
            with open(self.args.out, 'w', encoding='utf-8') as f:
                yaml.safe_dump(dict(cut=self.cuts, force=self.args.force, start_s=self.start,
                                    duration_s=round(t - self.start, 3)), f)


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    ap.add_argument('--cut', type=int, default=5)
    ap.add_argument('--after', type=float, default=5.0)
    ap.add_argument('--force', type=float, nargs=3, default=[-120.0, 0.0, 0.0],
                    metavar=('FX', 'FY', 'MZ'))
    ap.add_argument('--duration', type=float, default=0.4)
    ap.add_argument('--out', required=True)
    args = ap.parse_args()
    rclpy.init()
    node = PushBase(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
