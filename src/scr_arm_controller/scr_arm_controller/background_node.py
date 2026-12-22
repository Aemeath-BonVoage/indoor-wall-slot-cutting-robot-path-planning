"""
后台节点：一个 rclpy 节点 + 单线程执行器 + 守护线程.

控制环所需的传感器数据（里程计、激光、图像、TF、/clock）放在这样的节点上接收，与执行
技能的节点分开。原因：rclpy 的 MultiThreadedExecutor 每处理一个回调就重建一次等待集，并按
订阅的创建顺序取下一个可执行的回调；同一个互斥回调组里最后创建的订阅在处理器繁忙时轮不到，
KEEP_LAST 队列一直是满的，读到的总是最旧的一帧。墙面估计器的里程计订阅就是最后创建的一个：
队列深度 50、50 Hz 时位姿历史固定滞后约 1.1 s，激光与图像的时间戳都“超出里程计历史”，
精对位得不到测量（见 docs/experiments/execution_issues 第 11 节）。

图像另占一个后台节点。单线程执行器每轮等待从每个订阅只取一条消息，一次标记检测约 10 ms，
处理器被其他进程占用时 20–60 ms；检测与 50 Hz 的里程计同在一个线程时，每取一帧里程计就要
等一次检测，里程计与 TF 随之滞后 0.2 s 以上。
"""
import threading
import time
import traceback

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.parameter import Parameter


def keep_spinning(executor, logger):
    """
    执行器线程的主循环，直到执行器或 rclpy 关闭.

    回调抛出异常时 spin() 会退出。若线程随之结束，进程仍在运行，而之后读到的数据一直是最后
    一帧；因此记录异常后继续处理后面的消息。
    """
    while True:
        try:
            executor.spin()
            return
        except ExternalShutdownException:
            return
        except Exception:  # noqa: BLE001
            if not executor.context.ok():
                return
            logger.error('后台回调异常，继续处理后续消息：\n' + traceback.format_exc(),
                         throttle_duration_sec=1.0)
            time.sleep(0.01)


class BackgroundNode:
    """在自己的线程里持续处理回调的节点；用法：bg.node.create_subscription(...)."""

    def __init__(self, name, use_sim_time=True):
        self.node = rclpy.create_node(
            name, parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL,
                                                 bool(use_sim_time))])
        self._exec = SingleThreadedExecutor()
        self._exec.add_node(self.node)
        self._thread = threading.Thread(target=keep_spinning, name=name, daemon=True,
                                        args=(self._exec, self.node.get_logger()))
        self._thread.start()

    def shutdown(self):
        """停止线程并销毁节点（须先于 rclpy 关闭调用）."""
        self._exec.shutdown()
        self._thread.join(timeout=2.0)
        self.node.destroy_node()
