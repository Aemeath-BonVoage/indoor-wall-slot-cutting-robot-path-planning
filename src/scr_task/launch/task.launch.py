"""任务层：技能 action 服务器（scr_arm_controller）+ 行为树执行器（scr_task）.

  ros2 launch scr_task task.launch.py
  ros2 launch scr_task task.launch.py alignment_params:=/path/to/calib.yaml
  ros2 launch scr_task task.launch.py arm_motion_params:=/path/to/arm_motion.yaml

执行器启动后等待 Nav2（bt_navigator 激活）与技能服务器就绪，再加载行为树并激活。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    task_share = get_package_share_directory('scr_task')
    arm_share = get_package_share_directory('scr_arm_controller')
    args = [
        DeclareLaunchArgument(
            'alignment_params',
            default_value=os.path.join(arm_share, 'config', 'fine_alignment.yaml'),
            description='Fine-alignment parameters (alignment.*) for the skill server; the '
                        'default enables the multi-tag map and lateral scale estimation'),
        DeclareLaunchArgument(
            'arm_motion_params',
            default_value=os.path.join(arm_share, 'config', 'arm_motion.yaml'),
            description='Arm motion parameters while cutting (arm_motion.*) for the skill '
                        'server: continuous trajectory limits or point-to-point mode'),
        DeclareLaunchArgument(
            'odom_topic', default_value='/odom',
            description='Odometry for the skills\' local loops (/wheel/odom when fusing an EKF)'),
        DeclareLaunchArgument(
            'executor_params',
            default_value=os.path.join(task_share, 'config', 'task_executor.yaml'),
            description='Behaviour-tree executor parameters'),
    ]
    # 不给 name=：它会把进程内的全部节点（机械臂客户端、定点保持、传感器、相机）都改成同一个
    # 名字，ros2 param set /task_skills 的请求会由其中任意一个应答。节点名在代码中给出
    skills = Node(
        package='scr_arm_controller', executable='task_skill_server',
        # 滤波的矩阵最大 9 × 9，用不上多线程。OpenBLAS 解右端多于一列的方程时不论大小都用多线程，
        # 工作线程在两次调用之间空转，占去约 2 个核
        additional_env={'OPENBLAS_NUM_THREADS': '1'},
        # 后面的文件覆盖前面的：alignment_params 指向的文件里若带 arm_motion 段，以它为准
        output='screen', parameters=[LaunchConfiguration('arm_motion_params'),
                                     LaunchConfiguration('alignment_params'),
                                     {'use_sim_time': True,
                                      'odom_topic': LaunchConfiguration('odom_topic')}])
    executor = Node(
        package='scr_task', executable='task_executor', output='screen',
        parameters=[LaunchConfiguration('executor_params')])
    return LaunchDescription(args + [skills, executor])
