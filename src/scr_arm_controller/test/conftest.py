"""ROS 测试共用的夹具."""
import os

import pytest


@pytest.fixture(scope='session')
def ros_domain():
    """每个测试进程用不同的 ROS 域，几次测试同时进行时互不干扰（215–231 不占系统临时端口）."""
    return 215 + os.getpid() % 17
