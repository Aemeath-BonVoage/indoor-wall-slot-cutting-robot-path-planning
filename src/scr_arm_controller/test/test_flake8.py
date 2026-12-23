# Copyright 2017 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import subprocess
import sys

import pytest


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    """
    在单独的解释器中检查代码风格.

    flake8 用 fork 出的子进程并行检查。本进程里可能还有前面测试留下的 ROS 对象与通信线程，线程
    不随 fork 复制，子进程回收这些对象时会崩溃，主进程则一直等待。
    """
    run = subprocess.run([sys.executable, '-m', 'ament_flake8.main'],
                         capture_output=True, text=True)
    assert run.returncode == 0, run.stdout + run.stderr
