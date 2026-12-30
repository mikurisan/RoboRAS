"""离线构造一个单关节的控制器辨识任务。没有相机、CAN 或驱动调用。"""
import json
from pathlib import Path
import sys

import numpy as np
from ras.align.robot.solve import AccelerationMoveJ

# 先用已知模型做正向实验，再把测量值交给 CLI 反求参数。
driver = AccelerationMoveJ(delay_s=.04)
commands = [0., .10, .55, 1.10]
angles = [[0.], [.12], [-.13], [.06]]
times = np.arange(0., 1.7, .005)
response = driver.replay(commands, angles, times, [0.])
trace = dict(command_t=commands, command_q=angles, grid=times.tolist(),
             measured_q=response.position.tolist(), initial=[0.])
task = dict(mode='controller', traces=[trace], delay_candidates=[.02, .04, .06])
with (Path(sys.argv[1]) / 'step.json').open('x') as file:
    json.dump(task, file, indent=2)
print('采样点数:', len(times), '  首次非零位置 (s):', times[np.flatnonzero(response.position[:, 0])[0]])
