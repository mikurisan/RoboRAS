"""对比同一个种子的 G1、G5 和两档 gamma。可选参数为 main5 配置路径。"""
import json
from pathlib import Path
import sys

import numpy as np
from dr_collect.mj_code.saep_dr import sample

config = (Path(sys.argv[1]) if len(sys.argv) > 1 else
          Path('dr_collect/packages/rp121-calib1204/fast/package/config/dr_main5_config.json'))
settings = json.loads(config.read_text())
mean = np.array(settings['groups']['G5']['left']['shift'])
base = sample(11, group='G1', config_path=config)
a = sample(11, group='G5', gamma=1., config_path=config)
b = sample(11, group='G5', gamma=2., config_path=config)
assert a == sample(11, group='G5', gamma=1., config_path=config)
assert not np.any(base['arms']['left']['delta16'])
x, y = a['arms']['left'], b['arms']['left']
np.testing.assert_allclose(y['delta16'] - mean, 2 * (x['delta16'] - mean), atol=1e-12)
np.testing.assert_allclose(y['b6'], x['b6'])
print('config:', config, a['config_sha256'][:12])
print('左臂 J2–J5 (mrad):', np.round(1000 * np.array(x['delta16'][6:10]), 3))
print('相机残差维数:', len(x['b6']), '动力学来源:', x['dynamic']['source'])
