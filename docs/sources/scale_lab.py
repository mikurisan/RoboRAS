"""同一张图片、同一组像素，改变板的尺度。输入为 scene 的输出目录。"""
import json
from pathlib import Path
import sys

import numpy as np
from ras.align.robot.solve import solve_head_pnp

frame = json.loads((Path(sys.argv[1]) / 'calibration.json').read_text())['frames'][0]
points = np.array(frame['corners_board_m'])
for scale in (1., 1.10):
    fit = solve_head_pnp(points * scale, frame['detected_px'], frame['K'], frame['D'])
    xyz = fit.T_world_camera[:3, 3]
    print(f'scale={scale:.2f}  RMS={fit.rms_px:.4f} px  z={xyz[2]:.4f} m')
    np.testing.assert_allclose(fit.T_camera_world @ fit.T_world_camera, np.eye(4), atol=1e-8)
    if scale == 1.:
        original = xyz.copy()
        print('IPPE 候选的像素 RMS:', np.round(fit.diagnostics['candidate_rms_px'], 4))
    else:
        np.testing.assert_allclose(xyz, scale * original, atol=1e-5)
