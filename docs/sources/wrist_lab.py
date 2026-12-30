"""离线练习：从双板调查的名义模型生成腕部观测。只合成数字，绝非运动计划。"""
import argparse
import json
from pathlib import Path

import numpy as np
from ras.align.robot.solve import project_points
from ras.robots.piper.calibration.geometry import Geometry


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def observations(base, boards, side, rng):
    # 用一台“虚拟长支架”相机确保两块板同框，不代表真实安装或可达姿态。
    q0 = np.array([0., .6, -.5, 0., .2, 0.])
    nominal = dict(model='M1', x=[0.] * 6, gravity_center=[0.] * 3)
    _, links, _ = Geometry(base, boards, side).predict([q0], nominal)
    view = np.eye(4)
    view[:3, 3] = [.27, .09, -.70]
    base['arms'][side]['mount'] = np.linalg.inv(links[0, -1]).dot(view).tolist()
    geometry = Geometry(base, boards, side)
    K = [[910., 0., 640.], [0., 910., 360.], [0., 0., 1.]]
    # 两块板各取 4 × 3 个内角点。只生成带噪坐标，不渲染图像。
    for i in range(12):
        q = q0 + rng.uniform(-.065, .065, size=6)
        cameras, _, _ = geometry.predict([q], nominal)
        camera = cameras[0].copy()
        camera[:3, 3] += camera[:3, :3] @ [.002, 0., 0.]  # 固定安装偏差
        camera[:3, 3] += rng.normal(0, .00025, size=3)  # 同姿态共享偏差
        train = i < 9
        group = f'{side}-{i:02d}'
        for session in (['r1', 'r2'] if train else ['test']):
            for board, pitch in [('A', .036), ('B', .024)]:
                points = [[x*pitch, y*pitch, 0.] for y in range(1, 4) for x in range(1, 5)]
                T = np.linalg.inv(camera) @ boards[board]
                assert np.all((np.array(points) @ T[:3, :3].T + T[:3, 3])[:, 2] > 0)
                uv = project_points(T, points, K)
                uv += rng.normal(0, .2, size=uv.shape)  # 各角点独立的读数噪声
                assert np.all((uv >= 0) & (uv < [1280, 720]))
                yield train, dict(key=f'{group}/{session}/{board}', role=side,
                    session=session, camera_session=session if train else 'r1',
                    case_group=group, board=board, moving=True,
                    raw_q_rad=q.tolist(), requested_q_rad=q.tolist(),
                    motion_direction=np.sign(q - q0).tolist(), object_board=points,
                    image_points=uv.tolist(), K=K, D=[0.]*5, resolution=[1280, 720])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('lab', type=Path, help='含 nominal-baseline.json 的练习目录')
    lab = parser.parse_args().lab
    spec = read(lab / 'nominal-baseline.json')
    model = read(Path('piper/calib/templates/paper_error_model.json'))
    task = dict(mode='layered', baseline=spec['baseline'], boards=spec['boards'],
                wrist=[], markers=[], holdout=dict(wrist=[], markers=[]),
                layered_error_model=model, pose_folds=4, max_nfev=60)
    rng = np.random.default_rng(42)
    for side in ('left', 'right'):
        for train, row in observations(task['baseline'], task['boards'], side, rng):
            target = task if train else task['holdout']
            target['wrist'].append(row)
    out = lab / 'solve'
    out.mkdir(exist_ok=False)
    (out / 'task.json').write_text(json.dumps(task, indent=2) + '\n', encoding='utf-8')
    print('train:', len(task['wrist']), 'holdout:', len(task['holdout']['wrist']))


if __name__ == '__main__':
    main()
