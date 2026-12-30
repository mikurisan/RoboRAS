+++
summary = "拿起同一个物体，分别用标定板、头相机和仿真世界描述它。学会读矩阵方向、单位和坐标轴。"
nav_title = "坐标系与刚体变换"
meta = "专题 · 空间几何"
hero = { theme = "coordinates" }
+++
# 高出桌面，为什么 z 是负数？

“在左边 10 厘米”少说了两件事：从哪里算，面向哪里？一个坐标系就是一个原点，加上互相垂直的三根有方向的轴。在原点固定、轴方向已知之后，三个数才能指出一个位置。

## 先读轴，再读数

![板坐标正 z 向下，水平 USD 世界正 z 向上，P 在两个坐标系里只有 x 分量同号](../media/frames.svg)

| 坐标系 | 原点与方向 | 在哪里出现 |
| --- | --- | --- |
| A 板 | 图案左上角，不含白边。x 沿列向右，y 沿行向下，z 指入桌面 | 测量模板、双板调查的 `world` |
| OpenCV 相机 | 光心为原点，x 向图像右，y 向图像下，z 向镜头前方 | `T_camera_board`、`T_world_camera_cv` |
| 图像 | 用像素 `(u,v)` 从图像左上方向右、向下数 | `image_points_px`，没有深度坐标 |
| `scene/` 的 USD 世界 | 保留 A 板原点，水平桌面时翻转 y 和 z，使正 Z 向上 | `workcell/calibration.json` 的 `T_world_board` |

这里有一个容易误读的同名词。`workcell-survey` 用 A 板当世界，A 的矩阵为单位阵；`scene/build_workcell.py` 的世界面朝上。两边都叫 `world`，但不能把一边的数字直接填到另一边。若开启 `level_table`，还可能有公共调平旋转，以文件里的矩阵为准。

## 把 4 × 4 矩阵读成一句话

位姿（pose）是**位置加朝向**。约定 `T_parent_child` 把在 `child` 中描述的点，改写为在 `parent` 中描述。下文用列向量，最后补 1，是为了让旋转和平移都可以用矩阵乘法完成：

$$
T_{A B}=\begin{bmatrix}R&t\\0&1\end{bmatrix},\qquad
\begin{bmatrix}p_A\\1\end{bmatrix}=T_{A B}\begin{bmatrix}p_B\\1\end{bmatrix}.
$$

左上角 $R$ 是 3×3 旋转矩阵，三列分别是 B 的三根轴在 A 里的方向。右上角 $t$ 是 B 原点在 A 中的位置。手算时就是 $p_A=Rp_B+t$。反过来先减平移再反转旋转，所以逆变换的平移是 $-R^Tt$，通常不等于 $-t$。

例如，B 原点在 A 的 `(0.30,0,0)` 米处，B 绕 A 的 z 轴正转 90°。沿 B 的 x 轴前进 10 cm，在 A 里得到 `(0.30,0.10,0)`，不是 `(0.40,0,0)`。只加平移就会走错方向。

## 沿着矩阵下标走一遍

相机看到 B 板，已知 `T_head_B`。想把 B 板上的点放进 A 板系，还需要把头相机中的点变到 A 板系。相邻的 `head` 可以抵消：

$$
T_{A B}=T_{A\,head}T_{head\,B}=(T_{head\,A})^{-1}T_{head\,B}.
$$

这正是 `ras/align/robot/capture/autoplan.py` 中 `survey_workcell` 的计算。Python 里 `@` 是矩阵乘法，`*` 对 NumPy 数组通常是逐元素相乘。把点排成 N 行而非 N 列时，`scene/build_workcell.py` 的 `apply_transform` 写成 `points @ R.T + t`，含义仍是同一个变换。

## 实验：把 bell 的底面与顶面变过去

```bash
python - <<'PY'
import json, os
from pathlib import Path
import numpy as np
p = Path(os.environ['LAB']) / 'workcell'
T = np.array(json.loads((p/'calibration.json').read_text())['T_world_board'])
verts = np.array(json.loads((p/'geometry_board.json').read_text())['bell'])
world = verts @ T[:3,:3].T + T[:3,3]
for name, v in [('board', verts), ('USD', world)]:
    print(name, '底面中心', v[:4].mean(0), '顶面中心', v[4:].mean(0))
R = T[:3,:3]
assert np.allclose(R.T @ R, np.eye(3)) and np.isclose(np.linalg.det(R), 1)
PY
```

本例中底面中心从 `[0.037,-0.142,0]` 变为 `[0.037,0.142,0]`，顶面的 z 从 `-0.045` 变为 `+0.045`。同时翻两根轴保留右手系。若只翻 z，行列式会是 −1，得到镜像而非三维旋转。

## 单位速查与反例

| 遇到的字段 | 含义 | 心算检查 |
| --- | --- | --- |
| `_m` / `_mm` | 米 / 毫米 | 15 mm 是 0.015 m |
| `_rad` / `_deg` | 弧度 / 度 | 90° 是 $\pi/2$ rad |
| `_mrad` | 毫弧度 | 1 mrad 在 1 m 力臂上约造成 1 mm 横向变化 |
| `_s` / `_ms` | 秒 / 毫秒 | 0.004 s 对应 250 Hz |
| `_px` | 像素 | 没有深度和焦距不能固定换算成毫米 |

<details class="exercise"><summary>自测：A 板系里相机 z ≈ −0.70 m，投影却要求点的 z 为正，矛盾吗？</summary><p>不矛盾。前者是相机光心在板系的高度；后者是角点在相机系的深度。要投影板上的点，用 T_camera_board，不是 T_board_camera。</p></details>
