+++
summary = "从一条光线推到相机内参、畸变和 PnP。做一次故意填错尺度的实验，看看为什么小像素误差也会误导人。"
nav_title = "相机成像与 PnP"
meta = "专题 · 实验 2"
hero = { theme = "map" }
+++
# 一毫米会让像素移动多少？

把一支笔放在眼前，横移一厘米。再伸直手臂做同样的动作。看起来第一次移动得更多。相机也一样，所以不能在所有距离下使用同一个“像素换毫米”的比例。

## 内参 K、畸变 D 与深度 Z

先忽略镜头畸变。相机系里的一个点为 $(X,Y,Z)$，$Z>0$。相似三角形给出针孔投影：

$$
u=f_x\frac{X}{Z}+c_x,\quad v=f_y\frac{Y}{Z}+c_y,\quad
K=\begin{bmatrix}f_x&0&c_x\\0&f_y&c_y\\0&0&1\end{bmatrix}.
$$

$f_x,f_y$ 是以像素表示的焦距；$(c_x,c_y)$ 是光轴落在图像上的位置，叫主点。`D` 包含镜头的畸变系数；常见五项为径向 $k_1,k_2$、切向 $p_1,p_2$ 和径向 $k_3$，顺序不能随意改。外参是[上章](frames.md)的相机位姿，它回答相机装在哪里，作用和内参不同。

<figure class="interactive" id="pinhole">
<label for="depth">点的深度 Z <output for="depth">0.50 m</output></label>
<input type="range" id="depth" min="20" max="120" value="50" step="5">
<svg viewBox="0 0 360 85" role="img" aria-label="固定焦距与横向误差，蓝点随深度增加向中心移动">
<path d="M20 38H340 M20 33V43 M100 33V43 M180 30V46 M260 33V43 M340 33V43" stroke="#839aab"/>
<path id="pixel-line" d="M180 38H237.6" stroke="#1873c3" stroke-width="3"/>
<circle cx="180" cy="38" r="4" fill="#263c54"/><circle id="pixel-dot" cx="237.6" cy="38" r="5" fill="#1873c3"/>
<g text-anchor="middle"><text x="20" y="61">−10 px</text><text x="180" y="61">0</text><text x="340" y="61">+10 px</text></g>
</svg>
<figcaption aria-live="polite">焦距 900 px，点向右移 2 mm，在 0.50 m 深处右移 3.60 px。</figcaption>
</figure>
<script defer src="../media/pinhole.js"></script>

当 $f_x=900$ px、点只向右移动 2 mm 时，深度从 0.5 m 改成 1 m，像素位移从 3.6 缩到 1.8。这里只改深度，暂未考虑相机转动和畸变。`ras/align/robot/solve/camera.py` 的 `project_points` 才是本例使用的完整投影入口。

## ChArUco 和 ArUco 各做什么

ArUco 是有边框和编码的方形标记，检测后能读出 ID 和四角。ChArUco 把这类编码放进棋盘，用编码识别位置，再找棋盘内角点。即使只看到一部分板，仍有机会知道这个像素对应哪一个物理点。

默认表在 `ras/align/robot/targets/default.json`。A、B 用 `DICT_5X5_100`，A 从 ID 0 开始，B 从 20 开始。编码字典是“按哪本码表读图”；角点序号则在每块板内定义。`detect_board` 给出的 `object_points_m[i]` 和 `image_points_px[i]` 必须配对，不能分别排序。

## 正向投影的反问题：PnP

已知板上的三维点及其图像坐标，反求相机与板的相对位姿，称为 PnP（Perspective-n-Point）。本版本 `solve_head_pnp` 要求至少四对非共线的匹配，具体是整组点不能全部共线。共面时用 IPPE 产生候选，非共面时走 SQPnP；筛去有点在相机背后的解，按重投影误差选，再用 LM 细化。

把每个预测像素和检测像素相减，得到二维残差 $e_i$。报告里的角点均方根误差 $\mathrm{RMS}=\sqrt{\sum_i\|e_i\|^2/N}$。例如两个点的误差长度分别为 3 和 4 px，结果为 3.54 px，不是 3.5，也不是把四个坐标归一后得到的 2.5。

平面板可能有两个都在镜头前的解。请看 `diagnostics.candidate_rms_px`，再核对相机在哪一侧，换视角验证。`core/pnp_planar.py` 是另一条实现，先用 IPPE 找候选，再按像素阈值和中位数筛内点重算。不要把它的异常点处理自动算到场景脚本上。

### 我没有内参，能从这张图反推吗？

本课的 PnP 是**给定内参求位姿**。如果连焦距也未知，仅看同一块正对镜头的平板，很难区分“镜头更长”与“相机更近”。有工厂内参时先确认与图像流匹配；要重新估计，可看 `ras/align/robot/solve/camera.py::solve_intrinsics`。

独立的 `calibrate --mode intrinsics` 至少需要 5 组训练视图。每组提供 `object_points_m` 和 `image_points_px`，外层有 `views`、`image_size`、`initial_K` 和可选的 `initial_D`。应改变倾角和距离，让角点覆盖画面边缘，而不是复制同一张图五次。此入口拟合焦距、主点和前四个畸变系数，固定 `k3`。先看 `per_view_rms_px` 是否有异常视图，再用**未参与拟合**的照片独立验证；这个入口不会代你做留出检查。

## 实验：把 36 mm 当成 39.6 mm {#scale}

使用[实验 1](scene.md)的 `calibration.json`。脚本只把已配对的板点坐标乘以 1.10，不改原图，不重新检测。先猜猜哪一列会变。

```bash
python "$LESSONS/sources/scale_lab.py" "$LAB/workcell"
```

| 输入比例 | 同一张图的 RMS | 相机光心在板系的 z |
| --- | --- | --- |
| 1.00 | 0.3910 px | −0.6984 m |
| 1.10 | 0.3910 px | −0.7683 m |

[打开完整实验](../sources/scale_lab.py#L9)。在针孔公式里，空间点和相机平移一起放大，$X/Z$ 与 $Y/Z$ 不变。我们甚至把相机高度估错了约 70 mm，像素误差仍看不出来。因此打印要核对实际格距，不能只相信 PDF 页面大小或“适应纸张”。

## 把检测结果交给命令行

```bash
python - <<'PY'
import json, os
from pathlib import Path
p = Path(os.environ['LAB'])
f = json.loads((p/'workcell/calibration.json').read_text())['frames'][0]
a = dict(points_world_m=f['corners_board_m'], image_points_px=f['detected_px'],
         K=f['K'], D=f['D'], resolution=f['image_size'])
(p/'head-input.json').write_text(json.dumps(a))
PY
python -m ras robot calibrate --mode head_pnp \
  --input "$LAB/head-input.json" --output "$LAB/head.json"
```

`$LAB/head.json` 的 `solver_result.T_world_camera` 此时以板为世界，因为输入点在板系。它应对照场景文件里的 `frames[0].T_board_camera_cv`。输出最外层的 `accepted=false`、`deployed=false` 是通用命令的初始状态，不等于 `solver_result.success=false`。前者是是否验收和部署，后者是数值求解是否成功。
