+++
summary = "从合成照片生成桌面、相机与物体的 OpenUSD 场景包。把小盒子挪 5 厘米，观察哪个指标完全不变。"
nav_title = "第一间虚拟工作台"
meta = "实验 1 · scene/"
hero = { theme = "offline" }
+++
# 用一张图和一把尺重建工作台

工作台连同固定相机、桌面和周围物体，称为工作单元（workcell）。本章先不拟合机械臂。任务很具体：把一个已知尺寸的物体放进虚拟桌面，再问模型预测它会出现在照片的哪里。

## 留住输入照片和输出包

接着[实验目录](setup.md#lab)执行。这里的 `--out` 指示例根目录，脚本会在里面另建 `input/` 和 `workcell/`。

```bash
python scene/examples/smoke_test.py --out "$LAB"
ls "$LAB/input" "$LAB/workcell"
```

一次实测输出是 `entry: workcell.usda`、`rms_px: 0.391`、`corners: 24`、`files: 11`。安装了 `pxr` 时入口可以变成 `workcell.usdc`。OpenUSD 是描述三维场景的格式，`.usda` 是可读文本，`.usdc` 是二进制。这里还没有运行机械臂物理仿真。

<figure class="flow-figure">
<img src="../media/input.png" alt="合成头相机图片，灰色背景上只有一块带编码的棋盘">
<figcaption>输入 head_0.png。图中只有板，没有桌边和铃铛的实拍像素。</figcaption>
</figure>

<figure class="flow-figure">
<img src="../media/overlay.png" alt="同一合成图的重投影，绿色角点落在棋盘内，盒子轮廓出现在板外">
<figcaption>输出 overlay_000.png。绿色点来自检测，彩色轮廓来自模型。板外的代理盒对应配置中的 bell，不是图像识别出来的物体。</figcaption>
</figure>

## 读懂四份输入

打开 `scene/examples/smoke_test.py`，先看 `generate_smoke_input`。它知道真实的虚拟相机放在哪里，按成像几何生成带畸变的 1280×720 图片。`build_workcell.py` 再从图里的角点反推相机位置。正向生成和反向估计分开，才有可检查的答案。

| `$LAB/input/` 下的文件 | 回答什么问题 | 最容易填错的地方 |
| --- | --- | --- |
| `head_0.png` | 从什么视角看到桌面 | 拍完后裁切或缩放，却没有重新匹配内参 |
| `intrinsics.json` | 相机怎样把空间点变成像素 | `image_size` 顺序是宽、高，`K` 与 `D` 要属于同一图像流 |
| `targets.json` | 哪块板、每格多大 | `square_mm` 是整格边长，`marker_mm` 是格内编码边长，单位毫米 |
| `measurements.json` | 桌面四角、厚度、物体尺寸和摆放 | `units` 必须是 `m`，`base_center_board_m` 是底面中心而不是几何中心 |

相对路径按 `measurements.json` 所在目录解析。默认 A 板横向 7 格、纵向 5 格，格宽 36 mm，因此图案为 252 × 180 mm，内角点最多 $(7-1)(5-1)=24$ 个。`first_id` 指编码起始号，不是角点计数。

## 实验：只移动模型里的 bell {#move}

先预测：如果照片和板的参数没变，改变物体坐标会不会让板角点的像素误差变大？只改一份副本，不动原始包。

```bash
python - <<'PY'
import json, os
from pathlib import Path
root = Path(os.environ['LAB']) / 'input'
m = json.loads((root / 'measurements.json').read_text())
m['objects'][0]['base_center_board_m'][0] += .050
m['id'] = 'bell_shifted'
(root / 'moved.json').write_text(json.dumps(m, indent=2))
PY
python scene/build_workcell.py --measurements "$LAB/input/moved.json" --out "$LAB/moved"
python - <<'PY'
import json, os
from pathlib import Path
import numpy as np
for name in ['workcell', 'moved']:
    folder = Path(os.environ['LAB']) / name
    f = json.loads((folder / 'reprojection.json').read_text())['frames'][0]
    corners = np.array(f['projected_geometry_px']['bell'])
    print(name, round(f['board_A_fit']['rms_px'], 4), corners.mean(0).round(1))
PY
```

![相同区域的两张实际重投影裁图，左边原始场景，右边修改后红色轮廓向左移动，棋盘与桌边保持不变](../media/shift.png)

左图是原始场景，右图是改动后的场景，两张图裁取的是完全相同的区域。终端输出中，方括号里是盒子八个投影顶点的平均像素坐标。本次从 `[722.8, 534.3]` 变成 `[677.8, 534.3]`，沿板的正 x 方向移动，在这个视角下反而向图像左边移了约 45 px。再比较两张 `overlay_000.png`。板的 RMS 没变，盒子却移了位置。**拟合板的误差不能验证未参与拟合的物体。** 若现场有可识别的桌角，可以在 `images[].landmarks` 填入独立量得的 `point_board_m` 和人工标注的 `pixel`，另填 `name`。物体轮廓可填 `object_contours_px`，以物体名为键，至少三个二维点。

`scene/build_workcell.py` 会把这些检验分别写入 `independent_landmarks` 和 `independent_contours`。空列表的意思是没有证据，不是误差为零。合成测试要求板 RMS 小于 0.5 px；普通构建中 `warning_rms_px` 默认 1.5 px，是警告线，两个数都不是抓取验收标准。

## 清单能保证哪些事

```bash
python - <<'PY'
import os
from pathlib import Path
from ras.core.validate import validate_manifest
p = Path(os.environ['LAB']) / 'workcell/manifest.json'
r = validate_manifest(p, check_files=True)
print(r.to_dict())
assert r.ok
PY
```

`manifest.json` 的 `entry` 指定打开哪个 USD，`files` 记录文件及其 SHA-256 摘要；`inputs/` 留下输入副本。校验能发现登记的文件丢失或内容变化，无法判断量尺是否读错。`geometry_board.json` 记录板坐标下的几何顶点，`calibration.json` 记录相机和坐标变换，`detection_000.json` 记录检测诊断，`reprojection.json` 记录投影结果。

直接调用构建器时 `--out` **必须是新目录**。失败也可能已经留下诊断文件，换目录重跑比删除证据好。下章用同一个盒子弄清楚，为什么“高出桌面”在一份文件里是负数，在另一份文件里却是正数。
