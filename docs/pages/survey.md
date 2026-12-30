+++
summary = "用配套双板图完成 workcell-survey，生成名义基线。辨清场景包、调查文件和真机配置之间的关系。"
nav_title = "双板调查与名义基线"
meta = "实验 3 · ras robot"
hero = { theme = "arms" }
+++
# 为什么桌上还要第二块板？

一个桌面点只能告诉我们这一个平面上的事情。只拍几乎相同的正面视图，相机位置和焦距等误差可能互相补偿。把 B 板立起一个角度，就能同时观察另一组深度和法向不同的点。这样可以补充约束，但不能代替多姿态拍摄和独立检查。

## 两条路线别接错

| | `scene/build_workcell.py` | `python -m ras robot workcell-survey` |
| --- | --- | --- |
| 任务 | 桌面、物体与头相机的三维场景 | 给双臂规划找到共同参照 |
| 需要什么 | A 板照片、内参、尺寸和摆放 | 同一帧能看到 A 和 B、三机内参、左右底座初值 |
| 得到什么 | 目录 `workcell/`，入口见 `manifest.json` | 文件 `workcell.json`，含 `boards`、`arms`、`cameras`、`obstacles` |
| 世界方向 | 正 Z 朝上 | A 板正 z 指入桌面 |

两条路线可以共用合适的头相机照片，**前者的 USD 不会自动喂给后者**。特别是自动调查生成的头相机、立柱障碍物不等于场景包里所有实测障碍。不要因为叠加图里有一个盒子，就认定规划器会避开它。

## 用合成双板图调查，不连设备

![合成的 A 板在左，倾斜的 B 板在右，B 板格子更小](../media/dual.png)

这张 1280×720 教学图用 `tests/test_opensource_smoke.py` 的 `_synthesize_dual_board_image` 生成，B 板绕 y 轴旋转 −35°。这里特意使用与合成相机匹配的模板，不能把[上一章](camera.md)的单板图、带畸变内参或 `head.json` 混进来。不要用网页截图代替原图。

```bash
python -m ras robot workcell-survey \
  --images "$LESSONS/media/dual.png" \
  --cameras piper/calib/templates/cameras.template.json \
  --base-guess piper/calib/templates/base_guess.template.json \
  --out "$LAB/workcell.json"
python - <<'PY'
import json, os
from pathlib import Path
w = json.loads((Path(os.environ['LAB'])/'workcell.json').read_text())
print(w['accepted'], w['reasons'], w['world_frame'])
print(w['survey']['observations'][0]['boards'])
assert w['accepted'] and not w['motion_commanded']
PY
```

本次读到 A 板 24 个角点、B 板 46 个角点，RMS 分别约 0.418 和 0.328 px。B 板 9×7 格最多有 48 个内角点，不必强求全部检出。调查先检查检测是否被接受，再要求同帧 A 至少 16、B 至少 10；`MAX_RMS_PX` 为 1.5。若没有一张同帧合格，两张分别拍得很好的单板图也不能拼成一次调查。

还会检查 B 板是否倾斜至少 15°，头相机是否处在 A 板上方，及多帧时相机和板是否稳定。`board_B_not_inclined` 首先该看支架，`head_or_board_moved_between_frames` 则要检查固定和拍摄时序。返回非零时仍可能写出了 JSON，先查 `reasons`，不要手改 `accepted`。

## 从调查到 nominal-baseline.json

```bash
python piper/calib/build_nominal_baseline.py \
  --workcell "$LAB/workcell.json" --out "$LAB/nominal-baseline.json"
```

**名义**就是先按设计值算。`ras/robots/configs/piper.yaml` 给出关节和相机的规格，调查补上板位置和底座初值。打开 `baseline.arms.left` 找 `base` 和 `mount`，再看 `baseline.joints.left` 的关节轴。它们是后续模型的起点，不是已经校准的结果。调查也没有从一张板图里自动测出真实的机械臂底座。

## 换成自己的工作台时再做这些事

1. 保持 A 板平整不动，B 板用刚性支架固定。项目建议 B 倾斜 25°–45°，这和代码的最低筛选线不是一回事。核对字典、格距、编码边长、起始 ID 和 `legacy_pattern`。检查反光、模糊、打印缩放和翘曲。
2. 在新建的现场目录复制 `scene/templates/` 的三个模板，去掉文件名中的 `.template`。量出桌面四角并按边界依次填写，在 `scale_evidence` 写明尺寸依据。实物有高度时按[板坐标方向](frames.md)填写。
3. 头相机采集脚本 `scene/capture_head_workcell.py` 只访问相机。确认设备独占后才可使用 `--serial` 和 `--out`；它会预热自动白平衡、冻结后丢弃过渡帧，写 `head_0.png`、`intrinsics.json`、`capture_meta.json`。不要再用模板覆盖实测内参。
4. 另外复制 `piper/calib/templates/` 中的 `hardware`、`cameras`、`base_guess` 模板。头、左腕、右腕三套 `K/D/image_size` 要分别核对；串号与 `buses` 按实物登记。底座初值可以用 `xyz_m` 和 `yaw_deg`，或按接口提供完整变换。
5. 在新的现场目录分别构建场景包和执行调查。可用 `--targets` 覆盖规格，`--config` 嵌入实测硬件配置。确认给后续工具的文件来自同一工作台和同一标定批次。

<div class="note"><strong>易错点：</strong>头相机采集脚本默认 1920×1080，而教学模板为 1280×720。不能只改 image_size 字段；应使用对应流的内参。白平衡改善颜色，不会修复几何尺度。</div>

<details class="exercise"><summary>没有现场设备，接下来是否还能完成腕部标定？</summary><p>能练习求解，但不能标定一台真实设备。保留刚生成的名义基线，读懂规划之后，用第 07 章的虚拟相机生成带噪观测。</p></details>
