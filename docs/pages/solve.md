+++
summary = "把 72 行训练观测交给分层求解器，读懂候选、交叉验证和留出指标。解释左右臂为何可能选择不同模型。"
nav_title = "分层标定与模型选择"
meta = "实验 5 · MAP 与留出评估"
hero = { theme = "realtime" }
+++
# 多加参数，为什么不一定更准？

拿一张稍微模糊的照片，移动相机可以让角点对齐，改变底座也可能做到。若允许每张照片各有一套参数，训练图会很漂亮，下张照片却不知道该用哪一套。分层标定先限制允许改变的参数，再让未用于这次拟合的姿态参与比较。

## 从一个残差开始

一行腕部观测给了实测关节角 $q$ 和某个角点的检测位置 $u$。用上一章的变换链算出相机，求逆把板点移到相机系，投影得到预测像素 $\hat u$。残差 $r=\hat u-u$ 有水平和垂直两个分量。优化器改变参数 $x$，希望整批残差变小。

但一像素的偏差在清晰图和模糊图中可信程度不同。把误差除以对应噪声尺度 $\sigma$，再约束参数不要无故远离名义值 $x_0$。最简单的高斯示意是：

$$
\min_x\;\sum_i\left\|\frac{r_i(x)}{\sigma_i}\right\|^2 + \sum_j\left(\frac{x_j-x_{0,j}}{s_j}\right)^2.
$$

左边让模型解释观测，右边代表事先知道的装配范围，叫**先验**。给定观测后的参数分布叫后验，找到后验最可能的位置叫 MAP。$s_j$ 越小，越不愿意让第 j 个参数漂移。这是理解代价的简化式；具体权重、鲁棒项和候选策略以实现为准。

## 看懂 M1 到 M5GB

`ras/robots/piper/calibration/geometry.py` 的 `layout` 返回各块的切片、数值缩放和先验标准差。候选不是简单的从小到大排行榜。

| 模型 | 可调的几何块 | 要检验的假设 |
| --- | --- | --- |
| M1 | 腕相机安装 `mount` | 仅安装有偏能否解释误差 |
| M2 / M3 | M2 加 J1–J5 零偏；M3 改为加底座 | 零偏与底座分别能解释多少 |
| M4 | 安装、底座、J2–J5 零偏 | 一套刚性安装与四个零偏是否足够 |
| M5 | M4 再加 `link` | 连杆几何是否也需要修正 |
| M5G / M5B / M5GB | 在 M5 上加姿态相关的 `gravity` 项、`bracket` 支架项、或二者 | 额外灵活性对新姿态是否有帮助 |

`piper/calib/templates/paper_error_model.json` 还控制测量层：例如 `backlash` 表示换方向接近时可能不同，`session_mount` 允许轮次间的安装偏移，`joint_board` 处理板的联合修正，`intrinsics` 允许内参误差，`learn_corner_sigma` 学习角点噪声。`M5B` 的 B 是 bracket，不是 B 板或 backlash。不能仅从模型名称推算存档总维数。

## 用教学 task.json 真正求解

需要[虚拟观测](capture.md)。建议限制 BLAS 线程，脚本会用 Linux 的 `fork` 分发候选和折。只运行一次，等终端出现 `finished`。

```bash
python piper/calib/fast_layered_solve.py \
  --input "$LAB/solve/task.json" --output "$LAB/solve/calibration.json" \
  --preset top4 --workers 2
```

`top4` 是四个指定候选的快捷集合，在本例包含 M4、M5G、M5B、M5GB，不是先训练全部后按成绩取前四。`full` 使用完整候选表。`pose_folds=4` 把训练姿态分成四折，轮流把一折暂时当成验证集，其余折拟合。把每个姿态在它未参与拟合时的预测收集起来，就是 OOF（折外预测）。另有会话评估任务，所以终端显示的作业数不只等于候选数。

选型会检查收敛、腕部得分和可用的标签观测。存在指尖数据时还要留意相对基线的分会话退化检查。最后用胜出的参数化重新拟合训练集，**最终 holdout 只评分，不用于挑候选**。没有独立标签时，程序不会自动补出这一证据。

```bash
python - <<'PY'
import hashlib, json, os
from pathlib import Path
p = Path(os.environ['LAB'])/'solve'
a = json.loads((p/'calibration.json').read_text())
assert a['source_sha256'] == hashlib.sha256((p/'task.json').read_bytes()).hexdigest()
r = a['solver_result']
print('数值、完整、采纳、部署:', r['success'], r['complete'], a['accepted'], a['deployed'])
print(*r['partial_remaining'], sep='\n')
for side, arm in r['arms'].items():
    print(side, arm['selected'])
    for split in ['training', 'holdout']:
        print(split, arm[split]['wrist'])
PY
```

## 读一份不完美的成绩单 {#scores}

以下是这份小样本教具的一次结果，浮点库、版本或候选改变都可能影响选型。

| 机械臂 | 选中 | 训练角点 RMS | 留出角点 RMS |
| --- | --- | --- | --- |
| 左 | M5G | 0.346 px | 1.733 px |
| 右 | M5B | 0.316 px | 0.508 px |

左右臂训练成绩相近，左臂在新姿态上却明显变差。先看 `holdout.rows` 是单张离群还是多个姿态都变差，再看 `pose_group_folds` 和 `candidates[].selection_failures`。本例每臂只有 3 个留出姿态，不能断言 M5B 普遍优于 M5G。更不能把 1.733 px 直接叫作 1.733 mm。

本次 `success=true` 但 `complete=false`。`partial_remaining` 提醒没有独立指尖、头部、控制器和夹爪任务等。`accepted` 与 `deployed` 也为假。后面练习导出是为了学习接口，不表示这个模型可以投产。

## 接上真实指尖档案时的文件名

有完整腕部求解和 `marker_capture/records.json` 时才走此**离线**分支。在新的工作副本运行，且确保 `solve_joint/` 不存在。`solve_joint_markers.py` 写的是 `task_joint.json`，但 `core/r2s_common.py` 和导出器读取的固定文件名是 `task.json`。用同一份内容建立配对，绝不能拿腕部旧任务搭配联合新解。

```bash
: "${RUN:?请设置新的完整标定档案副本}"
(
  set -e
  J="$RUN/solve_joint"
  test ! -e "$J"
  python piper/calib/solve_joint_markers.py --work-dir "$RUN"
  cp "$J/task_joint.json" "$J/task.json"
  python piper/calib/fast_layered_solve.py --input "$J/task.json" \
    --output "$J/calibration.json" --preset top4 --workers 2
)
```

联合前后比较 `pre_summary.json` 和最终的 `holdout.markers`、`holdout.wrist`，不要把预拟合报告当成最终成绩。下章拆开两个隐藏在求解器里的问题：怎样“改一点旋转”，怎样发现有些参数根本分不清。
