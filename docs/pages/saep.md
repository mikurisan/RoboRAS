+++
summary = "用两个位置、一个旋钮手算最优近似。再看 Piper 怎样把高维标定的不确定性折到 16 个可调参数上。"
nav_title = "SAEP 等效投影"
meta = "专题 · 实验 8"
hero = { theme = "pico" }
+++
# 仿真只有一个旋钮，该调到几？

现实里有很多种误差，模拟器却未必能分别调整。比如连杆弯曲随姿态变化，仿真包可能只允许移动底座、改关节零位和移动相机。直接删除没有对应开关的参数，会把它们在工作区里造成的偏差也一并扔掉。

SAEP（Sim-Admissible Equivalent Projection，仿真可实现的等效投影）换了问题：**不用把每个真实参数都复制进去，能不能用现有旋钮，尽量复现关心的那些动作结果？**

## 两个位置的手算题

假设真实系统在近处比模型偏右 1 mm，在远处偏右 5 mm。仿真只有一个底座平移量 $s$，对两处作用完全一样。两处同样重要时，最小化 $(1-s)^2+(5-s)^2$，得到 $s=3$。近处多补 2 mm，远处少补 2 mm。这两项无法同时清零。

<figure class="interactive" id="projection">
<label for="near-weight">近处权重（远处固定为 1）<output for="near-weight">1</output></label>
<input type="range" id="near-weight" min="1" max="9" value="1" step="1">
<svg viewBox="0 0 360 110" role="img" aria-label="近处误差一毫米，远处五毫米，绿色菱形为两者的加权最优解">
<path d="M30 59H330" stroke="#8b9aaa" stroke-width="1.5"/>
<path d="M80 49V69 M280 49V69" stroke="#276eb0" stroke-width="3"/>
<path d="M80 57H280" stroke="#276eb0" stroke-dasharray="4 4"/>
<g id="estimate" transform="translate(180 0)"><path d="M0 50L9 59L0 68L-9 59Z" fill="#187860"/><text x="0" y="32" text-anchor="middle">3.00 mm</text></g>
<g text-anchor="middle"><text x="80" y="89">近处 1 mm</text><text x="280" y="89">远处 5 mm</text></g>
</svg>
<figcaption aria-live="polite">最优平移 3.00 mm；近处残差 −2.00 mm，远处残差 +2.00 mm。</figcaption>
</figure>
<script defer src="../media/projection.js"></script>

把近处权重调到 3，结果是 2 mm，两个残差变成 −1 和 +3。注意 $3\times(-1)+1\times3=0$。这就是“正交”在这个例子中的意思：沿着唯一可调的方向再推一点，已经不能让加权平方和一阶下降。改变目标工作区和权重，答案也会变。

## 从手算到矩阵 K

设完整误差参数为 $x=(a,b)$，近处响应 $a$，远处响应 $a+2b$。取 $a=1,b=2$ 就得到上述两点。完整模型对应的两行是 `[1,0]`、`[1,2]`，可调模型在两处的行都是 `[1]`。等权时 $s=a+b$，因此投影矩阵 $K=[1,1]$。这里的 K **不是相机内参**。

```bash
python "$LESSONS/sources/fold_lab.py"
```

[完整的两点实验](../sources/fold_lab.py#L7)用 `core/manifold_core.py` 中的 `s2r_orthogonal_equivalent_projection` 计算。把 $a,b$ 的方差都设为 1，协方差为 0.25，则等权时 $\mathrm{Var}(a+b)=1+1+2\times0.25=2.5$。权重 3:1 时 $K=[1,0.5]$，方差为 1.5。若只保留 a，预测两处都偏 1 mm，就漏掉了远处 4 mm 的影响。

一般地，对工作区中第 i 个查询，$G_i$ 是完整参数到任务变化的雅可比，$H_i$ 是可调参数到同一任务变化的雅可比。完整参数有 p 个、可调参数有 q 个，则投影是 q×p：

$$
K=\left(\sum_i w_i H_i^T H_i\right)^+\left(\sum_i w_i H_i^T G_i\right),\quad E_i=G_i-H_iK.
$$

上标 `+` 表示伪逆，适合处理有冗余的方向。通用实现还可加小的 `reg_eps` 稳定数值；课堂手算将其设为零。投影后的均值是 $K\hat x$，协方差是 $K V K^T$。剩下的 $E_i$ 描述线性近似下无法吸收的部分，并非无关紧要的垃圾。

| 函数返回键 | 怎么解读 |
| --- | --- |
| `orthogonality_fro_err` | 加权 $H_i^TE_i$ 求和后的矩阵范数。小表示一阶条件满足，不等于每个残差都小 |
| `pythagorean_trace_err` | 总方差迹与已解释、剩余两项之和的差。迹是对角元素之和 |
| `variance_explained_ratio` | 在所选任务、尺度和工作区上被解释的参数方差份额，不是抓取成功率 |
| `cov_rem_total_ws` | 剩余参数协方差在任务空间的平均，加上调用时传入的姿态偏差项 |

## Piper 的导出器为什么用 49 维

这里要分清**通用推导、离线分析、运行时配置**。`piper/export_saep_dr_config.py` 是面向实际采样接口的实现，不是把任意模型的前 16 个数切出来。

1. `_build_S` 按 `names` 建立一个 49 行的映射。板位置等标定辅助量不变成仿真旋钮，会话安装修正按平均值并入 `mount`。用 $S V S^T$ 传播已有协方差，而不是把辅助量假设为已知真值再拟合。
2. 前 16 项 $\theta$ 是底座 6、J2–J5 零偏 4、腕相机 6。其余 33 项 $\psi$ 按连杆 18、重力项 2、反向间隙 6、内参 7 组织。它是导出器的固定布局，不是所有分层候选都恰有这 49 个自由参数；例如 `bracket` 在 `_build_S` 中没有单独映射，要审查适用性。
3. 在采样关节位置和正反接近方向上计算法兰、相机各 6 维的变化。`--lc` 默认 0.25 m，用特征长度给弧度误差与米制平移相对加权。内参变化用多深度点的像素影响近似成相机位姿变化。
4. 此处的 $K$ 只把 33 项折到 16 项，完整映射为 $[I\ K]$。以包里已有的基准为中心，导出附加 `shift` 和 `cov_theta`，另将相机未吸收部分合入 `cov_b`。不能再把整份绝对外参加一遍。

## 把实验 7 的输出接到导出器

```bash
python piper/export_saep_dr_config.py --cov-dir "$LAB/cov" \
  --solve-dir "$LAB/solve" --n-cfg 12 --out "$LAB/dr_main5_config.json"
python - <<'PY'
import os, json, numpy as np
from pathlib import Path
c = json.loads((Path(os.environ['LAB'])/'dr_main5_config.json').read_text())
print(c['schema'], c['order'], c['kappa_max'])
for side, g in c['groups']['G5'].items():
    print(side, len(g['shift']), np.shape(g['cov_theta']), np.shape(g['cov_b']))
    print(c['diagnostics'][side]['min_eig_raw'])
PY
```

期望 `c2_dr/main5/1`、16、`(16,16)`、`(6,6)`。本例 `--n-cfg 12` 为教学小样本，脚本默认 100；两者都不能替代检查实际任务覆盖。`--kappa-left`、`--kappa-right` 的默认值是 1.37、1.00，并不是从你这次 `covcheck_summary.json` 自动读出的置信界。应核实其数据依据。

`piper/s2r_fold_piper.py` 则在留出姿态比较直接截取与折叠，输出分析 JSON。它用的查询、任务尺度和参数排列可能与运行时导出器不同。下一章用**配置文件里的顺序**读取回合样本。
