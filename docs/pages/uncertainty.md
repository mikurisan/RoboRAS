+++
summary = "把角点读数噪声与同一姿态共享的偏差分开，理解 Godambe 三明治协方差，亲手检查估计有没有过度自信。"
nav_title = "两层误差与协方差"
meta = "专题 · 实验 7"
hero = { theme = "advanced" }
+++
# 看见 24 个角点，等于测了 24 次吗？

假如相机支架在一次到位时轻微挠曲，这张照片里的角点会一起移动。多找几个角点能更精确地测出这次移动，但不能让支架恢复原位。把所有角点都当成独立的相机位置测量，会低估换一个姿态时的不确定性。

## 从一个平均数理解两层误差

用一个简化的标量例子。第 i 个姿态、第 j 个读数满足 $y_{ij}=\mu+b_i+\epsilon_{ij}$。$\mu$ 是想测的量，$b_i$ 是这一姿态共享的偏差，$\epsilon_{ij}$ 是各点独立的读数噪声。假设两者独立，标准差分别是 1 mm 和 0.5 mm。同一姿态取 n 个读数的均值，有：

$$
\operatorname{Var}(\bar y_i)=1^2+\frac{0.5^2}{n}\quad (\mathrm{mm}^2).
$$

当 n=25 时，正确的标准差约 1.005 mm。若把两部分都除以 25，得到的标准差只有约 0.224 mm。增加同一姿态的读数，前者不会趋近 0。要了解姿态之间的差异，需要换姿态、按组比较。

## 协方差矩阵里装的是什么

方差描述一个量围绕均值的波动，开平方就是标准差。协方差的非对角元素描述两个量一起变的方向。例如底座向右偏时，求解器可能倾向把相机安装向左调，二者的估计就可能负相关。只抄对角线会丢掉这个关系。

`daily_check/calib_cov.py` 中的 `sandwich` 把每幅图的角点残差写成“这一姿态的六维微小位姿偏差经投影造成的像素误差，加逐坐标噪声”。`Jx` 是像素对局部相机位姿的导数，`J` 是像素对全局参数的导数。二者不要混为一谈。

1. 按 `camera_session` 与 `case_group` 汇集同次曝光的板观测。用最小二乘找能共同解释角点偏移的六维修正量 `xi`，余下的信号估计 A、B 的逐坐标像素噪声。
2. 同姿态多轮修正取均值，统计姿态之间的波动，扣掉由像素噪声本身带来的位姿估计方差，得到 `Sigma_b`。代码对过小或负的特征值做下限处理。
3. 按姿态堆叠观测。若 `X` 代表相应的 `Jx`，这一组的像素误差协方差近似为 $C=\mathrm{diag}(\sigma^2)+X\Sigma_b X^T$。右边第二项会让同组像素相关。

## 为什么叫 Godambe 三明治

设 $W$ 是拟合时使用的权重，$P_0$ 是先验精度（独立先验时对角是方差倒数）。把多组相加，简化记为：

$$
A=P_0+\sum J^TWJ,\quad B=\sum J^TWCWJ,\quad V=A^{-1}BA^{-T}.
$$

$A$ 表示参数挪一点，拟合条件对变化有多敏感；$B$ 描述真实噪声会把拟合条件推得多乱。用逆敏感度把中间的扰动换算回参数，两边各夹一片，便是三明治。当前 $A$ 对称，代码用 `Ai @ Bm @ Ai`。单独用 `Ai` 的局部曲率近似叫 Laplace 对照，在共享偏差明显时两者可以相差很大，但不是每个方向都必然增大。

辨认三种实现：日检 `V_actual` 是这里的三明治；`core/manifold_core.py::compute_godambe_covariance` 同时提供频率学形式和把先验项加入中间层的贝叶斯均方误差形式，并处理 Huber 影响函数；Piper 导出器会在 `V_actual` 上加 `V_laplace @ P0 @ V_laplace`。不要手工重复加先验。日检协方差的观测行来自 `r2s_common.Arm.train` 的腕部数据，不等同于把指尖、控制器和桌面噪声全部联合求了一次。

## 从配对的 solve 目录计算

以下沿用[实验 5](solve.md)的 `task.json` 和 `calibration.json`。`cov` 在存档参数处计算，不重拟合；复算留出误差与已保存值差大于 0.01 px 时会中止，应核查输入和代码版本。

```bash
python daily_check/calib_cov.py cov --solve "$LAB/solve" --out "$LAB/cov"
python - <<'PY'
import os, numpy as np
from pathlib import Path
for side in ['left', 'right']:
    with np.load(Path(os.environ['LAB'])/f'cov/cov_{side}.npz') as d:
        V = d['V_actual']; n = len(d['names'])
        print(side, n, d['names'][:3], V.shape, d['Sigma_b'].shape)
        assert V.shape == (n,n) and np.allclose(V, V.T)
        print('最小特征值:', np.linalg.eigvalsh(V).min())
PY
```

`cov_left.npz` 和 `cov_right.npz` 是命名数组的压缩包式容器。`names` 给顺序，`x_map` 给中心，`prior_sigma` 给先验尺度，`Sigma_b` 是 6×6，`V_actual` 与 `V_laplace` 则随参数总数而变。本次左 67、右 83，不要硬编码成测试里另一组构造的 73。查看 `cov_summary.json`，左臂 A 板噪声约 0.193 px，接近生成时的 0.2；这不保证位姿方差也准确。`negative_eigs_clipped` 是需要关注的估计稳定性信号。

## 拆半检查和留出覆盖率是两道题 {#split}

```bash
python daily_check/calib_cov.py check --solve "$LAB/solve" --out "$LAB/cov" \
  --seeds 101 --splits 2
cat "$LAB/cov/covcheck_summary.json"
```

`check` 这次**会重拟合**。把训练姿态按组随机分成两半，在相同留出姿态上比较两套模型预测的相机位姿。差向量 $d$ 经双方预测协方差之和 $P$ 标准化，取 $d^TP^{-1}d/6$ 再平均，得到 `T_V`。约 1 意味着差异与预测量级相称；明显偏大时可能低估不确定性，偏小则可能过于保守。`T_L` 是 Laplace 对照。

代码要求至少 75% 的 `T_V` 在 0.5–2，且中位数在 0.7–1.5。本次两次划分左臂中位数约 3.29，右臂约 5.15，**两边都没有通过**。只有九个训练姿态和两次划分，不足以评价现实平台。正式复核应使用充分且多样的真实姿态，默认三颗种子、每颗八次；读 `passed`，不能只看进程是否正常退出。

**覆盖率**问的是另一件事：新观测落进模型声称的 90% 区域的比例是多少？`evaluate_holdout_calibration` 用 $P=G V G^T+\Sigma_b+M$ 合成参数、姿态偏差与测量噪声，比较马氏距离平方和相应维数的卡方分位数。3D 位置和 6D 全位姿要分开。`kappa_chi2_max=None` 表示没有得到相应有限界，不等于 0。`core/s2lib.py` 还提供按折评分和成对比较，`block_jackknife_covariance` 则可用于以整段轨迹为单位的删除一块重估。

<div class="note"><strong>诊断决定：</strong>后续可以拿失败案例练习矩阵运算和文件接口，但不要把这份配置作为可信后验发给真实数据生产任务。先检查姿态覆盖、独立留出和误差模型，再收集新证据。</div>
