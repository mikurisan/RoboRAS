+++
summary = "让一个虚拟关节跟随阶跃，找回 40 ms 延迟。用夹爪和 Same-Action 回放区分静态映射、动态响应与真实验证。"
nav_title = "控制器、夹爪与同动作验证"
meta = "实验 6 · 时间序列"
hero = { theme = "transport" }
+++
# 为什么命令发出了，手还没到？

几何标定问“给定关节角，手在哪里”。动态标定问“给定一串命令，多久以后关节角才会是多少”。即使上一章的每一根连杆都量对了，仿真若把目标直接当成实际位置，仍会提前碰到物体。

## 从一条阶跃曲线读参数

![0.10 秒后关节目标阶跃到 0.12 弧度，合成反馈稍后开始移动，换向时经过平滑过渡](../media/step.svg)

图来自[练习脚本](../sources/step_lab.py#L9)产生的 `step.json`。虚线是目标，实线是合成响应，不是真机测量。突然改目标叫阶跃，匀速往上改叫斜坡。前者容易看出起动延迟，后者有利于观察持续跟随。

| 变量 | 看哪段曲线 | 含义 |
| --- | --- | --- |
| `delay_s` | 目标改变到开始响应 | 有效延迟。驱动按离散候选比较，不是随意平移后的分数 |
| `tau_fast_s`、`tau_slow_s` | 追赶和接近终点 | 前级响应与输出滤波的时间尺度 |
| `max_velocity` | 长距离追赶段 | 有效速度限制，rad/s |
| `max_acceleration` | 起停和换向 | 速度改变快慢的有效参数，rad/s²，不是硬件安全证书 |

`AccelerationMoveJ.replay` 在给定时间网格上取延迟前最近一次命令并保持，称为零阶保持。再考虑距离、速度上限与刹车距离，更新前级目标，最后经滤波得到响应。命令时间可以不等间隔，回放 `grid` 必须等间隔且递增。

## 实验：把答案藏起来再拟合

```bash
python "$LESSONS/sources/step_lab.py" "$LAB"
python -m ras robot calibrate --mode controller \
  --input "$LAB/step.json" --output "$LAB/driver.json"
python - <<'PY'
from pathlib import Path
import os, json
r = json.loads((Path(os.environ['LAB'])/'driver.json').read_text())['solver_result']
j = r['diagnostics']['joints'][0]
print('延迟、RMS:', j['selected_delay_s'], r['rms_rad'])
print('秩/连续参数数:', j['data_rank'], j['parameter_count'])
print('未激发:', j['unexcited_parameters_held_at_initial'])
PY
```

本例只有一个关节，仍要把 `command_q` 写成“命令条数 × 1”的二维数组，`measured_q` 为 340×1，`initial` 为长度 1 的向量。第一条非零目标在 0.100 s，模型延迟 0.040 s，网格每 0.005 s 更新一次，首次非零位置出现在 0.145 s。不要直接把首次非零时间差当作连续系统的延迟真值。

求解器从 20、40、60 ms 中选出 40 ms，RMS 接近零。但本次局部秩仅 2/4，`tau_fast_s` 和 `max_velocity` 留在初值。这里用同一种模型生成并拟合，未加测量噪声，恰好对上不代表真实设备能达到该误差。可以在脚本副本中去掉 40 ms 候选，换新目录重跑，观察其他参数是否开始补偿。

实际辨识需分别保存训练和独立测试波形。`ControllerTrace` 要有 `command_t`、`command_q`、`grid`、`measured_q`、`initial`；模型用对数参数保持时间常数和限制为正。`solve_task` 会拒绝标成 `split=holdout` 或 `fit_permitted=false` 的控制器拟合输入。若怀疑相机和反馈时钟不同步，`temporal` 模式按 `observed(t) ≈ reference(t + offset_s)` 估计偏移；静止信号无法可靠辨认时间差。

## 夹爪：开多宽和多久到位是两件事

假设四个命令依次变大，卡尺读数却为 1、23、21、58 mm。中间发生了一次反向跳动。期望开度随命令单调增加时，可以把冲突的两点合并为共同的 22 mm，这就是保序回归的直觉。

```bash
cat > "$LAB/grip.json" <<'JSON'
{"mode":"gripper", "command_m":[0,0.02,0.04,0.06],
 "measured_m":[0.001,0.023,0.021,0.058]}
JSON
python -m ras robot calibrate --input "$LAB/grip.json" --output "$LAB/grip-fit.json"
cat "$LAB/grip-fit.json"
```

`ras/align/robot/solve/mapping.py` 用加权 PAVA 合并相邻违规段，再分段线性插值。输出约为 `0.001, 0.022, 0.022, 0.058` m，平坦区反查时无法唯一恢复命令。若开合方向有滞回，要分方向考虑。静态开度映射不包含夹爪运动过程，更不是完整的 Selected-C 动态参数包。

## 时钟偏移不一定是机械延迟

两台记录仪拍到同一次动作，时间戳对不上。如果不先弄清时钟差，可能把时间戳的误差也算到驱动器上。`temporal` 模式检验的是 `observed(t) ≈ reference(t + offset_s)`。以下直接调用它的 Python 函数。每个样本间隔 10 ms，把观测值相对时间标签提前 4 个样本，再把曲线换成一条水平线。

```bash
python - <<'PY'
import numpy as np
from ras.align.robot.solve import estimate_time_offset
t = np.linspace(0, 2, 201)
for x in [np.exp(-10*(t-.8)**2), np.ones(t.size)]:
    fit = estimate_time_offset(t, x, t[10:-10], x[14:-6], bounds=(-.08,.08))
    print('可辨识:', fit.identifiable, '候选时间偏移 (s):', round(fit.offset_s, 4))
PY
```

第一行找到 `+0.04 s`。第二行 `identifiable=False`：静止读数无论往哪边挪都一样好，不能采信返回的数值。程序只比较所有候选时间差都能插值的共同区间。即使能匹配，也不能凭这条曲线证明两个时钟已经同步，或定位延迟的物理来源。

## Same-Action：别把答案喂回去

真实与模拟两侧接收相同的带时间戳命令。模拟器可以读真实初态，却不能在每个时刻把真实角度塞回仿真。否则即使模型预测很差，看上去也像紧贴真机。这里“闭环”指模拟内部用自己的状态做反馈，真实后续轨迹只用于评分。

- **A 层**用 `StreamingAccelMoveJ` 把原始命令变成平滑的位置、速度目标。
- **B 层**用比例和微分反馈（PD）追这些目标。位置误差像弹簧，速度误差像阻尼；实现还有限力和限速。验证脚本以 5 ms 步长积分简化关节模型。
- **C 层**是夹爪响应，`GripperSimC` 的接口有米和毫米之间的转换。

还有两个容易误读的通用求解模式，均不执行仿真。`causal_residual`（别名 `driver_residual`）从训练轨迹和 `driver_targets` 拟合修正量，让 A 层目标与过去的命令做加权平均，后者权重在 0 到 0.2 之间。权重有界不代表瞬时速度一定合规。`ab_handoff` 接收调用方给定的 `physical_B`，生成位置、速度目标和 USD 配置，`simulator_executed` 仍为假。运行时接口是 rad 与 rad/s；写 USD 角度属性时还要转成度。不能据此声称已经辨识出真实摩擦和惯量。

`piper/verify/plan_same_action_traj.py` 离线读 `workcell.json`、`plan.json` 和带固件限位的采集 `result.json` 生成轨迹。`run_real_rollout.py` **会运动**，需要现场急停监护和已复核的配置，约每 60 ms 下发命令、约 200 Hz 记录反馈。这里跳过执行，只演示如何使用已有真实回放与匹配的机器人包：

```bash
: "${ROLLOUT:?指向 rollout_real.json}" "${ROBOT_PKG:?指向匹配的机器人包}"
python piper/verify/eval_dynamics_only.py --rollout-json "$ROLLOUT" \
  --package-dir "$ROBOT_PKG" --out-dir "$LAB/rollout_eval"
```

`_load_package_dynamics` 在包的 `scene/calibration/` 等处寻找 `left_100.json`、`right_100.json` 和 `gripper.json`，并读取 B 层设置。它需要与包格式匹配的参数，而不是把本课 `driver.json` 改个名字。`same_action_metrics.json` 分 `command_vs_real`、`sim_A_vs_real`、`sim_AB_vs_real` 和 `gripper`；`sim_trajectories.npz` 可配合跟踪图复查。`est_lag_ms` 的正号表示被比较信号**领先**参考信号，不能按名字猜方向。

<details class="exercise"><summary>同一段轨迹，A 层比原命令更贴近真机，AB 层却落后更多，先查什么？</summary><p>先核对时间原点和步长，再看 B 层的目标速度、阻尼、力和速度限幅，以及是否重复加入了延迟。动态问题没有排干净前，不要改几何外参去追一段运动曲线。</p></details>
