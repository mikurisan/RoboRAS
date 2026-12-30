+++
summary = "用六个关节角算出法兰位置。再反过来思考：看得见标定板、到得了目标点，为什么仍可能撞到东西？"
nav_title = "运动学与路径检查"
meta = "专题 · 仅离线"
hero = { theme = "kinematics" }
+++
# 手腕要到哪里，路上会碰到什么？

把手臂想成由几段尺通过转轴连接起来的链条。每个关节角都已知，就能顺着链条找到末端。这是**正运动学 FK**。反过来，先定好相机从哪里看板，再找一组关节角把它送到那里，是**逆运动学 IK**。前者给定模型就能计算；后者可能无解，也可能有多种肘部姿态。

## 从底座走到镜头

记世界、底座、法兰、腕相机分别为 W、B、F、C。关节向量 $q$ 有六个分量。三个变换相乘：

$$
T_{WC}=\underbrace{T_{WB}}_{\text{base}}\;\underbrace{T_{BF}(q)}_{\mathrm{FK}}\;\underbrace{T_{FC}}_{\text{mount}}.
$$

`ras/align/robot/solve/kinematics.py` 的 `SerialChain.forward` 逐关节连乘 `origin @ Rot(axis*q) @ tip`。`origin` 和 `tip` 是固定安装关系，`axis` 是关节系内的单位转轴。DH 是用连杆长度、偏距、扭转和关节角描述串联链的一种记法；URDF 是用连杆和关节描述机器人结构的文件格式。两种来源都得先确认关节次序和轴向。

下面在内存中改变左臂 J2 的**零偏**，模拟“编码器读 0，但真实角度略偏”。不连接驱动。

```bash
python - <<'PY'
from ras.robots.spec import load_spec
import numpy as np
spec = load_spec('piper')
chain = spec.chain('left')
q = np.zeros(6)
T = chain.forward(q)
d = np.zeros(6); d[1] = np.deg2rad(1)
U = chain.forward(q, zero_rad=d)
print('基座系下的末端位置 m:', T[:3,3])
print('J2 偏 1 度，末端位移 mm:', 1000*np.linalg.norm(U[:3,3]-T[:3,3]))
PY
```

本次 J2 的结果约为 1.86 mm。把 `d[1]` 换成 `d[5]` 再算。末端位置变化可能很小，朝向却变了；若相机离转轴还有一段距离，它的位置仍会变。只观察一个点往往不足以分辨偏差来源。

## 手眼标定：把镜头固定在法兰上 {#handeye}

腕相机就是随“手”移动的“眼”。已知每一帧的法兰位姿 $T_{WF}$，再用板角点求出相机位姿 $T_{WC}$，就能倒推出 $T_{FC}=T_{WF}^{-1}T_{WC}$。如果安装牢固，多帧应给出近似相同的答案。这里的 `wrist_handeye` 固定世界中的板和法兰位姿，用多帧原始角点共同拟合一个安装变换。

做一个无噪声的反例。把法兰放在板上方 60 cm，镜头相对法兰向右 3 cm。取三个已知位置，先生成像素，再把像素交回去求解。`np.eye(4)` 创建没有旋转、没有平移的变换；`[:3,3]` 取最后一列的前三个数，也就是平移。

```bash
python - <<'PY'
import numpy as np
from ras.align.robot.solve import WristView, project_points, solve_wrist_handeye
P = np.array([[x,y,0.] for y in [-.05,0,.05] for x in [-.10,0,.10]])
K = np.array([[800.,0,320],[0,800.,240],[0,0,1.]])
M = np.eye(4); M[0,3] = .03
views = []
for x in (-.04, 0, .04):
    T = np.eye(4); T[:3,3] = [x,0,-.60]
    uv = project_points(np.linalg.inv(T @ M), P, K, np.zeros(5))
    views.append(WristView(P, uv, K, T))
for label in ['准确法兰', '法兰记录多 10 mm']:
    fit = solve_wrist_handeye(views)
    print(label, '安装 x (mm):', round(1000*fit.T_link_camera[0,3], 2),
          'RMS (px):', round(fit.rms_px, 5))
    if label == '准确法兰':
        for v in views:
            v.T_world_link[0,3] += .01
PY
```

两次的像素误差都接近零，估出的安装却从 30 mm 变成 20 mm。因为三次法兰朝向都相同，世界里多出的 10 mm 可以被安装量完整抵消。**法兰位姿是输入假设，不是被这次实验验证的结论。** 换不同朝向、再让头相机看指尖，就有机会把误差来源分开。若要同时估计关节与安装，可看 `kinematics` 模式的 `chain`、带 `q_rad` 的 `views` 和 `options`，或继续本课的[分层标定](solve.md)。

## 怎样挑标定姿态

`ras/align/robot/capture/autoplan.py` 的 `plan_arm` 大致按下面几道关卡筛选，并可能补充候选。看源码时把候选数量当成漏斗，不要只看最后剩下多少个。

1. **能不能到**：采样不同距离、倾角和滚转的观察方向，用 IK 寻找关节解，并检查关节边界。设计限位与固件限位应取共同允许的范围。
2. **能不能看清**：把板角点投到腕相机，检查正深度、朝向、图像边距和角点数。`planning.predict_visibility` 只判断几何可见性，并不证明没有遮挡。
3. **值得不值得拍**：若 30 个姿态几乎一样，重复照片只能降低部分随机噪声。改变关节组合，让不同误差在图上留下不同的变化。`select_identifiable_poses` 可用最小奇异值或 D-opt 判据挑选提供互补信息的姿态。
4. **能不能沿路到达并返回**：`SphereClearance` 用球近似机械结构，核对桌面、支架、另一条臂等。还要检查姿态之间的连接段和回程。模型没有记录的电缆、人和障碍物不会凭空出现在检查中。

## 小实验：两端安全，中间碰撞

人为构造一个单关节世界，关节在 0 rad 附近时会擦到立柱。令虚拟间隙为 `0.2 * abs(q) - 0.01` 米。下面调用项目原有检查器，而不是在终端驱动关节。

```bash
python - <<'PY'
from ras.align.robot.capture.planning import check_path
def clearance(q):
    margin = .2 * abs(q[0]) - .01
    return dict(safe=bool(margin >= 0), minimum_margin_m=margin, reasons=['post'])
for step in [.25, .025]:
    r = check_path([-.1], [.1], clearance, step_rad=step)
    print(r['samples'], r['safe'], r['minimum_margin_m'], r['continuous_collision_proof'])
PY
```

步长 0.25 时只查两个端点，最小间隙为 +10 mm；步长 0.025 时查 9 个点，发现 −10 mm。最后一项始终为 `False`：采样不是连续扫掠体证明。`piper/calib/fast_calib/optimize_plan_tsp.py` 用最大关节变化 $\max_j|q'_j-q_j|$ 衡量一段路，重排访问顺序以减少行程，重排后仍需重新审查每段路径。所谓“零损失”指不主动删掉已选姿态，不保证所有照片都能通过检测。

## 当前版本的 auto-plan 阻断 {#blocker}

以下是**离线复现命令，不是必须通过的课程步骤**。`--pilot` 只缩短计划，不执行。它跟后面会运动的指尖采集 `--mode pilot` 完全不同。

```bash
python -m ras robot auto-plan --workcell "$LAB/workcell.json" \
  --pilot --out "$LAB/pilot.json"
```

在 `728facc` 和本课双板图上，实际进入 `autoplan.py` 的 `plan_arm` 后报 `TypeError: plan_capture() got an unexpected keyword argument 'preserve_order'`。调用方传入 `preserve_order=True`，`ras/align/robot/capture/planning.py` 的 `plan_capture` 签名没有该参数。用下面的只读命令核对自己的版本：

```bash
python - <<'PY'
import inspect
from ras.align.robot.capture.planning import plan_capture
print(inspect.signature(plan_capture))
PY
```

出现这一错误不是缺少 GPU 或相机。**到此停止真机路线**，请维护者对齐接口并重新验证排序、限位、路径和覆盖率，不要删掉检查、伪造 `planned` 或使用旧计划。即使其他版本能写出 JSON，也要区分 `status=planned` 和带 `advice` 的覆盖不足。下一章直接用名义基线生成虚拟观测，不需要 `pilot.json`。
