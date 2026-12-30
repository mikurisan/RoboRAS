+++
summary = "把独立实验整理成一份可复查的报告。按症状回查文件和专题，用五道自测题检验自己是否真的会读结果。"
nav_title = "结课实验与排障索引"
meta = "复习 · 诊断练习"
hero = { theme = "references" }
+++
# 结课实验：这份标定可以交付吗？

同学发来一条消息：“场景误差 0.391 px，求解器成功，G5 也能抽样了，可以把这份参数发给操作员吗？”先不要答应。现在你是复核人，需要说出每个数字验证了什么、没验证什么，以及还要做哪一次对照。

## 第一步：找出三套数据的边界

![离线实验数据流：单板图生成场景包，双板与虚拟腕部观测进入求解与日检，单独的阶跃序列进入控制器](../media/evidence.svg)

从[环境章节](setup.md#lab)逐章生成的文件都在 `$LAB`。若改用 `offline.sh`，请在同一个已激活的终端，把 `LAB` **重新指到脚本输出的实验目录**，例如用 `export LAB=/实际输出的目录` 替换之前的空目录。脚本跑的是主线，不包含每个对照实验。不要拿单板场景的 `workcell/calibration.json` 代替手臂的 `solve/calibration.json`。

```bash
python - <<'PY'
import hashlib, json, os
from pathlib import Path
root = Path(os.environ['LAB'])
def read(name):
    return json.loads((root/name).read_text())
a = read('solve/calibration.json')
assert a['source_sha256'] == hashlib.sha256((root/'solve/task.json').read_bytes()).hexdigest()
r = a['solver_result']
print('求解、完整、采纳、部署:', r['success'], r['complete'], a['accepted'], a['deployed'])
checks = read('cov/covcheck_summary.json')
g5 = read('dr_main5_config.json')['groups']['G5']
for side, arm in r['arms'].items():
    px = arm['holdout']['wrist']['corner_rms_px']
    print(side, arm['selected'], '留出 px:', round(px, 3),
          '拆半通过:', checks[side]['passed'], 'G5 维数:', len(g5[side]['shift']))
print('日检:', read('recheck/result.json')['verdict'])
PY
```

本次运行得到 `True False False False`，左、右腕留出约 1.733、0.508 px，拆半均为 `False`，G5 两侧各 16 维，日检 `FAIL`。如果读数不同，先保存自己的结果和环境，不要编辑 JSON 去匹配教材。散列相同只证明这两个文件配对；复核协方差、随机化配置和复拍记录时，还要核对各自的来源与生成参数。

## 第二步：做一个有反例的报告

复制[实验记录模板](../media/report.md)，填一页即可。以下三项任选两项做对照，最后写一条否定结论和一个能辨别原因的下一步。

| 要检验的说法 | 动手反驳或支持 | 至少保留什么 |
| --- | --- | --- |
| 板拟合好，所以物体一定放对了 | [只移动模型里的盒子](scene.md#move)，照片不变 | 两张叠加图、板 RMS、盒子中心像素变化 |
| 已拟合出延迟，所以所有动力学参数都可信 | [查看阶跃实验](control.md)的秩和未激发项 | 输入目标、响应、延迟、参数数与秩 |
| 留出像素越低，法兰误差必然越小 | [让两种估计器对比已知真值](platforms.md#bench) | 同一份真值、同一批留出姿态、两列不同单位的指标 |

**一份合格的简答**：本次不能把参数交付实机。0.391 px 来自另一组合成场景。腕部模型虽然求解成功，但没有独立指尖观测，拆半检查没有通过；左臂日检离散度为 5.37，超过默认失败线 3.0。G5 成功只证明配置能被读取。下一步先在离线实验中补充不同方向和距离的姿态，保留全新的独立姿态组，再比较留出误差与拆半稳定性。若使用真实档案，还要确认设备身份、实际复拍和指尖误差。不能从这次合成结果推断真实设备坏了。

## 出错时先查哪一层 {#errors}

| 症状 | 第一件要查的事 | 复习 |
| --- | --- | --- |
| `No module named ras` 或 `cv2` | 当前目录是否有 `ras/`，`sys.executable` 与安装依赖的解释器是否一致；直接运行脚本时设置根目录 `PYTHONPATH` | [安装](setup.md) |
| 运行成功却找不到文件 | `scene` 冒烟是否省略了 `--out`？`offline.sh` 是否另建了目录？ | [工作目录](setup.md#lab) |
| 输出已存在、任务摘要校验不符 | 不覆盖旧档；核对 `task.json` 与 `calibration.json` 的批次，检查是否在原件运行过 `gen_piper.py` | [基准副本](platforms.md#bench) |
| 模型悬在桌子下或左右镜像 | 对原点、三个轴、单位做一次手算，查 `T_world_board` 与逆矩阵 | [坐标系](frames.md) |
| 角点 RMS 很低但深度错了一成 | 量实物格距，确认图片裁剪和内参，复做 1.1 倍实验 | [尺度](camera.md#scale) |
| 调查 `accepted=false` | 读 `reasons`；查同帧 A/B 数量、倾角、模板与图像是否对应 | [调查](survey.md) |
| `unexpected keyword argument 'preserve_order'` | 本基线调用与签名不匹配；不要删掉安全检查、手写通过的计划或连机试错 | [规划阻断](motion.md#blocker) |
| 设备忙、左右臂读数对不上 | 停止使用并核对设备占用、序列号和总线绑定，不强删锁 | [采集边界](capture.md) |
| 留出远差于训练、拆半不通过 | 查姿态是否分组、防止泄漏，检查姿态覆盖、共享噪声与弱可辨识参数 | [选型](solve.md#scores)、[协方差](uncertainty.md#split) |
| `External OpenUSD scene assets missing` 或组名变成数字 | 前者缺完整发布包，后者查 Bash 特殊变量；它们是两个问题 | [采集预检](collection.md#groups) |
| 日检返回 2 | 同时检查 `result.json`、`report.md` 和异常输出，区分业务失败与参数错误 | [日检](daily.md#example) |

## 术语速查：从问题回到原理

- **一个点在谁的坐标系？** [内参、外参、畸变、PnP 与平面多解](camera.md)；[齐次坐标与逆变换](frames.md)。
- **已知关节角能走到哪里？** [FK、IK、碰撞余量和离散采样](motion.md)；[手眼标定](motion.md#handeye)；[关节反馈与双板观测](capture.md)。
- **为什么有些参数求不准？** [先验、MAP、交叉验证](solve.md)；[SO(3)、SE(3)、雅可比、秩与 LM](manifold.md)。
- **运动的误差怎样看？** [阶跃、饱和、时延、单调回归与 Same-Action](control.md)。
- **不确定性如何传到仿真？** [Godambe、共享误差、覆盖率](uncertainty.md) → [SAEP 等效投影](saep.md) → [G1–G5、相关采样和 gamma](sampling.md)。
- **回合是否可用于训练？** [物理步、图像、动作标签和 HDF5 审计](collection.md)；[外观与物理的区别](platforms.md)。

## 合上答案，给同伴讲一遍

<details class="exercise"><summary>1．同一姿态拍到两块板，共 70 个角点，等于 70 次独立到位吗？</summary><p>不等于。它们共享同一次关节反馈、到位偏差与相机位姿。多角点能帮助定位图案，却不能替代多次独立到位。</p></details>

<details class="exercise"><summary>2．为什么 +179° 到 −179° 不该让关节绕回 358°？</summary><p>圆上最短角差是 +2°。这解释了优化残差为什么要处理角度周期；实际关节可能有限位、线缆与碰撞约束，最短角差不是运动许可。</p></details>

<details class="exercise"><summary>3．若 G5 的扰动标准差放大两倍，对应协方差变几倍？</summary><p>对直接乘二的随机向量，协方差乘四。还要检查采样器实际缩放的是哪一部分，哪些分量另有固定中心或上限。</p></details>

<details class="exercise"><summary>4．一天后头相机看指尖仍准确，能否排除腕相机被碰歪？</summary><p>不能。头相机到指尖的观测链不经过腕相机。需要腕部看板或其他独立的腕相机验证。</p></details>

<details class="exercise"><summary>5．物理步长 4 ms、每 15 步一张图，首个标签为什么不是第 15 步？</summary><p>从 0 开始计数，本段的目标索引是 0 到 14；第 14 步为 56 ms，第 15 步已经是下一帧的观察边界。</p></details>

## 继续查证

查实现用[上游仓库](https://github.com/Roboparty/RoboRAS)及本地版本的 `README.md`、`tests/test_opensource_smoke.py`。查研究问题和实验条件用[原论文](https://arxiv.org/abs/2612.12589)与[项目页](https://roboparty.github.io/RoboRAS/)。若网页、论文、当前代码与课程读数不一致，先对齐版本、输入、随机种子、指标定义和单位。使用与分发原项目需遵守其 `LICENSE` 的非商业研究、署名和引用要求。
