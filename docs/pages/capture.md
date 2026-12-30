+++
summary = "从一条观测读懂姿态、轮次、反馈与留出集。用虚拟相机合成训练任务，再对照真实双臂和指尖采集流程。"
nav_title = "腕部与指尖观测"
meta = "实验 4 · 真机流程只读"
hero = { theme = "arms" }
+++
# 一次拍摄究竟记录了什么？

机械臂按命令停在一个位置，相机拍到两块板。求解器需要知道**哪条臂、哪个姿态、哪一轮、拍摄时关节实际读数、哪个像素对应板上哪个点**。只有 PNG，无法把图像误差追溯到运动链。

## 先用虚拟腕相机生成 task.json

完成[双板调查与名义基线](survey.md)后执行。脚本读教学基线、改动内存里的虚拟支架、产生数值观测。它不依赖 `plan.json`，也不执行运动、真实图像检测或安全验证。

```bash
python "$LESSONS/sources/wrist_lab.py" "$LAB"
python - <<'PY'
from pathlib import Path
import json, os
p = Path(os.environ['LAB'])/'solve/task.json'
task = json.loads(p.read_text())
r = task['wrist'][0]
print(r['key'], r['role'], r['raw_q_rad'])
print('第一个角点：', r['object_board'][0], '→', r['image_points'][0])
train = {r['case_group'] for r in task['wrist']}
test = {r['case_group'] for r in task['holdout']['wrist']}
print(len(train), len(test), '重叠:', train & test)
assert train.isdisjoint(test)
PY
```

[脚本 observations 函数](../sources/wrist_lab.py#L16)让虚拟相机对准两块板，每臂 12 个关节姿态。相机局部 x 方向固定加 2 mm 安装误差，同一姿态共享一份标准差 0.25 mm 的随机平移，每个像素坐标再加标准差 0.2 px 的独立噪声。它故意简化了真实世界：没有指尖、没有真实碰撞几何，也没有控制器反馈误差。**生成的基线与关节角不能用于设备。**

![示例中同一姿态下 A、B 板和两轮观测放在同一列，留出姿态放在独立一列](../media/poses.svg)

每臂 9 个训练姿态，各拍 2 轮、每轮 2 块板，因此共 $2\times9\times2\times2=72$ 行。另有每臂 3 个留出姿态，只拍一轮，共 12 行。每行又有 12 对角点。**72 行不是 72 个独立姿态**。不要把行打散后随机划分训练和测试。

## 一行观测如何进入残差

| 字段 | 在本例中的意义 |
| --- | --- |
| `key`、`role`、`board` | 唯一记录名、左右臂和板名；同一组可有 A 与 B 两行 |
| `case_group`、`session` | 姿态身份与分组后的会话标记。复拍应保留同一个姿态身份 |
| `camera_session` | 相机安装所属轮次。本例留出行标记 `test`，仍使用 `r1` 的安装条件 |
| `raw_q_rad`、`requested_q_rad` | 真实记录里分别是反馈与目标；教具里相同。两者在真机上可能不同 |
| `motion_direction` | 接近方向，帮助估计反向间隙；教具用相对中性姿态的符号简化 |
| `object_board`、`image_points` | 板上 N×3 米制点和 N×2 像素，一一对应 |
| `K`、`D`、`resolution` | 成像参数和图像尺寸 |

核心关系是“用反馈算手腕在哪里，再预测点投到哪里”。如果错误地把命令当反馈，机械臂没到位的误差就可能被吸收到相机外参里。`prepare_layered.py` 的 `_feedback_q` 优先挑 `independent` 反馈，缺少时还会尝试普通 `q_rad`，因此不能仅凭文件存在就认定读数独立。

## 有现场档案时：双轮采集和离线整理

<div class="note"><strong>设备边界：</strong>以下不是新手操作清单。已知的规划阻断未解除、没有合格操作员现场监护急停、左右设备身份不明或环境与审查计划不符时，不得执行运动。课程脚本不设置任何急停确认变量。</div>

`piper/calib/read_feedback.py` 使用只接收的 SocketCAN 读取反馈，`--output` 要求新目录。注意它的 `--can-left`、`--can-right` 在没有环境覆盖时分别是 `can0`、`can1`，而 `ras/robots/piper/runtime.py::config_from` 缺少配置时**恰好相反**。必须按现场 USB-CAN 序列号与布线确认身份并显式配置，不能猜。`ownership.py` 负责占用检查和设备锁；忙时先找设备使用者，不要强删锁。

`piper/calib/fast_calib/run_fast_pipeline.sh` 是**会使真机运动**的总控。它检查 `PIPER_OPERATOR_AT_ESTOP` 是否为 `CONFIRMED`，用于确认手边有急停的操作员在场。环境变量不能代替现场监护，不要把确认写进启动文件或全局环境。阅读它的五个步骤，便能在已有档案中追踪数据：

1. 对已审查计划进行 TSP 访问顺序优化，形成 `plan_tsp.json`。TSP 在这里是“从起点依次访问各姿态再回来”的路径问题。
2. `fast_capture_run.py` 分两轮采集，写到 `capture-r1/`、`capture-r2/`。RGB、CAN 关节反馈和 `snapshots/<id>/record_raw.json` 先落盘。A、B 和相机安装应保持一致。
3. 设备停放并释放后，`offline_enrich_capture.py` 并行检测和核验，写 `record.json`、`capture.json`、`head_pnp.json`、`evaluation.json`。原始数据还在时，先查离线检测失败原因，不要立刻重动机器人。
4. 第一轮 `head_pnp.json` 求出 `solve/head.json`。`prepare-layered` 合并轮次、处理板注册、划分训练与留出，输出 `solve/task.json`。失败检查 `acceptance_reasons` 和观测缺失记录。
5. `fast_layered_solve.py` 才开始拟合。训练、交叉验证和最终留出评分见[下一章](solve.md)。

下面只适用于已经有两轮**真实档案副本**的离线电脑。先把 `RUN` 指向副本根目录，`REPLAY` 单独保存复算结果，勿混用课程的 `head.json`。本版本的 `python -m ras robot` 没有 `capture-run` 子命令。

```bash
: "${RUN:?请先设置真实档案副本目录}"
REPLAY=$(mktemp -d)
python -m ras robot calibrate --mode head_pnp \
  --input "$RUN/capture-r1/head_pnp.json" --output "$REPLAY/head.json"
python -m ras robot prepare-layered \
  --capture "$RUN/capture-r1/capture.json" "$RUN/capture-r2/capture.json" \
  --baseline "$RUN/nominal-baseline.json" --head-calibration "$REPLAY/head.json" \
  --error-model piper/calib/templates/paper_error_model.json --output "$REPLAY/task.json"
```

## 为什么再加头相机看指尖

腕相机相对法兰的安装误差和机械臂本身的误差，在某些视角下能互相抵消。让头相机看固定开度下的指尖标签，相当于给法兰又加了一条独立观测路线。腕部看板和头部看手指应该能由同一条运动链解释。

- `plan_finger_markers.py` 读工作台、原始计划、`solve/head.json` 和腕部 `solve/calibration.json`，输出 `marker_pilot_plan.json`、`marker_plan.json` 等。先复核视野、遮挡、姿态分布和碰撞余量。
- `capture_finger_markers.py` 的 `--mode pilot` 和 `--mode full` **都会使能并移动手臂**。前者少量试拍，后者全面采集。该脚本直接调用 `enable_arm`、`move_smooth`，不要假定它与总控有相同的环境变量保护。只有合格操作员才能在复核后执行。全量记录默认在 `marker_capture/records.json`，包括 `q_act_rad`、`gripper_mm` 和检测结果。
- `solve_joint_markers.py` 在训练行上交替估计臂参数和标签相对末端的 `T_local`。通过朝向选择平面解，并跳过 IPPE RMS 大于 0.8 px 的观测。冻结 `T_local` 后写 `solve_joint/task_joint.json`、`pre_summary.json`，**还需再跑分层求解**。

注意两套标签约定：通用 `targets/default.json` 的 `finger_markers` 列出 70–73；这条 Piper 专项脚本和 `daily_check/finger_check.py` 则用 `DICT_4X4_50`、ID 1、黑边外尺寸 15 mm。不要只因数字相同就在两套字典间混用。`core/ftvis.py` 还展示了如何依次排除背面、出界、太小和被手臂或夹爪挡住的标签。

<details class="exercise"><summary>同一姿态的 A 板留在训练，B 板拿去测试，公平吗？</summary><p>它能回答在已见姿态下另一块板能否对齐，却不能据此估计新姿态的表现。两行共享关节读数、相机位姿和到位偏差。按 case_group 整组分开，才是本课要检查的问题。</p></details>
