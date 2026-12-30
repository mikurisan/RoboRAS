+++
summary = "看懂一次真的 FAIL 报告。区分无板快检、双板全检和主动采集，判断何时可以尝试低维漂移修正。"
nav_title = "日检、漂移与恢复"
meta = "实验 10 · 冻结模型"
hero = { theme = "troubleshooting" }
+++
# 昨天的标定，今天还能用吗？

有人碰过腕部相机，也可能只是桌面上的板被挪了。若一上来就拿今天的照片重新拟合，新的参数可能吸收了故障，反而失去定位原因的线索。日检先**冻结昨天的模型和协方差，只对新观测评分**。

## 先读一份不通过的报告 {#example}

本实验复用[同一份教学任务](solve.md)里的留出行，练习读报告。它不是另一天复拍，不能据此断言设备真的发生了漂移。`daily_check.py` 是离线评分器，不访问设备。

```bash
status=0
python daily_check/daily_check.py --solve "$LAB/solve" --cov "$LAB/cov" \
  --task "$LAB/solve/task.json" --split holdout --out "$LAB/recheck" || status=$?
echo "日检退出码 $status"
head -n 18 "$LAB/recheck/report.md"
```

`0=PASS`、`1=WARN`、`2=FAIL`、`3=无法检查` 是脚本的业务约定。若出现 Python 异常或参数解析错误，先排错，不能只凭退出码判定。`report.md` 给人读，`result.json` 留结构化指标，`report_template.json` 用于记录检查。使用 `--history` 可以追加 JSONL 历史，`--today-changes` 可记录现场变化。

| 本次合成实验 | 可用姿态 | 离散度 | 去偏移后 RMS | 单臂判定 |
| --- | --- | --- | --- | --- |
| 左 | 3 | 5.37 | 1.73 px | FAIL |
| 右 | 3 | 2.17 | 0.43 px | WARN |

本次总体为 **FAIL**。先别调阈值。`LIMITS.scatter` 默认告警线 1.8、失败线 3.0；左臂明显超过失败线。每臂也只有三种留出姿态。仅从 `task.json` 已成功检测的行看不出原始漏检比例，没有真实头相机复拍，板与头相机的相对变化也无法验证。结合[拆半检查](uncertainty.md#split)，应把这份结果限于学习，不拿去部署。

## 从像素误差分辨整体偏移和散布

对每个姿态，程序估计腕相机需要挪多少才能重新解释角点，得到六维 $\xi_i$。可以把它理解为共同安装偏移 $d$ 加上每次不同的误差。模型会传播参数协方差、姿态偏差、图像噪声，并考虑单轮复拍相对于双轮均值的到位不重复性。

| 报告现象 | 有依据的下一步 |
| --- | --- |
| 去掉共同偏移后 RMS 明显下降、离散度接近 1 | 先查相机安装、支架和配置身份，再结合偏移幅值和显著性判断 |
| 去偏移后仍随姿态显著变化 | 查基座、关节零偏、回差、姿态覆盖和协方差是否过小 |
| 两块板相对头相机一起变化 | 可能板动了，也可能头相机动了；对比板固定、头相机固定两种口径和腕部证据 |
| 指尖看似正常，腕部看板失败 | 头相机到指尖路径不经过腕相机，不能以指尖结果替腕相机背书 |
| 单臂资料缺失或检测失败太多 | 先确认左右身份、可见性和数据量。缺数据不代表精度为零误差 |

这些是排查方向，不是自动故障定位。查看 `daily_check/daily_check.py` 的 `LIMITS` 能找到其他默认门槛，`--limits` 可以覆盖，但更改必须事先有独立依据。

## Mode A、Mode B 与被动采集

| | Mode A：无板快检 | Mode B：放板全检 |
| --- | --- | --- |
| 视线 | 头相机看指尖 ArUco | 腕相机看 A/B 两板，可同时看指尖 |
| 每臂有效姿态 | 至少 2，建议不少于 3 | 至少 3，建议不少于 6 |
| 能回答什么 | 头相机到手指的端到端偏差 | 额外验证腕相机相对标定板的几何 |
| 不能回答什么 | 不能单独证明腕相机没动 | 不验证运动响应、抓取力和任务成功率 |

已有 `capture.json` 的复拍目录可用 `--capture` 替代 `--task`，保留更多原始记录。现场入口 `daily_check/piper_deploy/run.sh` 调 `manual_shoot.py` 和 `shoot_session.py`，被动读关节和相机，按可用观测选择模式。它不发运动命令；现场摆姿态仍需遵循实验室规程。不同于它，`capture_boardless_refine.py` **会主动运动**。

现场准备时确认 `ROBORAS_SOLVE_DIR`、`ROBORAS_COV_DIR`、`ROBORAS_CONFIG` 指向真实冻结档案；用 `--adapters` 明确指定已经核实的左右 USB-CAN 序列号映射。`piper_deploy/arm_adapters.json` 是占位样本，不能直接用。`manual_shoot.py` 默认从自身目录找映射，不能只把文件放在别的目录就假定它会加载。若相机画面变化与对应臂反馈不符，停止并复核绑定。

## 漂移修正的适用边界

只有腕相机安装仍可信、证据指向桌夹平移或扭转、J1 漂移等低维变化时，才考虑 `daily_check/refine_boardless.py`。先停用异常配置并保留原件。A 模型只有 J1 修正，B 模型是平面 x、y 和偏航（SE(2)），C 模型是带先验约束的六自由度 SE(3)。`auto` 会比较双臂三维和二维误差并惩罚更复杂的模型，不保证一定优于原标定。

有真实档案和两套不重合的 `records.json` 才运行下面的**离线**步骤。仅有本课合成任务不够。`COMPACT` 是与现场模型匹配的紧凑标定文件，不是场景的 `calibration.json`。

```bash
: "${RUN:?冻结档案根目录}" "${COMPACT:?紧凑标定 JSON}"
: "${TRAIN_REC:?训练记录}" "${EVAL_REC:?独立评估记录}"
DEST=$(mktemp -d)
python daily_check/refine_boardless.py --solve "$RUN/solve_joint" --cov "$RUN/cov" \
  --calib-compact "$COMPACT" --train-records "$TRAIN_REC" \
  --holdout-records "$EVAL_REC" --model auto --out-dir "$DEST"
```

必须用新目录：脚本会替换输出位置上同名的 `solve_refined/` 和 `cov_refined/`。另有 `calib_refined_compact.json`。它会同步基座参数中心并核对 FK 一致性，不代表重新估计了全部协方差。没有独立评估数据时不能宣称通过留出验证；用于选模型的那批数据也不再是最终盲测。再取未用过的姿态复核，必要时恢复双板全检或重新标定。不要自动覆盖正在使用的机器人包。
