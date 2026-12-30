+++
summary = "在同一份合成数据上比较两种拟合方法。再换到轮式臂、人形机器人和新任务，分清可以复用的算法与必须重新准备的数据。"
nav_title = "平台、基准与迁移"
meta = "实验 11 · 对照与扩展"
hero = { theme = "fullbody" }
+++
# 换一台机器人，还能照搬哪些步骤？

先不换机器人，只换一把“评分尺”。前面我们用像素衡量相机看板准不准。假如能知道每次曝光时法兰的真实位置，像素第一名会不会也是毫米第一名？这正是做合成基准的理由：可以保留现实中难以精确测量的真值。

## Piper：用已知真值对比两种估计器 {#bench}

先完成[分层求解](solve.md)。`piper/simbench/gen_piper.py` 从输入档案提取姿态、划分和可见角点，在拟合值附近制造新参数，加入板翘曲、非线性关节形变、每次曝光的共同扰动和角点噪声。每个训练角点还有 2% 概率被加入大噪声。`truth.json` 保存生成时的参数和 `T_world_link6`，评分器能用它检查法兰位置。

**生成器会改写 `task.json`！** 它只在首次运行时保存 `task.json.real`，下次还会读这个备份。下面用全新副本，避免污染原始档案或意外沿用上次数据。括号让环境变量只在这段命令中生效。

```bash
(
  set -e
  bench=$(mktemp -d)
  export ROBORAS_DATA_DIR="$bench/input" ROBORAS_PIPER_OUT_DIR="$bench/output"
  mkdir "$ROBORAS_DATA_DIR" "$ROBORAS_PIPER_OUT_DIR"
  cp "$LAB/solve/"{task,calibration}.json "$ROBORAS_DATA_DIR/"
  echo "对照实验目录：$bench"
  python piper/simbench/gen_piper.py
  python piper/simbench/piper_sim_methods.py left ours
  python piper/simbench/piper_sim_methods.py left conv
)
```

本次替换 84 行。`ours` 使用统一拟合，`conv` 固定了反向间隙、轮次和板修正等块。两种方法看同一组数据，输出写到 `output/`，文件名带进程号。这里用的是教具产生的姿态，**不是论文采集集**。

| 方法 | 训练角点 `train_px` | 留出角点 `hold_px` | 留出法兰 `flange_mm` |
| --- | ---: | ---: | ---: |
| `ours` | 3.99 px | 8.53 px | 18.45 mm |
| `conv` | 9.44 px | 11.52 px | 17.50 mm |

看最后两列，**排名翻转了**。镜头安装朝一侧偏，法兰朝相反方向偏，角点仍可能靠近正确位置。这里只知道两个指标不同意，不能仅凭这张表确定是哪一块参数补偿了哪一块。`score()` 的像素指标先在每行角点内平均平方距离，再平均各行并开方；毫米指标直接比较世界系下第六连杆的位置。只比较一次左臂、少数姿态，也不能推断哪种算法普遍优越。

若要问“增加头相机看指尖是否有帮助”，查 `piper/simbench/piper_ft_data.py`，它按侧别生成 `out_ft2/data_<side>…json`，可通过 `ROBORAS_PIPER_HEAD_JSON` 指定头相机。固定 `FT_SEED` 和观测集合后，比较 `piper_ft_fit.py left a ours`（只拟合腕部）与 `left c ours`（加头部看板和指尖，同时估计头相机与标签安装）。先核对可见标签数，不能把无有效样本当成零误差。

## 同样写着 mm，折叠误差又是什么？

回到**原始教学档案**，不要使用上一步被改写的任务。以下独立分析重新拟合统一模型，用留出姿态的相机变化做查询，不读取刚才的 `truth.json`。

```bash
(
  set -e
  out=$(mktemp -d)
  export ROBORAS_DATA_DIR="$LAB/solve" ROBORAS_PIPER_OUT_DIR="$out"
  python piper/s2r_fold_piper.py left
  cat "$out/s2r_fold_piper_left.json"
)
```

这次 `p_full=67`，去除板和会话辅助量后 `p_after_nu=49`，可调维度 `q_sim=16`。只有 `n_queries=3` 个查询。直接截取参数的 `trunc_pos_mm` 约 17.83，采用 [SAEP](saep.md) 后 `fold_pos_mm` 约 0.68。后者衡量的是**线性近似中简化模型与完整模型的差**。即便二者完全一致，完整模型也可能和真实法兰相差很远。JSON 的 `data` 是脚本内写死的历史标签，记录实验时应填自己的输入来源和版本。

## RPW1：有导出数据才做拟合

轮式平台有左、右腕相机 `video4`、`video5` 和头相机 `d455`。前两者用鱼眼投影，不能拿普通相机的畸变公式替代。`rpw1/model_p.py` 为不同相机链建立块，`cbase` 在该链第一个关节之前修正链基座。论文配置是 213 参数，不表示机器人有 213 个关节。

`rpw1/rpwdata.py` **在导入时就读数据**。先向实验提供者取得完整导出，再对照以下目录，而不是看到 `FileNotFoundError` 就重新安装 NumPy。

```text
$ROBORAS_RPW1_DATA_DIR/
  static/robot/calibrated.urdf       连杆与关节树
  static/robot/calibrated.urdf.base.json
  static/boards.json                 板的几何
  results/v1_package/parameters.json  已有改正量，供恢复名义几何
  results/fit_inputs/nominal.json     名义相机参数
  poses/poses.jsonl                  每行一个姿态
  detections/board_corners_static.json
$ROBORAS_RPW1_OUT_DIR/
  dirs_all.json                      ModelP.setup 还要读各姿态的接近方向
```

以下是外部档案齐全后的入口，未用本课数据运行。显式设置两个变量，输出目录使用实验副本，不与原件混写。`ours_p` 用带先验的加权拟合，按相机和板重新估计残差尺度。`conv_p` 省去反向间隙和轮次安装项；`twostep_p` 还要先有 `tools/out_axyb_py.json` 的相机解。

```bash
: "${ROBORAS_RPW1_DATA_DIR:?需完整 RPW1 导出}" "${ROBORAS_RPW1_OUT_DIR:?需配套辅助数据副本}"
export ROBORAS_RPW1_DATA_DIR ROBORAS_RPW1_OUT_DIR
(
  set -e
  test -s "$ROBORAS_RPW1_OUT_DIR/dirs_all.json"
  python rpw1/fit_p.py ours_p
  python rpw1/cov_rpw.py "$ROBORAS_RPW1_OUT_DIR/fit_ours_p.json"
)
```

读取 `cov_ours_p.json` 的验证摘要和 `cov_ours_p.npz` 的矩阵。若要继续运行 `rpw1/s2r_fold/s2r_fold_rpw_nu_cb.py`，还需 `s2r/G_val.npy` 的验证雅可比。它把各轮平均修正并入对应相机安装，边缘化板和轮次偏差，保留 `cbase`、`zero`、`mount`。不要把这份结果直接塞给 Piper 的 16 维采样器。

## RP1：先核对模型版本，再谈维数

人形平台的 `rp1/exp_rp1_static_v2.py` 依赖 `ROBORAS_RP1_EXP_DIR` 和 `ROBORAS_RP1_URDF` 指向的实验资源、实际关节树，在此基础上生成静态合成数据。`rp1/rp1_ft2.py` 做指尖可见性过滤与联合拟合，这里标签边长为 **26 mm**，不是 Piper 专项流程的 15 mm。`all` 与 `nat` 用于比较包含补充姿态与仅自然姿态时的差别。

`rp1/s2r_fold_rp1_v3.py` 则要求另一个版本的 `$ROBORAS_RP1_OUT_DIR/s2r_artifact_rp1.npz`。检查 `G_fl`、`V_god`、`x_hat`，并确认 `idx_act` 依次为 0 到 139、`zero_sl` 为 `[24,40]`。脚本去掉 B 板 6 维、`e4` 6 维和两侧标签安装 12 维，从 140 降到 116，再折到基座 6 加零偏 16，共 22 维。**文件同名不保证 v2 能接 v3**。没有对应档案时停在接口核对，不能补零跳过断言。

## 接新机器人、换任务和改外观是三件事

1. **换机器人**：`ras/robots/registry.py` 注册了默认的 `piper` 和没有随附驱动的 `rpw`；RP1 是独立研究脚本。先用 `RobotSpec` 和 URDF 验证关节次序、单位、轴向及零位 FK，再为 `model_families.py` 的 `ModelFamily` 准备求解和几何接口。`protocol.py` 的 `RobotDriver` 把读状态与运动分开；能读 YAML 不等于有可安全运行的驱动。
2. **同一机器人换任务**：例如从伸手到达改成搬盒子。修改 `dr_collect/mj_code/reach_g5/compose_reach.py` 的物体与初始布局，扩展 `usd_to_mjcf.py` 的碰撞对象，在 `level_plan.py`、`reach_dense.py`、`physics_reach.py` 换轨迹和成功判据，再在 `spec_physics.py` 绑定。若目标是搬运，光碰到盒子还不算完成。保留调度、回读、渲染、导出契约，对照 `dr_collect/docs/TASK_INTEGRATION_GUIDE.md` 和[回合审计](collection.md)。
3. **只改图像外观**：`optional/robotdlss/` 是可选适配器，不带第三方模型或权重。`record_scene_refs.py` 被动拍参考照，`export_isaac_clip.py` 导出 RGB、深度与实例编号，`build_scene_refs.py` 整理参考图和掩码。外部 [RobotDLSS](https://github.com/allenai/RobotDLSS) 检查并渲染后，`compose_comparison.py` 先匹配宽高比，再用相位相关检查画面平移。纹理更像实物，不能修正时间延迟或错误的碰撞体。

<details class="exercise"><summary>自测：适配第四种机器人时，为什么不能直接选前 16 列协方差？</summary><p>列名、单位、局部坐标系和可调参数都可能变了。先列出仿真器真正能调的量，再选择工作区和任务输出，建立完整与有效雅可比，检查投影与独立留出。16 只是这套 Piper 接口的维数。</p></details>
