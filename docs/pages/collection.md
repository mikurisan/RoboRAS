+++
summary = "跟随一条放瓶入篮的轨迹，从场景组装走到 HDF5。看懂 4 ms 与 60 ms 两只时钟，检查标签是否对齐。"
nav_title = "仿真采集与数据审计"
meta = "进阶 · 全量运行需外部资产和 GPU"
hero = { theme = "map" }
+++
# 一条仿真轨迹怎样变成训练数据？

上一章抽到的是参数，不是画面。要生成一条能用于模仿学习的数据，还得回答：瓶子有没有真的进篮？拍到的图片属于哪一时刻？网络该从这一帧预测哪条命令？`dr_collect/` 把这三个问题分开处理。

## 跟踪一个 case 和一个 episode

**case** 是一次具体的任务设置：物体、位置、灯光、随机种子和模型扰动。**episode** 是从开始到结束的一次执行记录。规划失败或物理检查不通过的尝试不应悄悄变成成功示范。

| 阶段 | 关键代码，相对 `dr_collect/mj_code/` | 重点检查的文件 |
| --- | --- | --- |
| 组装 | `reach_g5/compose_reach.py`、`appearance_dr.py`、`saep_dr.py` | `case/scene.usda`、`case.json`、`domain_randomization.json`、`saep_dr.json` |
| 规划与物理 | `reach_g5/level_plan.py`、`reach_dense.py`、`usd_to_mjcf.py`、`physics_reach.py`、`run_r6_mujoco.py` | `model.xml`、`case/episode/poses.npz`、`trajectory.npz`、`common_command_readback.json`、`saep_dr_readback.json` |
| 渲染回放 | `spec_render.py`、`spec_gpu_pool.py`、`render_isaac_r6_61.py` | `rgb_snapshots.npz`、`camera_calibration.json`、`raw-episode.hdf5`、`saep_dr_render_readback.json` |
| 整理与审计 | `roboras_export.py`、`collect_spec.py`、上层 `run_collect.sh` | 每个槽位的 `episode.hdf5`，数据集级清单、`contexts.npz`、`normalization.json`、`AUDIT_SUMMARY.json` |

USD 描述场景层和物体路径，MJCF 是 MuJoCo 读取的模型描述。转换需要碰撞几何而不只是好看的表面。MuJoCo 负责这里的接触与运动；Isaac Sim 6.1 根据保存的位姿做三相机运动学回放，不再用 PhysX 算一遍不同的落点。两个阶段都要**回读**实际应用的参数，而不是只记录想施加的参数。

`poses.npz` 中 `obs_times`、`obs_ticks` 是时间和物理步编号；`link_names` 对应 `link_mats` 的连杆维；`robot_q12` 是双臂关节角，`robot_slides4` 是四个手指滑动量。该接口的世界变换按**行向量**约定保存，使用前查 `dr_collect/docs/TASK_INTEGRATION_GUIDE.md` 和写入实现，避免把它当成[板坐标章节](frames.md)的列向量变换直接连乘。

## 两只时钟：一帧里有 15 步

![物理引擎每 4 毫秒更新，观察帧从 0 到 60 到 120 毫秒](../media/clock.svg)

250 Hz 即每 4 ms 一个物理步，60 ms 才形成一个观察间隔，约 16.67 Hz。不要将 60 ms 的命令差分当作 4 ms 轨迹峰值，也不要把[同动作验证](control.md)的 5 ms 内部步长搬过来。

查看运行包的 `code/export_and_audit_111data.py`。在当前标签版本里，第一段包含密集索引 0–14，第二段包含 15–29。第一个观察对应第 0 步，`action` 取本段开始时的目标，`label` 取本段**最后**的目标（第 14 步，即 56 ms），观察下一帧时已经到第 15 步。两者相差 14 个索引，不是随意把图像整体平移一帧。

```bash
python - <<'PY'
import numpy as np
ticks = np.arange(0,45,15)
print('观察步:', ticks, '标签步:', ticks+14)
print('观察毫秒:', ticks*4, '标签毫秒:', (ticks+14)*4)
PY
```

`signals/previous_action` 首行使用物理 Home 边界标记，真实上一条命令另存 `previous_action_issued`。N 个动作有 N+1 个状态边界。审计检查 `contexts` 的第 0 行匹配首个 `previous_action`，其余 N 行匹配 `label`。混用首尾索引，可能得到画面很好看但监督信号整体错位的数据。

## 没有 GPU，先检查到哪里

```bash
python -m unittest discover -s dr_collect/mj_code/tests -p 'test_*.py'
bash dr_collect/run_collect.sh --help
PKG="${RP_PKG_DIR:-$PWD/dr_collect/packages/rp121-calib1204/fast/package}"
for f in config/dr_main5_config.json scene/calibration/runtime_model.json \
         release-manifest.json scene/scene.usdc; do
  if test -f "$PKG/$f"; then echo "有 $f"; else echo "缺 $f"; fi
done
```

这个检出包含轻量配置、代码和部分辅助资产，缺 `scene/scene.usdc`。在本机用缺省包发起采集预检会报 `External OpenUSD scene assets missing`，退出码 2。**换成 `workcell.usda` 再改后缀不能补齐机器人、物体、材质、相机路径和控制器。** 仅凭场景构建和分层标定的输出，也不能推断已经有完整的发布包。

要真正采集，另备 Linux、可运行的 Isaac Sim 6.1 Python、RTX GPU、`ffmpeg`、`pxr`、MuJoCo、HDF5 和网格依赖。`RP_PKG_DIR` 要指向完整、匹配的包根目录，而非其 `scene/` 子目录。确认包内 `code/`、`config/`、场景层、瓶子与篮筐资产、控制模型和清单与同一版本一致。启动脚本会设置 `OMNI_KIT_ACCEPT_EULA` 默认值，运行前先由环境负责人确认相关许可。

### Bash 的 GROUPS 变量冲突 {#groups}

本版本 `run_collect.sh` 用 `GROUPS` 存放 `G5`，但 Bash 里同名的特殊数组表示用户所属的组。可以在子 shell 单独验证，不接触 GPU：

```bash
bash -c 'GROUPS=G5; printf "实际读回：%s\n" "$GROUPS"'
```

当前环境读回数字而不是 `G5`。脚本后面把它拆成 `GRP_ARR` 传给 `collect_spec.py`，而后者只接受 G1–G5。这是独立于缺资产的另一个问题。若复现，先请维护者将包装脚本里的普通分组变量统一改为非保留名称并复核传参。不要因为 `--help` 通过就开始大规模采集。

## 有完整环境后的最小采集设计

下面是**条件示例，未在本次 CPU 环境实跑**。先确认上一节的分组传参正确，`PY` 是 Isaac Sim 的可执行解释器绝对路径，`RP_PKG_DIR` 不是教学配置。没有额外纹理和杂物池时用 `clean_1204`。

```bash
: "${PY:?设置 Isaac Sim Python 路径}" "${RP_PKG_DIR:?设置完整包目录}"
export PY RP_PKG_DIR
"$PY" -c 'import pxr, mujoco, h5py, coacd, trimesh'
command -v ffmpeg
export OUT="$(mktemp -d /tmp/roboras-episodes.XXXXXXXX)"
bash dr_collect/run_collect.sh --out-dir "$OUT" --gpus '0' \
  --total-train 10 --eval 0 --val 0 --groups G5 --gamma 1.0 \
  --speed-profile medium --visual-dr clean_1204
```

检查启动日志 `groups=G5`、`request.json` 和每个 case 的 `calib_group`。`clean_1204` 的十个训练槽位为开灯、关灯各五个；`mixed_1204` 每十个则八个 `dr3d`、一个开灯、一个关灯。这是外观配比，不是训练/验证/测试集的配比。`--saep-dr` 控制的是另一层随机化。

多机模式的 `coordinator` 可用 `--no-local-render` 只做协调，`worker` 从同一输出根目录接任务。`spec_gpu_pool.py` 依赖跨主机一致的 POSIX 文件锁，不能把各自独立的 `/tmp` 当共享队列。先验证单机单卡、任务重放和清单，再扩到多卡。

## 检查一条 HDF5 与整个数据集

HDF5 类似能装多组数组的文件系统。下面的只读示例用于当前导出格式的训练回合。每个动作 14 维：左 6 关节、左夹爪、右 6 关节、右夹爪；关节是 rad，两个语义开度是 m。图像是编码的 JPEG 字节，不是已经展开的 RGB 数组。

```bash
"$PY" - "$OUT" <<'PY'
import h5py, sys, numpy as np
from pathlib import Path
p = next((Path(sys.argv[1])/'train').glob('*/episode.hdf5'))
with h5py.File(p) as f:
    print(f.attrs['schema'], f.attrs['label_version'], f.attrs['label_alignment'])
    y = f['signals/label'][:]
    assert y.ndim == 2 and y.shape[1] == 14 and np.isfinite(y).all()
    print('开度范围 m:', y[:,[6,13]].min(), y[:,[6,13]].max())
    print('头相机首帧字节数:', len(f['observation/head_camera/rgb'][0]))
    assert np.all(f['label_dense_index'][:] == f['action_dense_index'][:] + 14)
    np.testing.assert_allclose(y[:-1], f['signals/previous_action_issued'][1:])
PY
bash dr_collect/run_collect.sh --out-dir "$OUT" --audit-only
```

离线审计读已有目录，无须再次生成场景。看 `AUDIT_SUMMARY.json`：先看 `errors` 与 `total_episodes`、`splits`，再核对 `max_ctx_err` 不超过 `1e-7`。启用 SAEP 时物理、渲染两组回读数都应与总回合数一致。4 ms 命令审计还检查速度、加速度、加加速度峰值，上限分别不超过 3 rad/s、15 rad/s²、500 rad/s³，且受记录中的更严限制约束。这些是数据检查条件，不是实机允许速度。归一化统计只可使用指定训练段，避免验证数据泄漏。

<details class="exercise"><summary>图像齐全、HDF5 能打开，但少了一份渲染回读，可以当成通过吗？</summary><p>不能。仅凭画面无法确认腕相机相对法兰的扰动和物理阶段一致。沿清单中记录的 case 路径查 saep_dr.json、物理回读以及渲染回读，确认同一配置、种子和姿态矩阵，而不是手填一份成功记录。</p></details>
