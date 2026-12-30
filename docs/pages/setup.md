+++
summary = "在 Linux 上隔离安装核心依赖，确认解释器、OpenCV 和测试入口。先不装相机 SDK、Isaac Sim 或显卡工具。"
nav_title = "安装与无硬件自检"
meta = "动手 · CPU"
hero = { theme = "environment" }
+++
# 让第一条命令跑起来

以下命令用 Bash。`python` 指激活虚拟环境后的解释器。代码块中 `#` 后面是注释；行尾 `\` 表示命令在下一行继续。不要把后文的示例设备编号、路径或合成数据用到真机上。

第一次用终端，可以把它当作一台按行执行的实验记录仪：一次复制一整个命令框，按回车，等提示符回来再做下一步。`pwd` 显示当前位置，`ls` 列出文件，`cd` 切换目录。`export LAB=...` 给路径取一个名字，`"$LAB"` 表示取出这个名字对应的值。`python - <<'PY'` 到单独一行 `PY` 是一整段 Python 程序，最后一行也要复制。出错时先读终端末尾的错误消息，不要把后面的框全跑一遍。

## 两个目录，一套实验变量

`RoboRAS` 源码根目录能看到 `ras/`、`piper/`、`scene/` 和 `requirements.txt`。手册目录里有 `media/dual.png` 和 `sources/wrist_lab.py`。

若你的源码在别处，把 `cd` 后的路径换成自己的。如果还没有源码，先用 `git clone https://github.com/Roboparty/RoboRAS.git` 获取项目；要对照本课版本，在新克隆目录用 `git checkout --detach 728facc`。该命令只适合有此提交的新副本。下文的所有命令都在机器人源码根目录执行。

本机可以直接这样开始：

```bash
cd /opt/repo/work/RoboRAS
export LESSONS="$PWD/docs"
# 若手册和源码是两个独立检出目录，改指文档站内的 docs：
# export LESSONS=/opt/repo/studio/RoboRAS/docs
test -f ras/__main__.py && test -f "$LESSONS/media/dual.png" && echo '目录正确'
python3 --version
git rev-parse --short HEAD
```

只有网页的同学可以[下载配套实验包](../media/roboras-labs.zip)，解压到仓库外的空目录，把 `LESSONS` 设为解压后能同时看见 `sources/` 和 `media/` 的目录。实验包包含六个脚本、双板原图和报告模板；**不包含 RoboRAS 项目本身**。如果第一段没有打印“目录正确”，先检查路径，不要继续复制后面的命令。

## 创建一个干净的 Python 环境

本版本声明 Linux、Python **3.10 或更高**。下面把虚拟环境建在源码树外：项目自检会递归扫描 `.py` 文件，放在仓库内可能把第三方库也当成项目代码。缺 `venv` 时先为系统 Python 安装对应的 venv 组件。

```bash
python3 -m venv "$HOME/.venvs/roboras-course"
source "$HOME/.venvs/roboras-course/bin/activate"
python -m pip install -r requirements.txt
export PYTHONPATH="$PWD"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python - <<'PY'
import sys, cv2, numpy, scipy, yaml, jsonschema, ras
print(sys.executable, ras.__file__)
print('OpenCV:', cv2.__version__, 'NumPy:', numpy.__version__)
assert hasattr(cv2, 'aruco'), '当前 cv2 缺少 aruco 接口'
PY
python -m ras robot --help
```

`numpy` 处理向量和矩阵；`scipy` 做旋转、优化和统计；`opencv-python`（导入名 `cv2`）处理图像和角点；`pyyaml` 读机器人规格；`jsonschema` 校验清单。限制数值库线程数是为了避免与多进程求解争抢 CPU，不会打开任何设备。

另一个可选安装方式是在源码根目录执行 `python -m pip install -e .`。`-e` 表示从当前源码加载安装包。它不会替你创建实验数据，也不会把所有平台脚本变成命令行工具。仍然从源码根目录运行示例。

## 读懂一条命令和一份输入

以 `python -m ras robot calibrate --help` 为例。`-m ras` 表示运行 `ras/__main__.py`，`robot` 是命令组，`calibrate` 是动作，`--help` 只显示用法。真正求解时，`--input` 后面跟输入文件，`--output` 后面跟新文件名。相比之下，`python scene/examples/smoke_test.py` 是直接运行一个文件。两种写法都要从源码根目录出发。

本课常见的 JSON 是文本记录。花括号里是“名称 : 值”，方括号里是按顺序排列的列表。例如 `{"mode":"gripper", "command_m":[0.0,0.02]}` 是一小段示意，尚缺测量值，不能直接求解。在 Python 里若把它读成 `d`，则 `d['command_m'][1]` 得到第二个值 0.02，换算成 20 mm。**索引从 0 开始。** 以后看到 `arms.left`，意思是先找 `arms`，再找里面的 `left`。

`mode` 决定要解哪类问题。看 `ras/align/robot/solve/__init__.py` 的 `solve_task` 可以找到每种输入读哪些键。文件内已有 `mode` 时，命令行若另给 `--mode`，两处必须一致。`schema` 则像表格的版号，描述数据格式；不要因为两个文件都以 `.json` 结尾就随意替换。

## 先做最小检查，再跑全套

```bash
python scene/examples/smoke_test.py
PYTHONPATH=. python tests/test_opensource_smoke.py
```

第一条不带 `--out`，输出摘要后临时文件会被清理。第二条还会运行子进程做合成双板、分层求解、协方差导出、短轨迹回放和采集模块测试。运行期间可能较久没有输出。正常结束时看最后的 JSON 和进程退出码，不要求每台机器的浮点末位一致。

| 输出 | 这次本地运行的读数 | 它说明什么 |
| --- | --- | --- |
| `scene_smoke.rms_px` | `0.391` | 合成图的角点拟合达到脚本要求 |
| `saep_projection.cov_shape` | `[6, 6]` | 测试用 20 维参数被投到 6 维；不是 Piper 的最终维数 |
| `end_to_end_bridges.solve_to_cov_dr_groups` | `G1` 至 `G5` | 小型合成任务可以接到导出器 |
| `dr_collect_backbone.status` | `OK`，本次 29 项 | 采集接口单测通过，不代表完成了 GPU 渲染 |

注意 `cli_help_checked` 只说明若干命令能显示帮助。特别是[当前自动规划的接口不一致](motion.md#blocker)，不会被 `--help` 发现。

## 建立这门课的工作目录 {#lab}

```bash
export LAB="$(mktemp -d /tmp/roboras-lab.XXXXXXXX)"
printf '请记下实验目录：%s\n' "$LAB"
```

`$LAB` 保存中间文件，`$LESSONS` 指向教材。跟着章节走时，在**同一个终端**里只建一次 `$LAB`。另开终端后重新进入源码根目录、激活环境、设置 `PYTHONPATH` 和 `LESSONS`，再把 `LAB` 指回记下的路径，不要再次运行 `mktemp`。`/tmp` 可能被清理，需长期保存就把实验目录复制到自己的数据盘。

想先看完整实验，可运行下面的[离线脚本](../sources/offline.sh#L1)。它另建一个目录，不写入现有 `$LAB`，不调用规划、驱动和渲染。**它保留日检判断，即使结果是 FAIL**。先看输出最后两行，再读[日检案例](daily.md#example)。逐章运行时不要在这个已完成的目录上重复生成文件。

```bash
bash "$LESSONS/sources/offline.sh"
```

## 哪一步才需要额外安装

| 想做什么 | 在哪个环境准备 | 还缺什么 |
| --- | --- | --- |
| 写二进制 USD 或绘制诊断图 | 课程环境可选 `python -m pip install -e '.[usd,viz]'` | `usd-core` 提供 `pxr`；`matplotlib` 用于画图。无 `pxr` 仍有 ASCII 路径 |
| 连接 Piper 和 RealSense | 仅在获准的工控机使用 `python -m pip install -e '.[hardware,viz]'` | `pyrealsense2`、`python-can`、`piper_sdk` 之外还要设备权限、SocketCAN、实际序列号和现场安全措施 |
| 全量采集 | 单独准备项目指定的 Isaac Sim 6.1 Python；在匹配环境安装 `.[collect]` | `mujoco`、`trimesh`、`coacd`、`h5py` 不包含 Isaac Sim 本体、RTX GPU、驱动、`ffmpeg` 或场景资产 |
| RPW1 / RP1 复现 | 随对应实验数据配置专属路径 | [平台与数据清单](platforms.md)，不是再装一个 pip 包 |

版本下限见 `pyproject.toml`。这次离线核对使用 CPython 3.12、NumPy 2.6.0、SciPy 1.18.1、OpenCV 5.1.0.95；这是一次运行记录，不是强制锁定。记录自己的解释器、`python -m pip freeze` 和 Git 提交，出问题时先比对环境。

<details class="exercise"><summary>为什么 pip 显示正确，运行仍然提示 No module named cv2？</summary><p>先比较 <code>python -m pip --version</code> 和 <code>python -c 'import sys;print(sys.executable)'</code> 的目录。用同一个解释器安装依赖并运行脚本。若能导入但没有 aruco，检查是否多个 OpenCV 发行包共用了 cv2；优先在新环境用仓库依赖复试。</p></details>
