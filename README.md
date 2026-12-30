# RoboRAS 实验手册 · 从一张照片到机器人仿真

这是 **RoboRAS 中文课程的文档站源码**，不是机器人驱动仓库。以 [RoboRAS `728facc`](https://github.com/Roboparty/RoboRAS/tree/728facc) 为基线，围绕“仿真能夹住，真机为什么抓空”组织了 18 个单元、11 个编号实验和一份结课诊断任务。

**[在线阅读](https://mikurisan.github.io/RoboRAS/) · [课程目录](docs/README.md) · [开始第一课](docs/pages/start.md) · [安装环境](docs/pages/setup.md) · [实验包](docs/media/roboras-labs.zip) · [排障与自测](docs/pages/clinic.md)**

## 做实验，不需要构建网页

在机器人源码目录安装 `requirements.txt`，详见[环境说明](docs/pages/setup.md)。在这个文档站的根目录打开 Bash，先保存手册路径，再切换到已经准备好的机器人环境：

```bash
export LESSONS="$PWD/docs"
cd /opt/repo/work/RoboRAS  # 其他机器换成自己的机器人源码路径
source "$HOME/.venvs/roboras-course/bin/activate"
bash "$LESSONS/sources/offline.sh"
```

离线脚本只使用合成数据与 CPU。输出中的日检 `FAIL` 是要解读的教学案例，不能据此判断真实设备的状态。真机运动、使用外部档案以及 GPU 全量采集不是课程的安装测试。

## 构建和检查网页版

只在文档站目录执行。需要 Node.js 24（含 npm）和 uv；文档站的虚拟环境与机器人环境分开。

```bash
npm ci
npm run build
```

直接用浏览器打开 `dist/index.html` 即可离线阅读。分享时复制整个 `dist/`，而非单独的 HTML。也可运行 `npm run preview`，访问 <http://127.0.0.1:8000/>。修改后需重新构建。

```bash
npx playwright install --only-shell chromium
npm test
```

`npm test` 检查生成结果、内部链接、模板行为及浏览器布局。它不运行机械臂源码。机器人侧的验收命令是 `PYTHONPATH=. python tests/test_opensource_smoke.py`，详见 [01](docs/pages/setup.md)。

## 维护教材

- 课程顺序见 [docs/site.toml](docs/site.toml)，各节在 [docs/pages/](docs/pages/)。修改章节后同步 [Markdown 目录](docs/README.md)。
- [docs/media/](docs/media/) 保存插图、交互脚本和下载资料；[docs/sources/](docs/sources/) 保存离线实验。通过 `../sources/文件名#L行号` 链接到可查看的原始代码。不要将真实设备身份或私有档案放入公开站点。
- 修改教具后，从本站根目录重新生成下载包，再构建。压缩包中的相对路径与 `LESSONS` 相配：

```bash
python3 - <<'PY'
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
root = Path('docs')
files = [*sorted((root/'sources').glob('*.py')), root/'sources/offline.sh',
         root/'media/dual.png', root/'media/report.md']
with ZipFile(root/'media/roboras-labs.zip', 'w', compression=ZIP_DEFLATED) as z:
    for file in files:
        z.write(file, file.relative_to(root))
PY
```

RoboRAS 原项目的代码与数据使用条件以其 [LICENSE](https://github.com/Roboparty/RoboRAS/blob/728facc/LICENSE) 为准；文档站模板许可不改变项目的非商业研究许可。原始研究见[论文](https://arxiv.org/abs/2612.12589)和[项目页](https://roboparty.github.io/RoboRAS/)。
