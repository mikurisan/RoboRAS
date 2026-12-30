#!/usr/bin/env bash
# 只接触离线文件。用已安装 requirements.txt 的 Python，在 RoboRAS 根目录运行。
set -euo pipefail
lessons=$(cd "$(dirname "$0")/.." && pwd)
test -f ras/__main__.py || { echo '请先进入 RoboRAS 源码根目录' >&2; exit 1; }
export PYTHONPATH="$PWD" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
lab=$(mktemp -d "${TMPDIR:-/tmp}/roboras-course.XXXXXXXX")
echo "实验目录：$lab"
python scene/examples/smoke_test.py --out "$lab"
python "$lessons/sources/scale_lab.py" "$lab/workcell"
python -m ras robot workcell-survey --images "$lessons/media/dual.png" \
  --cameras piper/calib/templates/cameras.template.json \
  --base-guess piper/calib/templates/base_guess.template.json --out "$lab/workcell.json"
python piper/calib/build_nominal_baseline.py --workcell "$lab/workcell.json" \
  --out "$lab/nominal-baseline.json"
python "$lessons/sources/wrist_lab.py" "$lab"
python piper/calib/fast_layered_solve.py --input "$lab/solve/task.json" \
  --output "$lab/solve/calibration.json" --preset top4 --workers 2
python "$lessons/sources/step_lab.py" "$lab"
python -m ras robot calibrate --input "$lab/step.json" --output "$lab/driver.json"
python daily_check/calib_cov.py cov --solve "$lab/solve" --out "$lab/cov"
python daily_check/calib_cov.py check --solve "$lab/solve" --out "$lab/cov" --seeds 101 --splits 2
python "$lessons/sources/fold_lab.py"
python piper/export_saep_dr_config.py --cov-dir "$lab/cov" --solve-dir "$lab/solve" \
  --n-cfg 12 --out "$lab/dr_main5_config.json"
python "$lessons/sources/sample_lab.py" "$lab/dr_main5_config.json"
# 特意保留非通过的判定。2 表示教具的拟合不够可靠，3 才表示无法检查。
status=0
python daily_check/daily_check.py --solve "$lab/solve" --cov "$lab/cov" \
  --task "$lab/solve/task.json" --out "$lab/recheck" || status=$?
if ((status > 2)) || [[ ! -s "$lab/recheck/result.json" ]]; then
  echo '未能完成检查，请看上方错误。' >&2
  exit 3
fi
python - "$lab" "$status" <<'PY'
import json, sys
from pathlib import Path
root = Path(sys.argv[1])
verdict = json.loads((root/'recheck/result.json').read_text())['verdict']
assert verdict == ['PASS', 'WARN', 'FAIL'][int(sys.argv[2])]
print('实验结束，合成数据日检：', verdict, '（不代表设备验收）')
print('报告：', root/'recheck/report.md')
PY
