#!/usr/bin/env bash
# 六面新墙的整墙执行（空切、全部默认配置），每面 2 次，逐个串行。
# 用法：source install/setup.bash && bash run_walls.sh [1 | 2 | covered]
#   1、2：第几轮，不写则依次跑两轮。打滑种子事先定为 31–42，其中 31–40 此前没有用过；
#   covered：标记铺满作业范围（tags_covered.yaml，六个标记），其余与第一轮相同，种子也相同。
# 结果在 runs/<墙面>_s<种子>/、runs_covered/<墙面>_s<种子>/；已有 summary.yaml 的运行跳过。
set -u
cd "$(dirname "$0")"
WALLS=(left strafe bearing dense outside negotiated)
for r in ${1:-1 2}; do
  root=runs; first=$((30 + 6 * (${r/covered/1} - 1)))
  [ "$r" = covered ] && root=runs_covered
  for i in "${!WALLS[@]}"; do
    w="${WALLS[$i]}"; seed=$((first + i + 1)); out="$root/${w}_s${seed}"; extra=()
    if [ -f "$out/summary.yaml" ]; then echo "skip $out"; continue; fi
    if [ "$r" = covered ]; then
      mkdir -p "$out"
      python3 - "$out/alignment_params.yaml" <<'EOF_PY'
import os
import sys
import yaml
with open('../../../src/scr_arm_controller/config/fine_alignment.yaml', encoding='utf-8') as f:
    p = yaml.safe_load(f)
p['/**']['ros__parameters']['alignment']['tag_map'] = os.path.abspath('tags_covered.yaml')
with open(sys.argv[1], 'w', encoding='utf-8') as f:
    yaml.safe_dump(p, f, allow_unicode=True, sort_keys=False)
EOF_PY
      extra=(--launch-arg "alignment_params:=$PWD/$out/alignment_params.yaml")
    fi
    python3 ../plan_validation/run_validation.py "plans/${w}.yaml" "$out" --seed "$seed" "${extra[@]}"
    for f in tool_trace ekf_trace; do
      [ -f "$out/$f.csv" ] && gzip -f "$out/$f.csv"
    done
  done
done
