#!/usr/bin/env bash
# 六面新墙的整墙执行（空切、全部默认配置），每面 2 次，逐个串行。
# 用法：source install/setup.bash && bash run_walls.sh [第几轮: 1 | 2]
# 打滑种子事先定为 31–42，与此前所有运行用过的种子不同；先跑完一轮再跑第二轮。
# 结果在 runs/<墙面>_s<种子>/；已有 summary.yaml 的运行跳过。
set -u
cd "$(dirname "$0")"
WALLS=(left strafe bearing dense outside negotiated)
for r in ${1:-1 2}; do
  for i in "${!WALLS[@]}"; do
    w="${WALLS[$i]}"; seed=$((30 + 6 * (r - 1) + i + 1)); out="runs/${w}_s${seed}"
    if [ -f "$out/summary.yaml" ]; then echo "skip $out"; continue; fi
    python3 ../plan_validation/run_validation.py "plans/${w}.yaml" "$out" --seed "$seed"
    for f in tool_trace ekf_trace; do
      [ -f "$out/$f.csv" ] && gzip -f "$out/$f.csv"
    done
  done
done
