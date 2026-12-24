#!/usr/bin/env bash
# 六面新墙的整墙执行（空切、全部默认配置），每面 2 次，逐个串行。
# 用法：source install/setup.bash && bash run_walls.sh [1 | 2 | covered | high | height]
#   1、2：第几轮，不写则依次跑两轮。打滑种子事先定为 31–42，其中 31–40 此前没有用过；
#   covered：标记铺满作业范围（tags_covered.yaml，六个标记），其余与第一轮相同，种子也相同；
#   high：同 covered，但全部标记由离地 0.70 m 改贴到 0.95 m（机械臂可达高度以上），观测位姿的滑台
#     同样抬高 0.25 m（alignment.observe_joint1 = 0.10）；另在原来的示例墙上用默认的三个标记跑种子 41、42，
#     规划与种子同 execution_issues/runs/clock100_wall_s41、_s42（那两次在 4 核机器上，程序旧几版，没有切割监督），
#     结果在 runs_example_high/；
#   height：标记高度的对照，strafe 墙在两种高度下各跑种子 51–56，每对用同一程序、先后交替，结果在 runs_height/。
# 其余结果在 runs/、runs_covered/、runs_high/ 的 <墙面>_s<种子>/；已有 summary.yaml 的运行（包括没有走完的）跳过。
set -u
cd "$(dirname "$0")"
WALLS=(left strafe bearing dense outside negotiated)
WORLD="$PWD/room_high_tags.world"           # high、height 用：标记抬高的世界文件，跑完删除

high_world() {
  trap 'rm -f "$WORLD"' EXIT
  sed 's/ -3.925 0.70 1.5708 / -3.925 0.95 1.5708 /' \
    ../../../src/scr_description/worlds/room.world > "$WORLD"
}

params() {  # params <输出文件> <标记地图，空 = 默认> <观测位姿的滑台高度，空 = 默认>
  python3 - "$@" <<'EOF_PY'
import os
import sys
import yaml
with open('../../../src/scr_arm_controller/config/fine_alignment.yaml', encoding='utf-8') as f:
    p = yaml.safe_load(f)
a = p['/**']['ros__parameters']['alignment']
if sys.argv[2]:
    a['tag_map'] = os.path.abspath(sys.argv[2])
if sys.argv[3]:
    a['observe_joint1'] = float(sys.argv[3])
with open(sys.argv[1], 'w', encoding='utf-8') as f:
    yaml.safe_dump(p, f, allow_unicode=True, sort_keys=False)
EOF_PY
}

run() {     # run <规划文件> <结果目录> <种子> [启动参数 ...]
  local plan=$1 out=$2 seed=$3 extra=() a
  shift 3
  for a in "$@"; do extra+=(--launch-arg "$a"); done
  python3 ../plan_validation/run_validation.py "$plan" "$out" --seed "$seed" "${extra[@]}"
  for a in tool_trace ekf_trace; do
    [ -f "$out/$a.csv" ] && gzip -f "$out/$a.csv"
  done
}

if [ "${1:-}" = height ]; then
  high_world
  for pair in 51:low:high 52:high:low 53:low:high 54:high:low 55:low:high 56:high:low; do
    IFS=: read -r seed a b <<< "$pair"
    for h in "$a" "$b"; do
      out="runs_height/strafe_${h}_s${seed}"
      if [ -f "$out/summary.yaml" ]; then echo "skip $out"; continue; fi
      mkdir -p "$out"
      map=tags_covered.yaml; lift=; world=()
      [ "$h" = high ] && { map=tags_high.yaml; lift=0.10; world=("world:=$WORLD"); }
      params "$out/alignment_params.yaml" "$map" "$lift"
      run plans/strafe.yaml "$out" "$seed" \
        "alignment_params:=$PWD/$out/alignment_params.yaml" "${world[@]}"
    done
  done
  exit
fi

for r in ${1:-1 2}; do
  root=runs; round=$r; map=; lift=; world=()
  case "$r" in covered | high) root=runs_$r; round=1; map=tags_$r.yaml ;; esac
  if [ "$r" = high ]; then
    lift=0.10; world=("world:=$WORLD")
    high_world
  fi
  first=$((30 + 6 * (round - 1)))
  for i in "${!WALLS[@]}"; do
    w="${WALLS[$i]}"; seed=$((first + i + 1)); out="$root/${w}_s${seed}"; extra=()
    if [ -f "$out/summary.yaml" ]; then echo "skip $out"; continue; fi
    if [ -n "$map" ]; then
      mkdir -p "$out"
      params "$out/alignment_params.yaml" "$map" "$lift"
      extra=("alignment_params:=$PWD/$out/alignment_params.yaml")
    fi
    run "plans/${w}.yaml" "$out" "$seed" "${extra[@]}" "${world[@]}"
  done
  if [ "$r" = high ]; then
    for seed in 41 42; do
      out="runs_example_high/example_s${seed}"
      if [ -f "$out/summary.yaml" ]; then echo "skip $out"; continue; fi
      mkdir -p "$out"
      params "$out/alignment_params.yaml" "" "$lift"
      run ../plan_validation/plans/plan_joint.yaml "$out" "$seed" \
        "alignment_params:=$PWD/$out/alignment_params.yaml" "${world[@]}"
    done
  fi
done
