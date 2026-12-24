#!/usr/bin/env bash
# 带切割力的整墙切割试验的批量运行（逐个串行）。
# 用法：source install/setup.bash && bash run_matrix.sh <规划: joint|rule> <种子> <配置名> [<配置名> ...]
#   BAG=1 时同时录制 rosbag2 到 ~/scr_bags/cutting_force/<运行名>（仓库之外）
# 运行名为 <配置名>_<规划>_s<种子>，结果在 runs/<运行名>/；已有 summary.yaml 的运行（包括没有走完的）跳过。
set -u
cd "$(dirname "$0")"
declare -A PLAN=(
  [joint]=../plan_validation/plans/plan_joint.yaml
  [rule]=../plan_validation/plans/plan_rule.yaml
)
# 配置名 → run_station_test.py 的参数。烧结砖；进给 5.5 mm/s 是摩擦约束给出的上限
# （μ = 0.3，安全系数 1.5），8.8 mm/s 是安全系数 1.0 的上限；下刀 2.5 mm/s（主轴功率的 67 %）
F55="--feed 0.0055 --plunge 0.0025"
F88="--feed 0.0088 --plunge 0.0025"
declare -A SETS=(
  [dry_f5.5]="--no-force --hold p $F55"
  [p_f5.5]="--hold p $F55"
  [pid_f5.5]="--hold pid $F55"
  [dob_f5.5]="--hold dob $F55"
  [dobff_f5.5]="--hold dob --ff 0.7 $F55"
  [dob_f8.8]="--hold dob $F88"
  [dobff_f8.8]="--hold dob --ff 0.7 $F88"
  [dob_f5.5_step]="--hold dob $F55 --ramp 0 --no-split"
  [dobff_f5.5_step]="--hold dob --ff 0.7 $F55 --ramp 0 --no-split"
  [dob_f5.5_tool]="--hold dob $F55 --apply-to tool"
  [dobff_f5.5_tool]="--hold dob --ff 0.7 $F55 --apply-to tool"
  [dobff_limit]="--hold dob --ff 0.7 --force-limit"
  # 驱动力与偏航力矩共用摩擦上限 μ·M·g（第 13 节）；blind 为定点保持不知道这一上限
  [mu0.6]="--hold dob --ff 0.7 $F55 --friction-mu 0.6"
  [mu0.3]="--hold dob --ff 0.7 $F55 --friction-mu 0.3"
  [mu0.3_blind]="--hold dob --ff 0.7 $F55 --friction-mu 0.3 --hold-mu 0"
  [mu0.3_assume0.2]="--hold dob --ff 0.7 $F55 --friction-mu 0.3 --hold-mu 0.2"
  [mu0.3_assume0.4]="--hold dob --ff 0.7 $F55 --friction-mu 0.3 --hold-mu 0.4"
  [mu0.3_f8.8]="--hold dob --ff 0.7 $F88 --friction-mu 0.3"
  # 切削力规则改正之后（转向不变、碰到材料才有力，第 12.6、12.7 节）的运行：μ = 0.3，底盘离开保持点时
  # 中止切割（第 13 节）。以上各项用原来的规则、不作这项监督；它们运行时的前馈在下刀时不分方向，
  # 现在的程序不能完全复现
  [p_contact]="--hold p $F55 --friction-mu 0.3 --max-tip-error 0"
  [pid_contact]="--hold pid $F55 --friction-mu 0.3"
  [dob_contact]="--hold dob $F55 --friction-mu 0.3"
  [dobff_contact]="--hold dob --ff 0.7 $F55 --friction-mu 0.3"
  [blind_contact]="--hold dob --ff 0.7 $F55 --friction-mu 0.3 --hold-mu 0"
  [tool_contact]="--hold dob --ff 0.7 $F55 --friction-mu 0.3 --apply-to tool"
  [wheels_contact]="--hold dob --ff 0.7 $F55 --friction-mu 0.3 --plant wheels"
  [push_contact]="--hold dob --ff 0.7 $F55 --friction-mu 0.3 --push 5"
)
plan="$1"; seed="$2"; shift 2
for c in "$@"; do
  name="${c}_${plan}_s${seed}"
  if [ -f "runs/${name}/summary.yaml" ]; then
    echo "skip ${name}"
    continue
  fi
  args=(${SETS[$c]})
  [[ $c == *_contact ]] || args+=(--force-rule feed --max-tip-error 0)
  if [ "${BAG:-0}" = 1 ]; then args+=(--bag "$HOME/scr_bags/cutting_force/${name}"); fi
  python3 run_station_test.py "${PLAN[$plan]}" "runs/${name}" --seed "$seed" "${args[@]}"
  [ -f "runs/${name}/tool_trace.csv" ] && gzip -f "runs/${name}/tool_trace.csv"
  [ -f "runs/${name}/wrench.csv" ] && gzip -f "runs/${name}/wrench.csv"
  [ -f "runs/${name}/arm_state.csv" ] && gzip -f "runs/${name}/arm_state.csv"
  [ -f "runs/${name}/ekf_trace.csv" ] && gzip -f "runs/${name}/ekf_trace.csv"
done
