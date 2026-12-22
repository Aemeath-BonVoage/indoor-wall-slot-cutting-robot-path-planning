#!/bin/bash
# 传感器数据接入的对照（第 11 节）：各版本交替启动，按启动序号轮换先后
#   run_intake.sh <忙循环数> <起始序号> <结束序号> <版本>=<工作空间> [<版本>=<工作空间> …]
# 每次启动用只含本次工作空间的干净环境（同一终端里反复 source 不会切换工作空间）；已完成的跳过。
burn=$1; first=$2; last=$3; shift 3
arms=(); for arm in "$@"; do arms+=("${arm%%=*}=$(realpath "${arm#*=}")"); done
out=${OUT:-runs/intake}
cd "$(dirname "$0")" || exit 1
for k in $(seq "$first" "$last"); do
  for i in "${!arms[@]}"; do
    arm=${arms[(i + k) % ${#arms[@]}]}
    label=${arm%%=*}; ws=${arm#*=}
    grep -qs "ready: true" "$out/${label}_$(printf %02d "$k")/meta.yaml" && continue
    env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG="$LANG" DISPLAY="$DISPLAY" \
      XAUTHORITY="$XAUTHORITY" XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" SVGA_VGPU10="$SVGA_VGPU10" \
      bash --noprofile --norc -c "source /opt/ros/humble/setup.bash && \
        source '$ws/install/setup.bash' && exec python3 intake_load.py --label '$label' \
        --workspace '$(basename "$ws")' --burn '$burn' --first '$k' --starts $((k + 1)) \
        --out '$out' $EXTRA"
  done
done
