#!/bin/bash
# Like run_sweep.sh, but each job is seed:target_error:aero:lidar. Usage: run_sweep_cfg.sh OUTDIR 0:0:hard:lite ...
OUT=$1; shift
mkdir -p "$OUT"
cd /c/work/cave-drone-sim || exit 1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
printf '%s\n' "$@" | xargs -P 4 -I{} sh -c '
  IFS=: read s e a l <<< "$1"
  AERO=$a LIDAR=$l /c/Users/User/miniforge3/envs/cave-drone/python.exe -u C:/work/tools/trace_run2.py agents.team1_slam_dev12 $s 60 $e > "$2/${a}_${l}_te${e}_seed${s}.log" 2>&1
  echo "$a $l te$e seed$s $(tail -1 "$2/${a}_${l}_te${e}_seed${s}.log")" >> "$2/done.txt"' _ {} "$OUT"
echo "ALL DONE $(date)" >> "$OUT/done.txt"
