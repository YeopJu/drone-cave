#!/bin/bash
# Runs the SLAM agent on seed:target_error pairs, four at a time, independent of any Claude session.
# Usage: bash /c/work/run_sweep.sh OUTDIR 0:20 1:20 ... 0:0 1:0 ...
# Writes OUTDIR/te<E>_seed<S>.log per run and OUTDIR/done.txt ("ALL DONE" at the end).
OUT=$1; shift
mkdir -p "$OUT"
cd /c/work/cave-drone-sim || exit 1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
printf '%s\n' "$@" | xargs -P 4 -I{} sh -c '
  s=${1%%:*}; e=${1##*:}
  /c/Users/User/miniforge3/envs/cave-drone/python.exe -u C:/work/tools/trace_run.py agents.team1_slam_dev13 $s 60 $e > "$2/te${e}_seed${s}.log" 2>&1
  echo "te$e seed$s $(tail -1 "$2/te${e}_seed${s}.log")" >> "$2/done.txt"' _ {} "$OUT"
echo "ALL DONE $(date)" >> "$OUT/done.txt"
