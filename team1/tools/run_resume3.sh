#!/bin/bash
# Resumable sweep: bash run_resume.sh MODULE OUTDIR FLAG s:e s:e ...  (skips pairs whose log already has the result line)
MOD=$1; OUT=$2; FLAG=$3; shift 3
mkdir -p "$OUT"
cd /c/work/cave-drone-sim || exit 1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
todo=""
for p in "$@"; do s=${p%%:*}; e=${p##*:}; grep -q '^{' "$OUT/te${e}_seed${s}.log" 2>/dev/null || todo="$todo $p"; done
printf '%s\n' $todo | grep . | xargs -P 4 -I{} sh -c '
  s=${1%%:*}; e=${1##*:}
  /c/Users/User/miniforge3/envs/cave-drone/python.exe -u C:/work/tools/trace_run3.py $3 $s 60 $e > "$2/te${e}_seed${s}.log" 2>&1' _ {} "$OUT" "$MOD"
echo "ALL DONE $(date)" > "$FLAG"
