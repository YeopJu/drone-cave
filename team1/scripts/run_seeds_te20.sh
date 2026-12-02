#!/bin/bash
# Runs the SLAM agent on the given seeds, three at a time, independent of any Claude session.
# Usage: bash /c/work/run_seeds_te20.sh 4 5 6 7 8 9
cd /c/work/cave-drone-sim || exit 1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
TRACE="C:/work/tools/trace_run.py"
printf '%s\n' "$@" | xargs -P 3 -I{} sh -c "/c/Users/User/miniforge3/envs/cave-drone/python.exe -u '$TRACE' agents.team1_slam {} 60 20 > /c/work/seeds_te20/seed{}.log 2>&1; echo \"seed {} \$(tail -1 /c/work/seeds_te20/seed{}.log)\" >> /c/work/seeds_te20/done.txt"
echo "ALL DONE $(date)" >> /c/work/seeds_te20/done.txt
