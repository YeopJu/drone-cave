#!/bin/bash
# PID follower on seeds 0 1 2 in parallel, each with its own log. Usage: bash /c/work/run_pid.sh OUTDIR
OUT=$1; mkdir -p "$OUT"; cd /c/work/cave-drone-sim || exit 1
for s in 0 1 2; do
  ( PID_LOG="$OUT/pid_log_seed$s.csv" OPENBLAS_NUM_THREADS=1 /c/Users/User/miniforge3/envs/cave-drone/python.exe -u -m cavesim.run --agent agents.team1_pid --map rescue_easy --drones 1 --lidar lite --headless --speed 0 --seed $s --record "$OUT/pid_seed$s.json" > "$OUT/pid_seed$s.log" 2>&1; echo "seed $s done" >> "$OUT/done.txt" ) &
done
wait; echo "ALL DONE" >> "$OUT/done.txt"
