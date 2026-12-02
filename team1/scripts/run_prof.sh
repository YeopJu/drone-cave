#!/bin/bash
cd /c/work/cave-drone-sim; export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; mkdir -p /c/work/prof
printf '%s\n' "$@" | xargs -P 4 -I{} sh -c 's=${1%%:*}; e=${1##*:}; /c/Users/User/miniforge3/envs/cave-drone/python.exe -u C:/work/tools/limit_profile.py agents.team1_slam $s $e > /c/work/prof/te${e}_s${s}.txt 2>&1' _ {}
echo "ALL DONE" > /c/work/prof/done.txt
