#!/bin/bash
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
py=~/venvs/mujoco/bin/python
$py unseen.py
$py holdout.py incident,passive,cross,kick250,kick-250,push250,push-250 .4,.75,1.05 8,10 0 >unseen.log
$py holdout.py kick450,push450,kick550,push550 .4,.75,1.05 10 0 >boundary.log
