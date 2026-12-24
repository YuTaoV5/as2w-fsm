#!/bin/bash
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
py=~/venvs/mujoco/bin/python
$py -c 'import matrix;matrix.check()'
$py unseen.py
sed 's/range(11200)/range(33600)/' holdout.py >extended.py
$py extended.py push450,push550 .4,.75,1.05 10 0 >extended.log
