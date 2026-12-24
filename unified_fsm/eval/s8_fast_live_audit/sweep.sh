#!/bin/bash
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
py=~/venvs/mujoco/bin/python
$py build.py
$py matrix.py incident,passive,cross,spread,ready,push80,push100,push250,push-250,kick250,kick-250 0,.3,.6,.9,1.2 8,9,10 0 >main.log
$py matrix.py incident,passive,cross,push80,push100,push250 0 10 1 >base.log
$py matrix.py long80,long250,kick350,push350 0,.3,1.2 10 0 >extra.log
