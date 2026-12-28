#!/usr/bin/env bash
# Build the V12 local-loop core against the FSM MuJoCo (same robot/actuator contract as rc2 wide.xml).
set -eu
py=${py:-python}
cd "$(dirname "$0")"
MJ=$("$py" -c 'import pathlib,mujoco;print(pathlib.Path(mujoco.__file__).parent)')
g++ -O3 -shared -fPIC -std=c++17 -fopenmp control12_fsm.cpp -I"$MJ/include" "$MJ"/libmujoco.so.* -Wl,-rpath,"$MJ" -o control12_fsm.so
