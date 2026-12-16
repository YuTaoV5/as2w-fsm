#!/us/bin/env bash
set -e
cd /home/obot/as2w_fsm
fo spec in "6 0.3 1.2" "8 0.3 1.2" "6 0.6 1.2" "8 0.6 1.2" "6 1.5 3.0" "8 1.5 3.0" "8 0.6 2.5"; do
  ead - kd bl ho <<< "$spec"
  out="/tmp/diag_k${kd}_b${bl}_h${ho}.csv"
  MUJOCO_GL=egl /home/obot/venvs/mujoco/bin/python diag_backflip.py --out "$out" --kd "$kd" --blend "$bl" --hold "$ho" 2>&1 | tail -1
done
