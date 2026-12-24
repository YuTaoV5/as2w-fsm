#!/bin/bash
set -eu
cd "$(dirname "$0")"
echo "2c1b443e479a7722db7ed8ffec05085e5bdbef1a685c3dfa4684e6f476c4eae1  getup.hpp" | sha256sum -c -
bash sweep.sh
bash unseen.sh
bash extended.sh
~/venvs/mujoco/bin/python verify.py
