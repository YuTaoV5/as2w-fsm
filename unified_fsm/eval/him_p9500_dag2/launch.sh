#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
D=/home/robot/as2w-isaac-unified-20261228
(cd "$D";sha256sum --quiet -c FROZEN.sha256)
test ! -e STOP
if test -e LOCK.sha256; then sha256sum -c --quiet LOCK.sha256;fi
exec 7>sim.lock
flock -n 7
export OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 HYDRA_FULL_ERROR=1
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
O=(/home/robot/IsaacLab/.venv/lib/python3.12/site-packages/isaacsim/extscache/omni.usd.libs-*)
export PYTHONPATH="$O:$PWD:$D/src:/home/robot/as2w-quiet-flat-20261210/robot_lab_quiet" LD_LIBRARY_PATH="$O/bin:${LD_LIBRARY_PATH:-}"
mkdir "$1";cd "$1"
shift
exec /home/robot/IsaacLab/.venv/bin/python -B -u "../$1" "${@:2}"
