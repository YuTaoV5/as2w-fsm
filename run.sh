#!/usr/bin/env bash
# Main SIM_ONLY delivery. Keep explicit model choices and legacy CLI semantics.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
model=(--model h3d)
for arg in "$@"; do
  case "$arg" in
    --model|--model=*|--legacy-as2w) model=() ;;
  esac
done
exec "$root/unified_fsm/run.sh" "${model[@]}" "$@"
