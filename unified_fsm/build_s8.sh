#!/usr/bin/env bash
# Build the S8 unified-getup C core (getup.hpp = S8_live_audit/fast fast.hpp, SHA256 6bb0684d2d578b176c520adab541571b29095e42dc1be66c102ccbcb9a84c247 (base getup_s8_2c1b443e.hpp kept))
# into libs8.so for Python ctypes use. Run from the directory containing getup.hpp/s8_capi.cpp.
set -euo pipefail
cd "$(dirname "$0")"
g++ -O2 -std=c++17 -shared -fPIC -o libs8.so s8_capi.cpp
ls -l libs8.so
