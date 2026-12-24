#!/usr/bin/env bash
# Build the S8 unified-getup C core (getup.hpp, SHA256 2c1b443e479a7722db7ed8ffec05085e5bdbef1a685c3dfa4684e6f476c4eae1)
# into libs8.so for Python ctypes use. Run from the directory containing getup.hpp/s8_capi.cpp.
set -euo pipefail
cd "$(dirname "$0")"
g++ -O2 -std=c++17 -shared -fPIC -o libs8.so s8_capi.cpp
ls -l libs8.so
