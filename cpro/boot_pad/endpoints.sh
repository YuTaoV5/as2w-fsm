#!/bin/sh
set -eu
cd "$(dirname "$0")"
s=${AS2W_SDK2_PREFIX:-/root/unitree_sdk2_install}
mkdir -p build
g++ -Isrc -O2 -std=c++17 -pthread -isystem $s/include -isystem $s/include/ddscxx src/endpoints.cpp -o build/endpoints -L$s/lib -Wl,-rpath,$s/lib -lunitree_sdk2 -lddsc -lddscxx

