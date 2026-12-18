#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
for t in baseline_guard_14 baseline_pad_9 test_safety_core test_boot; do
 g++ -Isrc -std=c++17 -Wall -Wextra -O2 tests/$t.cpp -o build/$t
 ./build/$t
done
g++ -Isrc -std=c++17 -fsanitize=undefined -fno-sanitize-recover=all tests/test_boot.cpp -o build/test_ubsan
./build/test_ubsan
