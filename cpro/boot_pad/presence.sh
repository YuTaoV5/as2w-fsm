#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
gcc -std=gnu11 -O2 -static -Wall -Wextra -Werror src/presence.c -o build/as2w_presence
./build/as2w_presence --samples 3
