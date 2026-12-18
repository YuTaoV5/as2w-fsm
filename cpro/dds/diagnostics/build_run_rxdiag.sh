#!/bin/bash
# Compile and run the read-only rx-gap/NIC-counter diagnostic on CPRO.
set -u
cd "$(dirname "$0")" || exit 1
nic=${1:?supply robot NIC}
s=/root/unitree_sdk2_install
g++ -O3 -std=c++17 -pthread -isystem "$s/include" -isystem "$s/include/ddscxx" \
  rxdiag.cpp -o rxdiag -L"$s/lib" -Wl,-rpath,"$s/lib" -lunitree_sdk2 -lddsc -lddscxx || exit 10
sha256sum rxdiag rxdiag.cpp
python3 -c "r=[l.split() for l in open('/proc/net/softnet_stat')]; print('softnet before: processed=%d dropped=%d time_squeeze=%d' % tuple(sum(int(x[i],16) for x in r) for i in (0,1,2)))"
timeout 100 ./rxdiag $nic 60 > rxdiag_repro_60.txt 2>&1
RC=$?
echo "rxdiag rc=$RC"
cat rxdiag_repro_60.txt
python3 -c "r=[l.split() for l in open('/proc/net/softnet_stat')]; print('softnet after:  processed=%d dropped=%d time_squeeze=%d' % tuple(sum(int(x[i],16) for x in r) for i in (0,1,2)))"
echo "$nic speed=$(cat /sys/class/net/$nic/speed) carrier=$(cat /sys/class/net/$nic/carrier) carrier_changes=$(cat /sys/class/net/$nic/carrier_changes)"
timeout 12 /root/as2w_deploy/build-sdk2/as2w_sdk2 motion-mode $nic 2>&1 | tail -4
