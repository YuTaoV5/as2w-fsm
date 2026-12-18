#!/system/bin/sh
# HarmonyOS presence observer. Only sysfs metadata, no event reads or robot interfaces.
# Default unbound. Identity alone must never be connected to motion RPCs.
set -eu
base=/sys/class/input
bound=""
limit=0
if [ "${1:-}" = --test ]; then
    base="$2"
    bound="$3"
    limit=1
elif [ "${1:-}" = --samples ]; then
    limit="$2"
    case "$limit" in ''|*[!0-9]*|0) exit 2;; esac
elif [ "$#" -ne 0 ]; then
    exit 2
elif [ -r /system/etc/as2w_dualsense.id ]; then
    IFS= read -r bound < /system/etc/as2w_dualsense.id || bound=""
fi
last=INIT
while :;do
    count=0
    verified=0
    readable=0
    for node in "$base"/event*/device;do
        [ -r "$node/id/bustype" ] || continue
        IFS= read -r bus < "$node/id/bustype" || continue
        readable=1
        [ "$bus" = 0005 ] || continue
        IFS= read -r vendor < "$node/id/vendor" || continue
        IFS= read -r product < "$node/id/product" || continue
        [ "$vendor" = 054c ] && [ "$product" = 0ce6 ] || continue
        count=$((count+1))
        [ -n "$bound" ] && [ -r "$node/uniq" ] || continue
        IFS= read -r identity < "$node/uniq" || continue
        [ "$identity" = "$bound" ] && verified=1
    done
    state=NO_PAD
    if [ "$readable" = 0 ];then state=UNKNOWN
    elif [ "$count" = 1 ] && [ "$verified" = 1 ];then state=BOUND_PAD
    elif [ "$count" -gt 0 ];then state=UNVERIFIED_PAD
    fi
    if [ "$state" != "$last" ];then
        echo "as2w_presence $state observe_only"
        last="$state"
    fi
    if [ "$limit" -gt 0 ];then
        limit=$((limit-1))
        [ "$limit" -gt 0 ] || exit 0
    fi
    sleep 1
done
