#!/system/bin/sh
set -eu
root=$(dirname "$0")
tmp=$(mktemp -d /data/local/tmp/as2w-input-XXXXXX)
trap 'rm -rf "$tmp"' EXIT
check(){
    actual=$(sh "$root/../src/presence_host.sh" --test "$tmp" fixture1)
    [ "$actual" = "as2w_presence $1 observe_only" ] || exit 1
    echo "$1 PASS"
}
node(){
    dir="$tmp/event$1/device"
    mkdir -p "$dir/id"
    echo "$2" > "$dir/id/bustype"
    echo 054c > "$dir/id/vendor"
    echo 0ce6 > "$dir/id/product"
    echo "$3" > "$dir/uniq"
}
check UNKNOWN
node 0 0003 fixture1
check NO_PAD
node 1 0005 other
check UNVERIFIED_PAD
node 1 0005 fixture1
check BOUND_PAD
node 2 0005 fixture1
check UNVERIFIED_PAD
node 1 0003 fixture1
node 2 0003 fixture1
check NO_PAD
