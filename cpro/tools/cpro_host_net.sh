#!/bin/sh
# CPRO robot-subnet NIC resolver + host-side route for the 192.168.123.0/24 robot LAN.
# No default route change. Never puts an address on a carrier-down NIC.
#
# 2026-12-16 rewrite (field failure): the interface name is NOT stable across CPRO
# reboots. In the morning the robot link was eth0; after a reboot the same cable was
# eth1 and eth0 stayed DOWN/NO-CARRIER while still holding the stale
# 192.168.123.100/24 from an earlier `apply`. Two independent symptoms came out of the
# old hardcoded-eth0 version:
#   1. `ping -I eth0 192.168.123.161` -> 100% loss, so the start-up script reported
#      "机器狗 ping 不通" although the default route via eth1 reached .161 fine.
#   2. The same IP on eth0 and eth1 made CycloneDDS join 239.255.0.1 on eth0 (IGMP:
#      eth0 0100FFEF) instead of the live eth1, so LowState never arrived
#      (step2 probe: low packets=0). Removing the stale eth0 address restored DDS
#      immediately (low packets~1kHz, mode_machine=2).
# Therefore: resolve the NIC by carrier + subnet instead of trusting a name, and purge
# duplicate robot-subnet addresses from every other interface on `apply`.
#
# 2026-12-17 second field failure: the resolved robot NIC (eth0, carrier up, ping OK,
# IGMP joined 239.255.0.1) also held a factory IPv4 192.168.1.50/24 next to our
# 192.168.123.100/24. Every CycloneDDS topic was 0 packets (MotionSwitcher rc=3104)
# because DDS announced the wrong source address. Removing the foreign IPv4 restored
# LowState (~1 kHz, mode_machine=2) immediately. The robot NIC must carry only the
# robot subnet, so `apply`/`clean` now also purge non-robot IPv4 from that NIC.
#
# Usage: sh cpro_host_net.sh [status|apply|clean|nic]
#   nic     print only the resolved interface name (for scripts: NIC=$(... nic))
#   status  report resolved NIC, address, route, ping, IGMP (read-only, default)
#   apply   resolve + purge duplicates/foreign IPv4 + add address/rule + report (idempotent; root)
#   clean   only purge duplicate robot-subnet addresses and foreign IPv4 on the robot NIC (root)
#
# Env overrides:
#   AS2W_ROBOT_NIC     force the interface (an explicit carrier-down NIC is a hard error)
#   AS2W_ROBOT_ADDR    local robot-side address      (default 192.168.123.100)
#   AS2W_ROBOT_CIDR    local address with prefix     (default 192.168.123.100/24)
#   AS2W_ROBOT_SUBNET  robot LAN subnet              (default 192.168.123.0/24)
#   AS2W_ROBOT_IP      robot main-control IP         (default 192.168.123.161)
#   AS2W_SYS_NET       sysfs net dir (test hook, default /sys/class/net)
#
# Exit codes: 0 verdict OK | 3 no carrier-up robot NIC | 4 address/route not applied
#             5 ping failed (route may still be fine) | 2 bad usage | 1 not root (apply)
set -eu

action=${1:-status}
robot_subnet=${AS2W_ROBOT_SUBNET:-192.168.123.0/24}
robot_prefix=${AS2W_ROBOT_PREFIX:-192.168.123.}
# Regex-escaped prefix: the dots must not match arbitrary characters.
robot_prefix_re=$(printf '%s' "$robot_prefix" | sed 's/\./\\./g')
robot_addr=${AS2W_ROBOT_ADDR:-192.168.123.100}
local_cidr=${AS2W_ROBOT_CIDR:-${robot_addr}/24}
robot_ip=${AS2W_ROBOT_IP:-192.168.123.161}
sys_net=${AS2W_SYS_NET:-/sys/class/net}

case $action in
    status|apply|clean|nic) ;;
    *) echo 'Usage: sh cpro_host_net.sh status|apply|clean|nic' >&2; exit 2 ;;
esac

say() { echo "$*" >&2; }

# Interface names that are never the robot link: loopback, bridges, container pairs,
# and WiFi (CPRO reaches the laptop over WiFi; the robot is always wired).
is_candidate() {
    case $1 in
        lo|docker*|veth*|br-*|virbr*|tap*|tun*|wl*|wlan*) return 1 ;;
    esac
    return 0
}

list_nics() {
    if [ -d "$sys_net" ]; then
        for n in "$sys_net"/*; do
            [ -e "$n" ] || continue
            printf '%s\n' "${n##*/}"
        done
    else
        ip -o link show 2>/dev/null | sed -n 's/^[0-9]*: \([^:@]*\).*/\1/p'
    fi
}

# carrier=1 means the cable is live. /sys is authoritative; fall back to `ip -br link`
# (LOWER_UP) on hosts where sysfs is not mounted.
carrier_up() {
    if [ -r "$sys_net/$1/carrier" ]; then
        [ "$(cat "$sys_net/$1/carrier" 2>/dev/null)" = 1 ]
        return $?
    fi
    if [ -r "$sys_net/$1/operstate" ]; then
        [ "$(cat "$sys_net/$1/operstate" 2>/dev/null)" = up ]
        return $?
    fi
    # LOWER_UP only: the plain UP flag means the link is administratively enabled and
    # is still set on a NO-CARRIER interface, which is the trap this script exists for.
    ip -br link show dev "$1" 2>/dev/null | grep -Fq 'LOWER_UP'
}

nic_has_robot_addr() {
    ip -4 addr show dev "$1" 2>/dev/null | grep -Fq "inet $robot_prefix"
}

default_route_nic() {
    ip route show default 2>/dev/null | sed -n 's/.* dev \([^ ]*\).*/\1/p' | head -1
}

# Resolution order. Step 2 before step 3 on purpose: an interface that already holds a
# robot-subnet address is the one DDS is joining, live or not, so it must be inspected
# first. Every step requires a live carrier, which is what rejects the poisoned eth0.
resolve_nic() {
    if [ -n "${AS2W_ROBOT_NIC:-}" ]; then
        printf '%s\n' "$AS2W_ROBOT_NIC"
        return 0
    fi

    # 1) carrier-up interface that already carries the robot subnet
    for nic in $(list_nics); do
        is_candidate "$nic" || continue
        carrier_up "$nic" || continue
        if nic_has_robot_addr "$nic"; then
            printf '%s\n' "$nic"
            return 0
        fi
    done

    # 2) carrier-up wired interface that the kernel would use to reach the robot.
    #    A carrier-down eth0 holding a stale subnet address still wins `ip route get`,
    #    which is exactly how the old script kept talking to a dead interface.
    dev=$(ip route get "$robot_ip" 2>/dev/null | sed -n 's/.* dev \([^ ]*\).*/\1/p' | head -1 || true)
    if [ -n "${dev:-}" ]; then
        if is_candidate "$dev" && carrier_up "$dev"; then
            printf '%s\n' "$dev"
            return 0
        fi
    fi

    # 3) carrier-up eth* that is not the default (WiFi) route. Restricted to eth*
    #    because this CPRO also exposes dummy0/can0/p2p0/endvnic/wlan0/wlan1, and a
    #    generic "carrier up" scan could pick one of those before `apply` has put the
    #    robot address anywhere.
    dflt=$(default_route_nic || true)
    for path in "$sys_net"/eth*; do
        [ -e "$path" ] || continue
        nic=${path##*/}
        [ "$nic" = "${dflt:-}" ] && continue
        carrier_up "$nic" || continue
        printf '%s\n' "$nic"
        return 0
    done

    # 4) first carrier-up wired interface that is not the default (WiFi) route
    for nic in $(list_nics); do
        is_candidate "$nic" || continue
        [ "$nic" = "${dflt:-}" ] && continue
        carrier_up "$nic" || continue
        printf '%s\n' "$nic"
        return 0
    done

    # 5) last resort: any carrier-up wired interface
    for nic in $(list_nics); do
        is_candidate "$nic" || continue
        carrier_up "$nic" || continue
        printf '%s\n' "$nic"
        return 0
    done

    return 1
}

# Remove the robot-subnet address from every interface except the resolved one.
# A duplicate copy on a dead NIC is what makes CycloneDDS pick the wrong multicast
# interface, so this is the recovery step, not cosmetics.
purge_duplicates() {
    keep=$1
    purged=0
    for nic in $(list_nics); do
        [ "$nic" = "$keep" ] && continue
        nic_has_robot_addr "$nic" || continue
        for cidr in $(ip -4 addr show dev "$nic" 2>/dev/null |
            sed -n "s/.* inet \(${robot_prefix_re}[0-9.]*\/[0-9]*\).*/\1/p"); do
            ip addr del "$cidr" dev "$nic" 2>/dev/null || true
            say "PURGE: removed duplicate robot address $cidr from $nic (carrier=$(carrier_up "$nic" && echo up || echo down))"
            purged=$((purged + 1))
        done
    done
    printf '%s\n' "$purged"
}

# Remove IPv4 addresses that are not in the robot subnet from the resolved NIC.
# 2026-12-17: a factory IP (192.168.1.50/24) next to 192.168.123.100 made
# CycloneDDS announce the wrong source address; ping/IGMP looked healthy but every
# DDS topic was 0 packets. See the header note.
purge_foreign() {
    keep=$1
    purged=0
    for cidr in $(ip -4 addr show dev "$keep" 2>/dev/null |
        sed -n 's/.* inet \([0-9.]*\/[0-9]*\).*/\1/p'); do
        case "$cidr" in
            ${robot_prefix_re}*) continue ;;
        esac
        ip addr del "$cidr" dev "$keep" 2>/dev/null || true
        say "PURGE: removed non-robot address $cidr from robot NIC $keep (CycloneDDS source-address hazard)"
        purged=$((purged + 1))
    done
    printf '%s\n' "$purged"
}

report() {
    nic=$1
    carrier=down
    if carrier_up "$nic"; then carrier=up; fi
    addr=$(ip -4 addr show dev "$nic" 2>/dev/null |
        sed -n "s/.* inet \(${robot_prefix_re}[0-9.]*\/[0-9]*\).*/\1/p" | head -1)
    printf 'NET_NIC=%s\n' "$nic"
    printf 'NET_CARRIER=%s\n' "$carrier"
    printf 'NET_ADDR=%s\n' "${addr:-none}"
    printf 'NET_ROBOT_IP=%s\n' "$robot_ip"
    printf 'NET_ALL_NICS=%s\n' "$(list_nics | tr '\n' ',' | sed 's/,$//')"
    foreign=$(ip -4 addr show dev "$nic" 2>/dev/null |
        sed -n 's/.* inet \([0-9.]*\/[0-9]*\).*/\1/p' |
        awk -v p="$robot_prefix" 'index($0,p)!=1 { printf "%s%s", sep, $0; sep="," }')
    printf 'NET_FOREIGN=%s\n' "${foreign:-none}"
    if [ -n "${foreign:-}" ]; then
        say "WARN: robot NIC $nic also carries non-robot IPv4 $foreign; run apply (CycloneDDS may announce the wrong source and every DDS topic stays 0)"
    fi
    ip -br addr show dev "$nic" 2>/dev/null | sed 's/^/  /' || true
    ip route get "$robot_ip" 2>/dev/null | sed 's/^/  route: /' || true
    # IGMP membership: the multicast group DDS joins. eth0 showing 0100FFEF
    # (239.255.0.1) while the live link is eth1 is the smoking gun for zero packets.
    if [ -r /proc/net/igmp ]; then
        awk -v want="$nic" '
            /^[0-9]+\t/ { cur=$2; sub(/:$/,"",cur); next }
            want != "" && cur == want { printf "  igmp %s: %s\n", cur, $1 }
        ' /proc/net/igmp 2>/dev/null || true
    fi
}

ping_check() {
    if ping -c 3 -W 1 -I "$1" "$robot_ip" >/dev/null 2>&1; then
        printf 'NET_PING=ok\n'
        return 0
    fi
    printf 'NET_PING=fail\n'
    return 1
}

route_ok() {
    # Route resolves to a carrier-up interface different from the tested one: the link
    # is usable even though `ping -I <forced nic>` failed.
    dev=$(ip route get "$robot_ip" 2>/dev/null | sed -n 's/.* dev \([^ ]*\).*/\1/p' | head -1 || true)
    [ -n "${dev:-}" ] || return 1
    carrier_up "$dev" || return 1
    return 0
}

if [ "$action" = nic ]; then
    resolve_nic || { say 'NO_CARRIER: no carrier-up wired interface found'; exit 3; }
    exit 0
fi

nic=$(resolve_nic) || {
    echo 'NET_VERDICT=NO_CARRIER'
    say 'NO_CARRIER: no carrier-up wired interface found. Check the robot cable, or set AS2W_ROBOT_NIC.'
    say "interfaces: $(list_nics | tr '\n' ' ')"
    exit 3
}

if [ "$action" != status ]; then
    [ "$(id -u)" -eq 0 ] || { say 'Root required' >&2; exit 1; }
    purged=$(purge_duplicates "$nic")
    printf 'NET_PURGED=%s\n' "$purged"
    foreign_purged=$(purge_foreign "$nic")
    printf 'NET_FOREIGN_PURGED=%s\n' "$foreign_purged"
    if [ "$action" = apply ]; then
        carrier_up "$nic" || {
            # An explicit AS2W_ROBOT_NIC pinned to a dead interface must fail loudly
            # instead of recreating the stale-address trap.
            echo 'NET_VERDICT=NO_CARRIER'
            say "NO_CARRIER: $nic has no carrier; refusing to add $local_cidr (that is what poisoned DDS)."
            exit 3
        }
        ip link set "$nic" up
        if ! ip -4 addr show dev "$nic" | grep -Fq "inet $local_cidr"; then
            ip addr add "$local_cidr" dev "$nic"
        fi
        if ! ip rule show | grep -Eq "to $robot_subnet .*lookup main"; then
            ip rule add to "$robot_subnet" table main priority 1000
        fi
    fi
fi

report "$nic"
if [ "$action" = clean ]; then
    exit 0
fi

if ping_check "$nic"; then
    echo 'NET_VERDICT=OK'
    exit 0
fi
if route_ok; then
    echo 'NET_VERDICT=PING_FAIL_ROUTE_OK'
    say "WARN: ping -I $nic failed but the kernel route to $robot_ip is on a carrier-up interface (ICMP may be filtered)."
    exit 5
fi
echo 'NET_VERDICT=PING_FAIL_NO_ROUTE'
say "FAIL: no carrier-up route to $robot_ip. Check the robot power and the cable."
exit 5
