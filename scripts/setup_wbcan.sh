#!/usr/bin/env bash
set -euo pipefail

(( EUID == 0 )) || { echo 'Run sudo ./scripts/setup_wbcan.sh' >&2; exit 1; }
cd "$(dirname "$0")/.."
mountpoint -q /sys/kernel/debug || mount -t debugfs debugfs /sys/kernel/debug
modprobe can-dev
modprobe can-raw
if [[ ! -d /sys/module/wbcan ]]; then
    insmod kernel/wbcan/wbcan.ko
fi
if ip link show dev wbcan0 &>/dev/null; then
    [[ -n $(ip -o link show dev wbcan0 type wbcan) ]] || {
        echo 'wbcan0 already exists with another type' >&2
        exit 1
    }
else
    ip link add dev wbcan0 type wbcan
fi
ip link set dev wbcan0 mtu 72 txqueuelen 64 up
# The VM defaults to fq_codel. Use a packet limit with tail drop for ENOBUFS.
tc qdisc replace dev wbcan0 root pfifo limit 64
test -w /sys/kernel/debug/wbcan/wbcan0/reset
echo 1 > /sys/kernel/debug/wbcan/wbcan0/reset
ip -details link show dev wbcan0
tc qdisc show dev wbcan0
