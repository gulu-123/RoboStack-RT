#!/usr/bin/env bash
set -euo pipefail

(( EUID == 0 )) || { echo 'Run sudo ./scripts/teardown_wbcan.sh' >&2; exit 1; }
if [[ -n $(ip -o link show type wbcan | grep -E '^[0-9]+: wbcan0:') ]]; then
    ip link del dev wbcan0
fi
if [[ -d /sys/module/wbcan && -z $(ip -o link show type wbcan) ]]; then
    rmmod wbcan
fi
