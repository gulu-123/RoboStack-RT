#!/usr/bin/env bash
# Run from the VM as the regular workspace owner. Keep ROS outside sudo.
set -eo pipefail
cd "$(dirname "$0")/.."
(( EUID != 0 )) || { echo 'Run without sudo. The script requests it when needed.' >&2; exit 1; }
if [[ -e /sys/class/net/wbcan0 || -d /sys/module/wbcan ]]; then
    echo 'An existing wbcan device or module is in use. Leave it untouched.' >&2
    exit 1
fi
mkdir -p build/phase9
out=$(mktemp -d build/phase9/check-XXXXXXXX)
echo "Logs: $out"
make -C kernel/wbcan >"$out/build.log" 2>&1 || { cat "$out/build.log"; exit 1; }
sudo -v
if [[ ! -e /sys/class/net/vcan0 ]]; then
    sudo ./scripts/setup_vcan.sh | tee "$out/vcan.log"
fi
since=$(date '+%F %T')
trap 'sudo ./scripts/teardown_wbcan.sh' EXIT
sudo ./scripts/setup_wbcan.sh | tee "$out/setup.log"
status=0
sudo env WBCAN_TEST_IFACE=wbcan0 /usr/bin/python3 -B -m pytest \
    -v -p no:cacheprovider tools/wbcan/test_wbcan.py 2>&1 | tee "$out/pytest.log" || status=$?
sudo ./scripts/teardown_wbcan.sh
trap - EXIT
journalctl -k -b --since "$since" --no-pager >"$out/kernel.log"
echo "$status" >"$out/pytest.exit"
echo "pytest exit=$status. Logs: $out"
exit "$status"
