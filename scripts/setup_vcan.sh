#!/usr/bin/env bash
set -euo pipefail

readonly interface=vcan0
readonly can_fd_mtu=72

if (( EUID != 0 )); then
  printf 'Run with root privileges: sudo %s\n' "$0" >&2
  exit 1
fi

if ! command -v ip >/dev/null 2>&1; then
  printf 'The ip command is required. Install iproute2 first.\n' >&2
  exit 1
fi

if ! ip link show dev "$interface" >/dev/null 2>&1; then
  ip link add dev "$interface" type vcan
fi

link_info=$(ip -o link show dev "$interface" type vcan)
if [[ -z "$link_info" ]]; then
  printf '%s already exists and is not a vcan interface.\n' "$interface" >&2
  exit 1
fi

# Linux requires vcan to be down while changing its MTU.
if [[ "$link_info" != *" mtu $can_fd_mtu "* ]]; then
  ip link set dev "$interface" down
  ip link set dev "$interface" mtu "$can_fd_mtu"
fi

ip link set dev "$interface" up
ip -details link show dev "$interface"
