#!/usr/bin/env bash
set -euo pipefail

if (( EUID != 0 )); then
  echo "Run with sudo: sudo $0" >&2
  exit 1
fi

target_user="${SUDO_USER:-$(id -un)}"
limits_dir=/etc/security/limits.d
limits_file="$limits_dir/99-robostack-rt.conf"

if ! getent passwd "$target_user" >/dev/null; then
  printf 'Unknown user: %s\n' "$target_user" >&2
  exit 1
fi
if [[ ! -d "$limits_dir" || -L "$limits_file" ||
      ( -e "$limits_file" && ! -f "$limits_file" ) ]]; then
  printf 'Cannot safely configure %s\n' "$limits_file" >&2
  exit 1
fi

if ! getent group realtime >/dev/null; then
  groupadd -f realtime
fi
if ! id -nG -- "$target_user" | tr ' ' '\n' | grep -Fx realtime >/dev/null; then
  usermod -aG realtime -- "$target_user"
fi

tmp=$(mktemp "$limits_dir/.robostack-rt.XXXXXXXX")
trap 'rm -f -- "$tmp"' EXIT
cat > "$tmp" <<'LIMITS'
@realtime - rtprio 99
@realtime - memlock unlimited
LIMITS
if ! cmp -s -- "$tmp" "$limits_file"; then
  chown root:root "$tmp"
  chmod 0644 "$tmp"
  mv -fT -- "$tmp" "$limits_file"
fi

printf 'Configured %s for the realtime group in %s.\n' "$target_user" "$limits_file"
printf 'Log in again as %s or start a fresh PAM login with: su - %s\n' \
  "$target_user" "$target_user"
printf 'In the new shell verify: id -nG; ulimit -r -l\n'
