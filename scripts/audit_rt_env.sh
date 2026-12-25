#!/usr/bin/env bash
set -euo pipefail
exec python3 - "$@" <<'PY'
"""Read-only RT host audit. Run separately on the VM and physical machine."""
import argparse
import json
import os
from pathlib import Path
import platform
import resource
import shutil
import subprocess


def read(path: Path) -> str:
    return path.read_text().strip() if path.is_file() else ""


def limit(kind: int) -> int | str:
    value = resource.getrlimit(kind)[0]
    return "unlimited" if value == resource.RLIM_INFINITY else value


parser = argparse.ArgumentParser()
parser.add_argument("--cyclictest", action="store_true")
args = parser.parse_args()
release = platform.release()
config = read(Path("/boot") / ("config-" + release))
rt = read(Path("/sys/kernel/realtime"))
kernel_rt = None
if rt in ("0", "1"):
    kernel_rt = rt == "1"
elif "CONFIG_PREEMPT_RT=" in config or "# CONFIG_PREEMPT_RT is not set" in config:
    kernel_rt = "CONFIG_PREEMPT_RT=y" in config
virt = "unknown"
if shutil.which("systemd-detect-virt"):
    virt = subprocess.run(["systemd-detect-virt"], text=True,
                          stdout=subprocess.PIPE).stdout.strip() or "unknown"
cpu = Path("/sys/devices/system/cpu")
data = {
    "kernel": release,
    "architecture": platform.machine(),
    "virtualization": virt,
    "preempt_rt": kernel_rt,
    "isolation_args": [s for s in read(Path("/proc/cmdline")).split()
                       if s.startswith(("isolcpus=", "nohz_full=", "rcu_nocbs=",
                                        "irqaffinity=", "housekeeping=", "preempt="))],
    "allowed_cpus": sorted(os.sched_getaffinity(0)),
    "governors": {p.parent.name: read(p) for p in
                  sorted(cpu.glob("cpufreq/policy*/scaling_governor"))},
    "rtprio": limit(resource.RLIMIT_RTPRIO),
    "memlock_bytes": limit(resource.RLIMIT_MEMLOCK),
}
if args.cyclictest:
    if shutil.which("cyclictest"):
        result = subprocess.run(["cyclictest", "-q", "-D", "10s", "-p", "80",
                                 "-i", "2000", "-t", "1"], capture_output=True,
                                text=True, timeout=20)
        data["cyclictest"] = {"exit": result.returncode, "summary": result.stdout.strip(),
                              "stderr": result.stderr.strip()}
    else:
        data["cyclictest"] = {"error": "cyclictest not installed (rt-tests)"}
print(json.dumps(data, indent=2))
PY
