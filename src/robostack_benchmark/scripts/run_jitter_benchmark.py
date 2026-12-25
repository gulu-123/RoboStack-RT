#!/usr/bin/env python3
"""Collect a matched SocketCAN jitter benchmark under stress-ng."""

import argparse
from contextlib import suppress
from datetime import datetime
import json
import os
from pathlib import Path
import platform
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
from typing import Any
import zlib


CANFD = struct.Struct("<IBBBB64s")
ID_FILTER = struct.Struct("=II")
TARGET_HZ = 500
OVERRUN_PATTERN = re.compile(r"\boverrun\b|\bmissed deadline\b", re.I)
BASELINE_WRAPPER = (
    "import os,resource,sys;"
    "resource.setrlimit(resource.RLIMIT_RTPRIO,(0,0));"
    "os.sched_setscheduler(0,os.SCHED_OTHER,os.sched_param(0));"
    "os.execvp(sys.argv[1],sys.argv[1:])"
)
MODES = ("baseline", "rt_tuned")
PROCESSES = ("ros2_control_node", "robostack_motor_sim")


class BenchmarkError(RuntimeError):
    """The capture or preconditions failed."""


def executable(name: str) -> str:
    path = shutil.which(name)
    if path is None:
        raise BenchmarkError(f"{name} is missing or is not on PATH")
    return path


def checked(command: list[str]) -> str:
    result = subprocess.run(
        command, text=True, capture_output=True, timeout=12, check=False,
    )
    if result.returncode != 0:
        raise BenchmarkError(f"{' '.join(command)}: {result.stderr.strip()}")
    return result.stdout.strip()


def check_virtual_interface(interface: str) -> None:
    links = json.loads(checked([
        executable("ip"), "-details", "-json", "link", "show", "dev",
        interface,
    ]))
    if len(links) != 1:
        raise BenchmarkError(f"could not identify {interface}")
    info = links[0]
    if (info.get("linkinfo", {}).get("info_kind") not in ("vcan", "wbcan")
            or info.get("mtu") != 72 or "UP" not in info.get("flags", ())):
        raise BenchmarkError(f"{interface} must be virtual CAN, UP, MTU 72")


def check_idle(interface: str) -> None:
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        bus.bind((interface,))
        bus.settimeout(0.25)
        try:
            bus.recv(CANFD.size)
        except TimeoutError:
            return
    raise BenchmarkError(f"existing CAN traffic on {interface}")


def start(
    argv: list[str], env: dict[str, str], log: Path,
) -> subprocess.Popen[bytes]:
    with log.open("wb") as stream:
        return subprocess.Popen(
            argv, env=env, start_new_session=True, stdin=subprocess.DEVNULL,
            stdout=stream, stderr=subprocess.STDOUT,
        )


def group_exists(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    return True


def stop_groups(children: list[subprocess.Popen[bytes]]) -> None:
    for sig, grace in ((signal.SIGINT, 5.0), (signal.SIGTERM, 1.0),
                       (signal.SIGKILL, 1.0)):
        for child in reversed(children):
            with suppress(ProcessLookupError):
                # Launch forwards SIGINT to its nodes. Sending it twice can
                # terminate the manager before its exit report is flushed.
                if sig == signal.SIGINT and child is children[0]:
                    child.send_signal(sig)
                else:
                    os.killpg(child.pid, sig)
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline:
            for child in children:
                child.poll()
            if not any(group_exists(c.pid) for c in children):
                return
            time.sleep(0.04)
    raise BenchmarkError("a benchmark process group did not stop")


def ensure_running(child: subprocess.Popen[bytes], name: str) -> None:
    if child.poll() is not None:
        raise BenchmarkError(f"{name} exited with code {child.returncode}")


def delay_until(
    seconds: float, launch: subprocess.Popen[bytes],
    load: subprocess.Popen[bytes],
) -> None:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        ensure_running(launch, "bringup")
        ensure_running(load, "stress-ng")
        time.sleep(min(0.1, max(0, deadline - time.monotonic())))


def wait_for_rpdo(interface: str, launch: subprocess.Popen) -> None:
    deadline = time.monotonic() + 15
    previous = None
    streak = 0
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                       ID_FILTER.pack(0x101, 0xC00007FF))
        bus.bind((interface,))
        bus.settimeout(0.2)
        while time.monotonic() < deadline:
            ensure_running(launch, "bringup")
            try:
                raw = bus.recv(CANFD.size)
            except TimeoutError:
                continue
            if len(raw) != CANFD.size:
                continue
            ident, length, _, _, _, data = CANFD.unpack(raw)
            if (ident != 0x101 or length != 20 or data[12] != 1
                    or zlib.crc32(data[:16])
                    != int.from_bytes(data[16:20], "little")):
                previous, streak = None, 0
                continue
            seq = int.from_bytes(data[:4], "little")
            streak = streak + 1 if previous is not None and (
                (seq - previous) & 0xFFFFFFFF
            ) == 1 else 1
            if streak == 5:
                return
            previous = seq
    raise BenchmarkError("stable enabled RPDO_CMD stream not found within 15s")


def locked_kib(pid: int) -> int:
    status = Path("/proc") / str(pid) / "status"
    lines = status.read_text().splitlines()
    return next(int(line.split()[1]) for line in lines
                if line.startswith("VmLck:"))


def thread_settings(pid: int) -> list[dict[str, Any]]:
    result = []
    for folder in (Path("/proc") / str(pid) / "task").iterdir():
        tid = int(folder.name)
        try:
            result.append({
                "tid": tid,
                "policy": os.sched_getscheduler(tid),
                "priority": os.sched_getparam(tid).sched_priority,
                "cpus": sorted(os.sched_getaffinity(tid)),
            })
        except ProcessLookupError:
            continue
    return result


def inspect_mode(
    log: Path, mode: str, args: argparse.Namespace,
) -> dict[str, Any]:
    content = log.read_text(errors="replace")
    if not re.search(r"\bupdate rate is 500 Hz\b", content):
        raise BenchmarkError(
            "bringup did not confirm a 500 Hz controller rate"
        )
    result = {}
    cores = (args.cm_cpu_core, args.sim_cpu_core)
    for name, core in zip(PROCESSES, cores):
        pattern = rf"\[{name}-\d+]: process started with pid \[(\d+)]"
        match = re.search(pattern, content)
        if match is None:
            raise BenchmarkError(f"cannot find {name} PID in bringup log")
        pid = int(match[1])
        locked = locked_kib(pid)
        threads = thread_settings(pid)
        if mode == "baseline":
            if locked or not threads or any(
                thread["policy"] != os.SCHED_OTHER for thread in threads
            ):
                raise BenchmarkError(f"{name} did not run as unlocked CFS")
            measured = threads
        else:
            measured = [
                thread for thread in threads
                if thread["policy"] == os.SCHED_FIFO
                and thread["priority"] == args.rt_priority
                and thread["cpus"] == [core]
            ]
            if not locked or not measured:
                raise BenchmarkError(
                    f"{name} did not attain FIFO/{args.rt_priority}, "
                    f"CPU {core} and memory locking"
                )
        result[name] = {"pid": pid, "locked_kib": locked, "threads": measured}
    return result


def collect_rt(temp: Path, args: argparse.Namespace, output: dict[str, Any]) -> None:
    errors = []
    for key, name in zip(("hw", "sim"), PROCESSES):
        stats = json.loads((temp / f"{key}.json").read_text())
        output.setdefault("rusage", {})[name] = stats
        tids = [t["tid"] for t in output["scheduler_after"][name]["threads"]]
        if stats["tid"] not in tids:
            errors.append(f"{name}: unexpected measurement thread")
        if args.rt_guard:
            guard = json.loads((temp / f"{key}_guard.json").read_text())
            output.setdefault("rt_guard", {})[name] = guard
            if not guard["guarded_entries"] or guard["total_violations"]:
                errors.append(f"{name}: inactive guard or violations")
        if args.assert_rt_clean:
            limit = 0 if key == "sim" else args.max_cm_minflt
            if stats["delta_majflt"] or (limit is not None and stats["delta_minflt"] > limit):
                errors.append(f"{name}: page fault limit exceeded")
    if errors:
        raise BenchmarkError("; ".join(errors))


def run_group(
    mode: str, args: argparse.Namespace, probe: Path,
    stress_command: list[str], env: dict[str, str], output: dict[str, Any],
) -> None:
    with tempfile.TemporaryDirectory(prefix=f"jitter-{mode}-",
                                     dir=args.out_dir) as scratch:
        temp = Path(scratch)
        launch_log = temp / "bringup.log"
        stress_log = temp / "stress-ng.log"
        capture_log = temp / "probe.log"
        csv = temp / "probe.csv"
        children: list[subprocess.Popen[bytes]] = []
        command = [
            "ros2", "launch", "robostack_bringup", "bringup.launch.py",
            "use_rviz:=false", f"can_interface:={args.interface}",
            f"enable_rt:={'true' if mode == 'rt_tuned' else 'false'}",
            f"cm_cpu_core:={args.cm_cpu_core}",
            f"sim_cpu_core:={args.sim_cpu_core}",
            f"rt_priority:={args.rt_priority}",
        ]
        if mode == "baseline":
            # Jazzy normally attempts FIFO even with enable_rt=false.
            command = [sys.executable, "-c", BASELINE_WRAPPER, *command]
        try:
            marker = temp / "finish"
            marker.write_bytes(bytes(1))
            launch_env = env | {
                "ROBOSTACK_HW_FINISH_FLAG": str(marker),
                "ROBOSTACK_HW_RUSAGE_PATH": str(temp / "hw.json"),
                "ROBOSTACK_SIM_RUSAGE_PATH": str(temp / "sim.json"),
            }
            if args.rt_guard:
                launch_env.update(
                    ROBOSTACK_GUARD_LIBRARY="librobostack_rt_guard.so",
                    ROBOSTACK_HW_GUARD_PATH=str(temp / "hw_guard.json"),
                    ROBOSTACK_SIM_GUARD_PATH=str(temp / "sim_guard.json"),
                )
            launch = start(command, launch_env, launch_log)
            children.append(launch)
            wait_for_rpdo(args.interface, launch)
            output["scheduler"] = inspect_mode(launch_log, mode, args)
            load = start(stress_command, env, stress_log)
            children.append(load)
            delay_until(2.0, launch, load)
            capture = start([
                str(probe), "--interface", args.interface, "--can-id", "0x101",
                "--rate", str(TARGET_HZ), "--warmup", str(args.warmup),
                "--samples", str(args.samples), "--out", str(csv),
            ], env, capture_log)
            children.append(capture)
            allowance = 30 + 2 * (args.samples + args.warmup) / TARGET_HZ
            deadline = time.monotonic() + allowance
            while capture.poll() is None:
                ensure_running(launch, "bringup")
                ensure_running(load, "stress-ng")
                if time.monotonic() >= deadline:
                    raise BenchmarkError("probe exceeded capture deadline")
                time.sleep(0.1)
            probe_output = capture_log.read_text(errors="replace")
            if capture.returncode != 0:
                raise BenchmarkError(probe_output.strip())
            output["summary"] = json.loads(probe_output)
            if output["summary"]["sample_count"] != args.samples:
                raise BenchmarkError("probe did not collect requested count")
            output["scheduler_after"] = inspect_mode(launch_log, mode, args)
            with marker.open("r+b") as stream:
                stream.write(bytes([1]))
            time.sleep(0.05)
            final = args.out_dir / f"jitter_{mode}.csv"
            csv.replace(final)
            output["csv"] = str(final)
        finally:
            try:
                stop_groups(children)
            finally:
                if launch_log.exists():
                    content = launch_log.read_text(errors="replace")
                    output["controller_overrun_warnings"] = sum(
                        bool(OVERRUN_PATTERN.search(line))
                        for line in content.splitlines() if "[WARN]" in line
                    )
                if "csv" in output:
                    try:
                        collect_rt(temp, args, output)
                    except (OSError, ValueError, KeyError, BenchmarkError) as exc:
                        output["launch_tail"] = content[-4000:]
                        raise BenchmarkError(f"{mode} RT reports: {exc}") from exc
                else:
                    output["log_tails"] = {
                        path.stem: path.read_text(errors="replace")[-4000:]
                        for path in (launch_log, stress_log, capture_log)
                        if path.exists()
                    }


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rt-guard", action="store_true")
    parser.add_argument("--assert-rt-clean", action="store_true")
    parser.add_argument("--max-cm-minflt", type=int)
    parser.add_argument("--interface", default="vcan0")
    parser.add_argument("--samples", type=int, default=100000)
    parser.add_argument("--warmup", type=int, default=1000)
    parser.add_argument("--stress-cpu", type=int, default=4)
    parser.add_argument("--stress-vm", type=int, default=1)
    parser.add_argument("--stress-vm-bytes", default="128M")
    parser.add_argument(
        "--out-dir", type=Path, default=Path("docs/benchmarks")
    )
    parser.add_argument("--cm-cpu-core", type=int, default=1)
    parser.add_argument("--sim-cpu-core", type=int, default=2)
    parser.add_argument("--rt-priority", type=int, default=80)
    args = parser.parse_args()
    if args.max_cm_minflt is not None and args.max_cm_minflt < 0:
        parser.error("--max-cm-minflt must be nonnegative")
    if args.samples <= 0 or args.warmup < 0:
        parser.error("samples must be positive, warmup cannot be negative")
    if args.stress_cpu < 1 or args.stress_vm < 1:
        parser.error("stress-cpu and stress-vm must be positive")
    if not 1 <= args.rt_priority <= 99:
        parser.error("rt-priority must be between 1 and 99")
    allowed = os.sched_getaffinity(0)
    if (args.cm_cpu_core not in allowed or args.sim_cpu_core not in allowed
            or args.cm_cpu_core == args.sim_cpu_core):
        parser.error("select two different CPUs in the current affinity mask")
    return args


def main() -> int:
    args = arguments()
    args.out_dir = args.out_dir.resolve()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.setdefault("ROS_DOMAIN_ID", "96")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    stress_command = [
        "stress-ng", "--cpu", str(args.stress_cpu),
        "--vm", str(args.stress_vm),
        "--vm-bytes", args.stress_vm_bytes, "--timeout", "0",
    ]
    meta: dict[str, Any] = {
        "timestamp": datetime.now().astimezone().isoformat(timespec="seconds"),
        "kernel": platform.release(),
        "online_cpus": os.cpu_count(),
        "allowed_cpus": sorted(os.sched_getaffinity(0)),
        "python": platform.python_version(),
        "ros_distro": env.get("ROS_DISTRO"),
        "rmw_implementation": env.get("RMW_IMPLEMENTATION", "default"),
        "ros_domain_id": env["ROS_DOMAIN_ID"],
        "interface": args.interface,
        "can_id": "0x101",
        "nominal_period_us": 1_000_000 / TARGET_HZ,
        "overrun_threshold_us": 500.0,
        "samples_per_group": args.samples,
        "warmup_frames": args.warmup,
        "stress_ng": stress_command,
        "cm_cpu_core": args.cm_cpu_core,
        "sim_cpu_core": args.sim_cpu_core,
        "rt_priority": args.rt_priority,
        "rt_guard_enabled": args.rt_guard,
        "assert_rt_clean": args.assert_rt_clean,
        "max_cm_minflt": args.max_cm_minflt,
        "groups": {},
    }
    status = 0
    try:
        executable("ros2")
        executable("stress-ng")
        prefix = Path(checked([
            "ros2", "pkg", "prefix", "robostack_benchmark"
        ]))
        probe = prefix / "lib/robostack_benchmark/vcan_jitter_probe"
        if not os.access(probe, os.X_OK):
            raise BenchmarkError(
                "build the probe and source install/setup.bash"
            )
        check_virtual_interface(args.interface)
        for mode in MODES:
            check_idle(args.interface)
            print(f"{mode}: collecting {args.samples} intervals", flush=True)
            result: dict[str, Any] = {}
            meta["groups"][mode] = result
            run_group(mode, args, probe, stress_command, env, result)
            print(f"{mode}: {json.dumps(result['summary'])}", flush=True)
            if mode == "baseline":
                time.sleep(3)
    except KeyboardInterrupt:
        meta["error"] = "interrupted"
        status = 130
    except (BenchmarkError, OSError, ValueError,
            subprocess.SubprocessError) as error:
        meta["error"] = str(error)
        print(f"Benchmark failed: {error}", file=sys.stderr)
        status = 1
    finally:
        (args.out_dir / "jitter_meta.json").write_text(
            json.dumps(meta, indent=2) + "\n", encoding="utf-8"
        )
    return status


if __name__ == "__main__":
    sys.exit(main())
