#!/usr/bin/env python3
"""Collect TX/RX plus one per-thread kernel trace in RT-Tuned mode."""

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
import subprocess
import sys
import time
from typing import Any

sys.dont_write_bytecode = True
import run_robotrace_ab as ab  # noqa: E402

bench = ab.bench
TOOLS = ab.TOOLS
FIELDS = {
    "sched": {"sched:sched_wakeup": ("pid",),
              "sched:sched_switch": ("prev_pid", "next_pid", "prev_state",
                                     "prev_comm", "next_comm")},
    "write": {"raw_syscalls:sys_enter": ("id",),
              "raw_syscalls:sys_exit": ("id", "ret")},
}


def has_field(text: str, field: str) -> bool:
    """Accept bpftrace declarations with optional array suffix and semicolon."""
    pattern = rf"\b{re.escape(field)}\s*(?:\[[^\]]*\])?\s*;?\s*$"
    return any(re.search(pattern, line) for line in text.splitlines())


def preflight(probe: str, threshold: int) -> list[str]:
    if probe == "write" and platform.machine() != "x86_64":
        raise bench.BenchmarkError("write probe requires native x86-64 ABI")
    binary = bench.executable("bpftrace")
    attempts = [[binary]]
    if os.geteuid() and shutil.which("sudo"):
        attempts.append(["sudo", "-n", binary])
    for command in attempts:
        try:
            bench.checked(command + ["--info"])
            break
        except bench.BenchmarkError as error:
            failure = str(error)
    else:
        raise bench.BenchmarkError(
            failure + "\nRun sudo -v in the same Ubuntu terminal, then retry "
            "as normal user."
        )

    for name, fields in FIELDS[probe].items():
        result = subprocess.run(
            command + ["-lv", "tracepoint:" + name], text=True,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=12,
        )
        if result.returncode:
            raise bench.BenchmarkError(f"{name}: {result.stdout.strip()}")
        missing = [f for f in fields if not has_field(result.stdout, f)]
        if missing:
            print(f"Cannot parse {name} fields {missing}. Checking with -d.\n"
                  f"{result.stdout.strip()[:800]}", file=sys.stderr)

    # Let bpftrace resolve the actual args accesses, regardless of -lv format.
    script = TOOLS / "bpftrace" / f"{probe}_latency.bt"
    bench.checked(command + ["-d", str(script), str(os.getpid()),
                             str(threshold)])
    return command + ["-B", "none", str(script)]


def select_tid(
    log: Path, args: argparse.Namespace,
) -> tuple[int, dict[str, Any]]:
    state = bench.inspect_mode(log, "rt_tuned", args)
    threads = state["ros2_control_node"]["threads"]
    if len(threads) != 1:
        raise bench.BenchmarkError(f"Ambiguous FIFO threads: {threads}")
    return int(threads[0]["tid"]), state


def stop_trace(process: ab.Child) -> None:
    if process.poll() is None:
        with suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        with suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=15)
    if bench.group_exists(process.pid):
        raise RuntimeError(f"Probe group still active: {process.pid}")


def write_stats(text: str) -> dict[str, Any]:
    stats: dict[str, Any] = {}
    for key in ("entries", "exits"):
        match = re.search(rf"^@{key}\[1\]:[ \t]*(\d+)$", text, re.M)
        if not match or not int(match[1]):
            raise RuntimeError(f"Missing or zero @{key}[1] for write")
        stats[f"{key}[1]"] = int(match[1])
    block = text.partition("@write_lat_us:")[2].splitlines()
    bins = {}
    for line in block:
        if not line.strip():
            continue
        match = re.match(r"^\s*(\[.*?[\])])\s+(\d+)\s*\|", line)
        if not match:
            break
        bins[match[1]] = int(match[2])
    if not sum(bins.values()):
        raise RuntimeError("Empty @write_lat_us histogram, cannot infer latency")
    stats["write_lat_us"] = bins
    return stats


def collect(args: argparse.Namespace, command: list[str], reader: Path,
            out: Path) -> dict[str, Any]:
    bench.check_idle(args.interface)
    out.mkdir(parents=True, exist_ok=False)
    print(out, flush=True)
    env = os.environ.copy()
    env.pop(ab.KEY, None)
    env.setdefault("ROS_DOMAIN_ID", "96")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    tx, rx = out / "tx.csv", out / "rx.csv"
    log, trace = out / "bringup.log", out / "bpftrace.log"
    capture_log = out / "probe.log"
    meta = out / "meta.json"
    settings = dict(kernel=platform.release(), args=vars(args),
                    stress=ab.STRESS,
                    traced=bool(command), clock="CLOCK_MONOTONIC",
                    started=datetime.now().astimezone().isoformat(),
                    rmw=env.get("RMW_IMPLEMENTATION", "default"))
    children: list[ab.Child] = []
    tracer = None
    try:
        launch = bench.start([
            "ros2", "launch", "robostack_bringup", "bringup.launch.py",
            "use_rviz:=false", f"can_interface:={args.interface}", "enable_rt:=true",
            f"cm_cpu_core:={args.cm_cpu_core}",
            f"sim_cpu_core:={args.sim_cpu_core}",
            f"rt_priority:={args.rt_priority}",
        ], env | {ab.KEY: str(tx)}, log)
        children.append(launch)
        bench.wait_for_rpdo(args.interface, launch)
        tid, state = select_tid(log, args)
        settings.update(tid=tid, scheduler=state)
        meta.write_text(json.dumps(settings, default=str, indent=2))
        if not tx.is_file():
            raise RuntimeError(f"Missing TX. Check Phase 5 and {log}")
        stress = bench.start(ab.STRESS, env, out / "stress.log")
        children.append(stress)
        bench.delay_until(2.0, launch, stress)
        if command:
            # Retain the terminal's sudo timestamp but isolate group signals.
            with trace.open("wb") as stream:
                tracer = subprocess.Popen(
                    command + [str(tid), str(args.threshold_us)],
                    stdin=subprocess.DEVNULL, stdout=stream,
                    stderr=subprocess.STDOUT, process_group=0, env=env,
                )
            deadline = time.monotonic() + 15
            while True:
                bench.ensure_running(tracer, str(trace))
                output = trace.read_text(errors="replace")
                if ("Attaching" in output and
                        f"READY,{args.probe},{tid}," in output):
                    break
                if time.monotonic() > deadline:
                    raise TimeoutError(f"Probe not ready. See {trace}")
                bench.delay_until(0.1, launch, stress)
        bench.delay_until(1.0, launch, stress)
        if tracer:
            bench.ensure_running(tracer, str(trace))
        process = bench.start([
            str(reader), "--interface", args.interface, "--can-id", "0x101",
            "--rate", "500", "--samples", str(args.samples),
            "--warmup", str(args.warmup), "--out", str(rx),
        ], env, capture_log)
        children.append(process)
        deadline = time.monotonic() + 30 + (args.samples + args.warmup) / 250
        while process.poll() is None:
            if time.monotonic() > deadline:
                raise TimeoutError(str(capture_log))
            if tracer:
                bench.ensure_running(tracer, str(trace))
            bench.delay_until(0.1, launch, stress)
        if process.returncode:
            raise RuntimeError(capture_log.read_text())
        final_tid, final_state = select_tid(log, args)
        if final_tid != tid:
            raise RuntimeError("Control TID changed during capture")
        settings.update(scheduler_after=final_state)
        if tracer:
            bench.ensure_running(tracer, str(trace))
    finally:
        mask = signal.pthread_sigmask(signal.SIG_BLOCK,
                                      {signal.SIGINT, signal.SIGTERM})
        try:
            try:
                if tracer:
                    stop_trace(tracer)
            finally:
                ab.shutdown(children)
        finally:
            signal.pthread_sigmask(signal.SIG_SETMASK, mask)

    summary = json.loads(capture_log.read_text())
    match = re.search(
        r"RoboTrace written=(\d+) dropped_count=(\d+) io_error=0",
        log.read_text(errors="replace"),
    )
    with tx.open() as stream:
        rows = sum(1 for _ in stream) - 1
    if (not match or rows != int(match[1]) or rows < 2
            or summary["sample_count"] != args.samples):
        raise RuntimeError(f"Incomplete TX/RX capture. See {out}")
    settings.update(summary=summary, dropped_count=int(match[2]), tx_rows=rows)
    meta.write_text(json.dumps(settings, default=str, indent=2))
    if tracer:
        output = trace.read_text(errors="replace")
        hist = "@runq_lat_us" if args.probe == "sched" else "@write_lat_us"
        if (tracer.returncode != 0 or hist not in output
                or f"END,{args.probe},{tid}," not in output):
            raise RuntimeError(f"Missing histogram or clean END. See {trace}")
        if args.probe == "write":
            settings["write"] = write_stats(output)
            meta.write_text(json.dumps(settings, default=str, indent=2))
        subprocess.run([
            sys.executable, str(TOOLS / "analysis/correlate_timeline.py"),
            "--tx-csv", str(tx), "--rx-csv", str(rx), "--bpf-log", str(trace),
            "--out-md", str(out / "timeline.md"),
        ], check=True)
        if args.probe == "write":
            data = settings["write"]
            with (out / "timeline.md").open("a", encoding="utf-8") as stream:
                stream.write("\n## write / sendto 延迟（µs）\n\n")
                stream.write(f"@entries[1] = {data['entries[1]']}，"
                             f"@exits[1] = {data['exits[1]']}\n\n")
                stream.write("| @write_lat_us | 次数 |\n|---|---:|\n")
                for label, count in data["write_lat_us"].items():
                    stream.write(f"| {label} | {count} |\n")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="vcan0")
    parser.add_argument("--probe", choices=tuple(FIELDS), default="sched")
    parser.add_argument("--samples", type=int, default=100000)
    parser.add_argument("--warmup", type=int, default=1000)
    parser.add_argument("--threshold-us", type=int, default=500)
    parser.add_argument("--compare-overhead", action="store_true")
    parser.add_argument("--out-dir", type=Path, default=(
        TOOLS / "runs" / datetime.now().strftime("%Y%m%d_%H%M%S_%f_ebpf")
    ))
    parser.set_defaults(cm_cpu_core=1, sim_cpu_core=2, rt_priority=80)
    args = parser.parse_args()
    if (args.samples < 1 or args.warmup < 0
            or not 1 <= args.threshold_us <= 500):
        parser.error("samples >= 1, warmup >= 0, event threshold 1..500 us")
    args.out_dir = args.out_dir.resolve()
    if args.out_dir.exists():
        parser.error("Choose a new output directory")
    signal.signal(signal.SIGTERM, ab.interrupt)
    command = preflight(args.probe, args.threshold_us)
    bench.check_virtual_interface(args.interface)
    bench.executable("stress-ng")
    prefix = bench.checked(["ros2", "pkg", "prefix", "robostack_benchmark"])
    reader = Path(prefix) / "lib/robostack_benchmark/vcan_jitter_probe"
    if not os.access(reader, os.X_OK):
        parser.error("Source the workspace containing vcan_jitter_probe")
    if args.compare_overhead:
        base = collect(args, [], reader, args.out_dir / "baseline")
        traced = collect(args, command, reader, args.out_dir / "traced")
        print("|绝对抖动 μs|无追踪|有追踪|差值|\n|---|---:|---:|---:|")
        for name in ("p99", "p999"):
            key = f"{name}_jitter_us"
            label = "P99" if name == "p99" else "P99.9"
            print(f"|{label}|{base[key]:.3f}|{traced[key]:.3f}|"
                  f"{traced[key] - base[key]:+.3f}|")
    else:
        collect(args, command, reader, args.out_dir)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, subprocess.SubprocessError) as error:
        sys.exit(str(error))
