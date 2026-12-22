#!/usr/bin/env python3
"""Run isolated RT-Tuned A/B captures from a sourced RoboStack workspace."""

import argparse
import csv
import json
import os
import platform
import re
import signal
import subprocess
import sys
import time
from contextlib import suppress
from datetime import datetime
from pathlib import Path
from types import FrameType
from typing import Any

TOOLS = Path(__file__).resolve().parents[1]
ROOT = TOOLS.parents[1]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "src/robostack_benchmark/scripts"))
import run_jitter_benchmark as bench  # noqa: E402

STRESS = ["stress-ng", "--cpu", "4", "--vm", "1", "--vm-bytes", "128M",
          "--timeout", "0"]
KEY = "ROBOSTACK_TX_TRACE_PATH"
Child = subprocess.Popen[bytes]


def shutdown(children: list[Child]) -> None:
    for sig, grace in ((signal.SIGINT, 10), (signal.SIGTERM, 5)):
        for child in reversed(children):
            child.poll()
            with suppress(ProcessLookupError):
                os.killpg(child.pid, sig)
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline:
            for child in children:
                child.poll()
            if not any(bench.group_exists(c.pid) for c in children):
                return
            time.sleep(0.05)
    raise RuntimeError("Process group still present after SIGTERM")


def interrupt(signum: int, frame: FrameType | None) -> None:
    raise KeyboardInterrupt(f"signal {signum}")


def capture(args: argparse.Namespace, probe: Path, tag: str) -> dict[str, Any]:
    out = args.out_dir
    log = out / f"bringup_{tag}.log"
    tx = out / f"tx_{tag}.csv"
    rx = out / f"rx_{tag}.csv"
    probe_log = out / f"probe_{tag}.log"
    env = os.environ.copy()
    env.pop(KEY, None)
    env.setdefault("ROS_DOMAIN_ID", "96")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    traced = tag.endswith("B")
    launch_env = env | ({KEY: str(tx)} if traced else {})
    command = [
        "ros2", "launch", "robostack_bringup", "bringup.launch.py",
        "use_rviz:=false", "can_interface:=vcan0", "enable_rt:=true",
        f"cm_cpu_core:={args.cm_cpu_core}", f"sim_cpu_core:={args.sim_cpu_core}",
        f"rt_priority:={args.rt_priority}",
    ]
    bench.check_idle("vcan0")
    children: list[Child] = []
    signals = {signal.SIGINT, signal.SIGTERM}
    old_mask = signal.pthread_sigmask(signal.SIG_BLOCK, set())
    try:
        launch = bench.start(command, launch_env, log)
        children.append(launch)
        bench.wait_for_rpdo("vcan0", launch)
        scheduler = bench.inspect_mode(log, "rt_tuned", args)
        if traced and not tx.is_file():
            raise RuntimeError(f"No TX file. Check {log} and rebuild plugin")
        load = bench.start(STRESS, env, out / f"stress_{tag}.log")
        children.append(load)
        bench.delay_until(2.0, launch, load)
        reader = bench.start([
            str(probe), "--interface", "vcan0", "--can-id", "0x101",
            "--rate", "500", "--warmup", str(args.warmup),
            "--samples", str(args.samples), "--out", str(rx),
        ], env, probe_log)
        children.append(reader)
        deadline = time.monotonic() + 30 + (args.samples + args.warmup) / 250
        while reader.poll() is None:
            if time.monotonic() > deadline:
                raise TimeoutError(f"Probe timed out, see {probe_log}")
            bench.delay_until(0.1, launch, load)
        if reader.returncode:
            raise RuntimeError(probe_log.read_text())
        final = bench.inspect_mode(log, "rt_tuned", args)
    finally:
        signal.pthread_sigmask(signal.SIG_BLOCK, signals)
        try:
            shutdown(children)
        finally:
            signal.pthread_sigmask(signal.SIG_SETMASK, old_mask)

    summary = json.loads(probe_log.read_text())
    with rx.open(newline="") as stream:
        intervals = [float(r["dt_us"]) for r in csv.DictReader(stream)]
    if len(intervals) != args.samples or summary["sample_count"] != args.samples:
        raise RuntimeError("Incomplete capture")
    result = dict(tag=tag, scheduler=scheduler, scheduler_after=final,
                  long_count=sum(dt > 2500 for dt in intervals),
                  dropped_count=None, **summary)
    if traced:
        match = re.search(
            r"RoboTrace written=(\d+) dropped_count=(\d+) io_error=(\d+)",
            log.read_text(errors="replace"),
        )
        if not match or int(match[3]):
            raise RuntimeError(f"Missing clean TX close, see {log}")
        result["dropped_count"] = int(match[2])
        report = out / f"aligned_{tag}.json"
        with (out / f"aligned_{tag}.md").open("w") as table:
            subprocess.run([
                sys.executable, str(TOOLS / "analysis/align_tx_rx.py"),
                "--tx-csv", str(tx), "--rx-csv", str(rx),
                "--out-json", str(report),
            ], stdout=table, check=True)
        stats = json.loads(report.read_text())["summary"]
        if stats["tx_records"] != int(match[1]) or not stats["valid_pairs"]:
            raise RuntimeError("Inconsistent TX count or no valid pairs")
        result["alignment"] = stats
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=100000)
    parser.add_argument("--warmup", type=int, default=1000)
    parser.add_argument("--rounds", default="AB")
    parser.add_argument("--out-dir", type=Path, default=(
        TOOLS / "runs" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    ))
    parser.set_defaults(cm_cpu_core=1, sim_cpu_core=2, rt_priority=80)
    args = parser.parse_args()
    if not re.fullmatch(r"(AB|BA)(,(AB|BA))*", args.rounds):
        parser.error("Expected AB, BA or comma-separated pairs")
    if args.samples < 1 or args.warmup < 0:
        parser.error("Invalid capture length")
    if not {1, 2} <= os.sched_getaffinity(0):
        parser.error("RT-Tuned requires cores 1 and 2")
    signal.signal(signal.SIGTERM, interrupt)
    bench.check_virtual_interface("vcan0")
    bench.executable("stress-ng")
    prefix = Path(bench.checked(["ros2", "pkg", "prefix",
                                 "robostack_benchmark"]))
    probe = prefix / "lib/robostack_benchmark/vcan_jitter_probe"
    if not os.access(probe, os.X_OK):
        parser.error("Build and source the workspace first")
    args.out_dir = args.out_dir.resolve()
    args.out_dir.mkdir(parents=True, exist_ok=False)
    print(args.out_dir, flush=True)
    runs: list[dict[str, Any]] = []
    meta = dict(kernel=platform.release(), stress=STRESS, args=vars(args),
                version=bench.checked(["git", "-C", str(ROOT), "rev-parse",
                                       "HEAD"]),
                rmw=os.getenv("RMW_IMPLEMENTATION", "default"), runs=runs)
    for number, mode in enumerate(args.rounds.replace(",", ""), 1):
        tag = f"{number:02d}{mode}"
        print(f"Collecting {tag}", flush=True)
        runs.append(capture(args, probe, tag))
        (args.out_dir / "summary.json").write_text(
            json.dumps(meta, indent=2, default=str, ensure_ascii=False)
        )
    print("|轮次|P50 μs|P99 μs|P99.9 μs|Max μs|>2.5 ms|丢弃|")
    print("|---|---:|---:|---:|---:|---:|---:|")
    for run in runs:
        drops = run["dropped_count"]
        print("|{tag}|{p50_jitter_us:.3f}|{p99_jitter_us:.3f}|"
              "{p999_jitter_us:.3f}|{max_jitter_us:.3f}|{long_count}|"
              .format(**run) + f"{'-' if drops is None else drops}|")


if __name__ == "__main__":
    main()
