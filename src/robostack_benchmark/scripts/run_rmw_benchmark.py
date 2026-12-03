#!/usr/bin/env python3
"""Run the same local ROS 2 latency workload with two RMW implementations."""

import argparse
from contextlib import suppress
from dataclasses import dataclass
from datetime import datetime
import json
import os
from pathlib import Path
import platform
import secrets
import signal
import socket
import subprocess
import sys
import tempfile
import time
from typing import Any


MODES = (
    ("fastdds", "rmw_fastrtps_cpp"),
    ("zenoh", "rmw_zenoh_cpp"),
)
TICKS_PER_SECOND = os.sysconf("SC_CLK_TCK")
POLL_SECONDS = 0.2


class BenchmarkError(RuntimeError):
    """The benchmark could not complete as requested."""


@dataclass(frozen=True)
class ResourceSample:
    ticks: int
    rss_kib: int


def resources(pid: int) -> ResourceSample:
    root = Path("/proc") / str(pid)
    fields = (root / "stat").read_text().rpartition(") ")[2].split()
    ticks = int(fields[11]) + int(fields[12])
    for line in (root / "status").read_text().splitlines():
        if line.startswith("VmRSS:"):
            return ResourceSample(ticks, int(line.split()[1]))
    raise ProcessLookupError(f"RSS is unavailable for PID {pid}")


def aggregate(
    samples: list[tuple[float, dict[str, ResourceSample]]],
    members: list[str],
) -> dict[str, float | int]:
    start, first = samples[0]
    end, last = samples[-1]
    seconds = end - start
    ticks = sum(last[name].ticks - first[name].ticks for name in members)
    return {
        "mean_cpu_pct": 100.0 * ticks / TICKS_PER_SECOND / seconds,
        "peak_rss_kib": max(sum(point[name].rss_kib for name in members)
                            for _, point in samples),
    }


def group_exists(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    return True


def cleanup(children: list[subprocess.Popen[bytes]]) -> None:
    for sig, grace in ((signal.SIGINT, 3.0), (signal.SIGTERM, 1.0),
                       (signal.SIGKILL, 1.0)):
        for child in reversed(children):
            with suppress(ProcessLookupError):
                os.killpg(child.pid, sig)
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline:
            for child in children:
                child.poll()
            if not any(group_exists(child.pid) for child in children):
                return
            time.sleep(0.04)
    raise BenchmarkError("a benchmark process group could not be cleaned up")


def start(
    argv: list[str], env: dict[str, str], log: Path,
    children: list[subprocess.Popen[bytes]],
) -> subprocess.Popen[bytes]:
    with log.open("wb") as stream:
        proc = subprocess.Popen(
            argv, env=env, start_new_session=True, stdin=subprocess.DEVNULL,
            stdout=stream, stderr=subprocess.STDOUT,
        )
    children.append(proc)
    return proc


def package_prefix(package: str) -> Path:
    result = subprocess.run(
        ["ros2", "pkg", "prefix", package], text=True,
        capture_output=True, timeout=8,
    )
    if result.returncode != 0:
        package_deb = "ros-jazzy-" + package.replace("_", "-")
        raise BenchmarkError(
            f"{package} unavailable. Install with: sudo apt install "
            f"{package_deb}. Source the Jazzy and workspace setup files."
        )
    return Path(result.stdout.strip())


def ephemeral_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def router_pid(wrapper: int) -> int:
    queue = [wrapper]
    while queue:
        pid = queue.pop()
        root = Path("/proc") / str(pid)
        try:
            if (root / "exe").resolve(strict=True).name == "rmw_zenohd":
                return pid
            child_list = root / "task" / str(pid) / "children"
            queue.extend(int(value) for value in
                         child_list.read_text().split())
        except FileNotFoundError:
            continue
    raise BenchmarkError("could not identify the rmw_zenohd process")


def node_env(implementation: str, domain: int) -> dict[str, str]:
    env = os.environ.copy()
    for name in (
        "ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY",
        "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE",
        "RMW_FASTRTPS_USE_QOS_FROM_XML", "ZENOH_CONFIG_OVERRIDE",
        "ZENOH_ROUTER_CONFIG_URI", "ZENOH_SESSION_CONFIG_URI",
    ):
        env.pop(name, None)
    env["RMW_IMPLEMENTATION"] = implementation
    env["ROS_DOMAIN_ID"] = str(domain)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    return env


def read_summary(path: Path) -> dict[str, Any]:
    text = path.read_text(errors="replace")
    for line in reversed(text.splitlines()):
        if line.startswith('{"sample_count":'):
            return json.loads(line)
    raise BenchmarkError(f"subscriber produced no summary\n{text[-3000:]}")


def run_case(
    prefix: Path, mode: str, implementation: str, payload: int, domain: int,
    args: argparse.Namespace, case: dict[str, Any],
) -> None:
    with tempfile.TemporaryDirectory(prefix=f"rmw-{mode}-",
                                     dir=args.out_dir) as scratch:
        work = Path(scratch)
        logs = {key: work / f"{key}.log" for key in ("pub", "sub", "router")}
        children: list[subprocess.Popen[bytes]] = []
        env = node_env(implementation, domain)
        pids: dict[str, int] = {}
        timer = time.monotonic
        try:
            if mode == "zenoh":
                port = ephemeral_port()
                endpoint = f"tcp/127.0.0.1:{port}"
                router_env = env.copy()
                router_env["ZENOH_CONFIG_OVERRIDE"] = (
                    f"listen/endpoints={json.dumps([endpoint])};"
                    "scouting/multicast/enabled=false"
                )
                router = start(
                    ["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"],
                    router_env, logs["router"], children,
                )
                time.sleep(1)
                if router.poll() is not None:
                    raise BenchmarkError("rmw_zenohd exited during startup")
                pids["router"] = router_pid(router.pid)
                env["ZENOH_CONFIG_OVERRIDE"] = (
                    f"connect/endpoints={json.dumps([endpoint])};"
                    "scouting/multicast/enabled=false"
                )
                case["router_endpoint"] = endpoint

            csv_path = work / "latency.csv"
            subscriber = start(
                [str(prefix / "rmw_sub_node"), "--ros-args",
                 "-p", f"warmup:={args.warmup}",
                 "-p", f"samples:={args.samples}",
                 "-p", f"out_csv:={csv_path}"],
                env, logs["sub"], children,
            )
            pids["sub"] = subscriber.pid
            time.sleep(0.5)
            if subscriber.poll() is not None:
                raise BenchmarkError("subscriber exited before publishing")
            total = args.warmup + args.samples + max(20, args.samples // 10)
            publisher = start(
                [str(prefix / "rmw_pub_node"), "--ros-args",
                 "-p", f"payload_bytes:={payload}",
                 "-p", f"rate_hz:={args.rate}",
                 "-p", f"total_messages:={total}"],
                env, logs["pub"], children,
            )
            pids["pub"] = publisher.pid
            samples: list[tuple[float, dict[str, ResourceSample]]] = []
            expiry = timer() + total / args.rate + 20
            while subscriber.poll() is None:
                if timer() >= expiry:
                    raise BenchmarkError("latency probe timed out")
                if publisher.poll() not in (None, 0):
                    raise BenchmarkError("publisher exited unsuccessfully")
                try:
                    snapshot = {name: resources(pid)
                                for name, pid in pids.items()}
                    samples.append((timer(), snapshot))
                except (FileNotFoundError, ProcessLookupError):
                    if "router" in pids and not Path(
                        f"/proc/{pids['router']}/stat"
                    ).exists():
                        raise BenchmarkError("Zenoh router died")
                time.sleep(POLL_SECONDS)

            if subscriber.returncode != 0:
                raise BenchmarkError("subscriber exited unsuccessfully")
            summary = read_summary(logs["sub"])
            if summary["sample_count"] != args.samples or len(samples) < 2:
                raise BenchmarkError("incomplete latency or resource samples")
            roles = ["pub", "sub"]
            case.update({
                "latency": summary,
                "resource_snapshots": len(samples),
                "resource_span_sec": samples[-1][0] - samples[0][0],
                "resources": {
                    "per_process": {
                        name: aggregate(samples, [name]) for name in pids
                    },
                    "pub_sub": aggregate(samples, roles),
                    "total": aggregate(samples, list(pids)),
                },
            })
            final = args.out_dir / f"rmw_{mode}_{payload}B.csv"
            csv_path.replace(final)
            case["csv"] = final.name
        finally:
            try:
                cleanup(children)
            finally:
                if "csv" not in case:
                    case["log_tails"] = {
                        name: path.read_text(errors="replace")[-3500:]
                        for name, path in logs.items() if path.exists()
                    }


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--payloads", default="64,4096,65536")
    parser.add_argument("--rate", type=int, default=200)
    parser.add_argument("--samples", type=int, default=5000)
    parser.add_argument("--warmup", type=int, default=500)
    parser.add_argument(
        "--out-dir", type=Path, default=Path("docs/benchmarks")
    )
    args = parser.parse_args()
    try:
        args.payloads = [int(value) for value in args.payloads.split(",")]
    except ValueError:
        parser.error("--payloads expects comma-separated integer byte counts")
    if (not args.payloads or any(value < 16 for value in args.payloads)
            or len(set(args.payloads)) != len(args.payloads)
            or len(args.payloads) > 25):
        parser.error("request up to 25 distinct payload sizes of at least 16B")
    if (not 0 < args.rate <= 1_000_000_000 or args.samples < 1
            or args.warmup < 0):
        parser.error("invalid rate, samples, or warmup value")
    return args


def main() -> int:
    args = arguments()
    args.out_dir = args.out_dir.resolve()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    meta: dict[str, Any] = {
        "timestamp": datetime.now().astimezone().isoformat(timespec="seconds"),
        "kernel": platform.release(),
        "online_cpus": os.cpu_count(),
        "allowed_cpus": sorted(os.sched_getaffinity(0)),
        "ros_distro": os.environ.get("ROS_DISTRO"),
        "rate_hz": args.rate,
        "samples": args.samples,
        "warmup": args.warmup,
        "poll_seconds": POLL_SECONDS,
        "qos": {"depth": 10, "reliability": "reliable",
                "durability": "volatile"},
        "cases": [],
    }
    status = 0
    try:
        for _, implementation in MODES:
            package_prefix(implementation)
        if not (package_prefix("rmw_zenoh_cpp")
                / "lib/rmw_zenoh_cpp/rmw_zenohd").is_file():
            raise BenchmarkError("missing rmw_zenohd executable")
        prefix = (package_prefix("robostack_benchmark")
                  / "lib/robostack_benchmark")
        domain = 40 + secrets.randbelow(110)
        for mode, implementation in MODES:
            for payload in args.payloads:
                case = {
                    "mode": mode, "rmw": implementation,
                    "payload_bytes": payload,
                    "domain_id": domain,
                }
                meta["cases"].append(case)
                print(f"{mode} {payload}B: domain={domain}", flush=True)
                run_case(
                    prefix, mode, implementation, payload, domain, args, case
                )
                print(json.dumps(case["latency"]), flush=True)
                domain += 1
    except KeyboardInterrupt:
        meta["error"] = "interrupted"
        status = 130
    except (BenchmarkError, OSError, ValueError,
            subprocess.SubprocessError) as error:
        meta["error"] = str(error)
        print(f"RMW benchmark failed: {error}", file=sys.stderr)
        status = 1
    finally:
        (args.out_dir / "rmw_meta.json").write_text(
            json.dumps(meta, indent=2) + "\n", encoding="utf-8"
        )
    return status


if __name__ == "__main__":
    sys.exit(main())
