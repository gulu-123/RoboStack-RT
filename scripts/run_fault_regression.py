#!/usr/bin/env python3
"""Run a closed-loop fault regression on an idle Linux virtual CAN bus."""

import argparse
from contextlib import suppress
import csv
from dataclasses import dataclass
from datetime import datetime
import errno
import json
import math
import os
from pathlib import Path
import platform
import shutil
import signal
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import time
from typing import Any, Iterator, Optional
import zlib


WORKSPACE = Path(__file__).resolve().parents[1]
CANFD = struct.Struct("<IBBBB64s")
COMMAND = struct.Struct("<IffB")
FEEDBACK = struct.Struct("<IffffB3x")
U32 = struct.Struct("<I")
TIMESPEC = struct.Struct("@ll")
SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
SO_RXQ_OVFL = getattr(socket, "SO_RXQ_OVFL", 40)
NS_PER_MS = 1_000_000
FAULTS = ("frame_drop", "crc_error", "link_down")
KERNEL_FAULTS = FAULTS + ("kernel_delay_spike", "tx_backpressure_enobufs")
FIELDS = (
    "round", "fault_type", "estop_latency_ms", "saw_disable_handshake",
    "recovery_latency_ms", "passed", "notes",
)
LINK_ERRORS = {errno.ENETDOWN, errno.ENETUNREACH, errno.ENODEV}


@dataclass
class Result:
    round: int
    fault_type: str
    estop_latency_ms: Optional[float] = None
    saw_disable_handshake: bool = False
    recovery_latency_ms: Optional[float] = None
    passed: bool = False
    notes: str = "not run"


@dataclass(frozen=True)
class CommandFrame:
    at_ns: int
    left: float
    right: float
    word: int

    @property
    def moving(self) -> bool:
        return (
            self.word == 1 and abs(self.left) > 0.1 and abs(self.right) > 0.1
        )

    @property
    def estop(self) -> bool:
        return self.word == 2 and self.left == self.right == 0.0


class RegressionError(RuntimeError):
    """The preconditions or acceptance criteria were not met."""


class Link:
    def __init__(self, interface: str) -> None:
        ip = shutil.which("ip")
        if ip is None:
            raise RegressionError("Linux iproute2 (ip) is required")
        self.interface = interface
        self.ip = ip
        self.prefix = [] if os.geteuid() == 0 else ["sudo", "-n"]
        info = self.inspect()
        self.kind = info.get("linkinfo", {}).get("info_kind")
        if self.kind not in ("vcan", "wbcan"):
            raise RegressionError(
                f"{interface} must be a virtual CAN interface"
            )
        if info.get("mtu") != 72 or "UP" not in info.get("flags", ()):
            raise RegressionError(
                f"{interface} must be UP with MTU 72"
            )
        self.index = info["ifindex"]

    def control(self, name: str, value: int) -> None:
        path = Path("/sys/kernel/debug/wbcan") / self.interface / name
        result = subprocess.run(
            [*self.prefix, "tee", str(path)], input=f"{value}\n",
            capture_output=True, text=True, timeout=3,
        )
        if result.returncode:
            raise RegressionError(f"{name}: {result.stderr.strip()}")

    def inspect(self) -> dict[str, Any]:
        result = subprocess.run(
            [self.ip, "-details", "-json", "link", "show", "dev",
             self.interface],
            capture_output=True, text=True, timeout=3,
        )
        if result.returncode != 0:
            raise RegressionError(result.stderr.strip())
        entries = json.loads(result.stdout)
        if len(entries) != 1:
            raise RegressionError(f"cannot identify {self.interface}")
        return entries[0]

    def set(self, state: str) -> None:
        try:
            result = subprocess.run(
                [*self.prefix, self.ip, "link", "set", "dev",
                 self.interface, state],
                capture_output=True, text=True, timeout=3,
            )
        except FileNotFoundError as exc:
            raise RegressionError("sudo is required for link changes") from exc
        if result.returncode != 0:
            raise RegressionError(
                f"cannot set {self.interface} {state}: "
                f"{result.stderr.strip()}; authenticate with sudo -v"
            )

    def verify(self, up: bool) -> None:
        info = self.inspect()
        same = info["ifindex"] == self.index
        if not same or ("UP" in info["flags"]) != up:
            raise RegressionError(f"unexpected link state on {self.interface}")


class Bus:
    def __init__(self, sock: socket.socket, interface: str) -> None:
        self.sock = sock
        self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, SO_RXQ_OVFL, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 512 * 1024)
        self.sock.bind((interface,))
        self.sock.settimeout(0.005)

    def packets(self, deadline: float) -> Iterator[tuple[int, bytes]]:
        size = socket.CMSG_SPACE(TIMESPEC.size) + socket.CMSG_SPACE(U32.size)
        while time.monotonic() < deadline:
            try:
                frame, ancillary, flags, _ = self.sock.recvmsg(
                    CANFD.size, size
                )
            except (TimeoutError, BlockingIOError):
                continue
            except OSError as exc:
                if exc.errno not in LINK_ERRORS:
                    raise
                time.sleep(0.001)
                continue
            if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                raise RegressionError("SocketCAN receive data was truncated")
            at_ns = None
            for level, kind, data in ancillary:
                if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS:
                    sec, nsec = TIMESPEC.unpack(data)
                    at_ns = sec * 1_000_000_000 + nsec
                elif level == socket.SOL_SOCKET and kind == SO_RXQ_OVFL:
                    if U32.unpack(data)[0]:
                        raise RegressionError("SocketCAN probe dropped frames")
            if at_ns is None:
                raise RegressionError("missing kernel receive timestamp")
            yield at_ns, frame

    def commands(self, deadline: float) -> Iterator[CommandFrame]:
        for at_ns, frame in self.packets(deadline):
            if U32.unpack_from(frame)[0] != 0x101:
                continue
            if len(frame) != CANFD.size or frame[4] != 20:
                raise RegressionError("0x101 is not a 20-byte CAN FD frame")
            data = frame[8:28]
            _, left, right, word = COMMAND.unpack_from(data)
            if (zlib.crc32(data[:16]) != U32.unpack_from(data, 16)[0]
                    or word not in (0, 1, 2)
                    or not math.isfinite(left) or not math.isfinite(right)):
                raise RegressionError("invalid RPDO_CMD observed")
            yield CommandFrame(at_ns, left, right, word)

    def require_enobufs(self) -> None:
        # Fill the paused FIFO before it can buffer a recovery streak of TPDOs.
        probe = CANFD.pack(0x555, 1, 4, 0, 0, b"\0")
        for _ in range(128):
            try:
                self.sock.send(probe, socket.MSG_DONTWAIT)
            except OSError as exc:
                if exc.errno == errno.ENOBUFS:
                    return
                raise
        raise RegressionError("no ENOBUFS; check tc qdisc and tx_pause")

    def inject_crc(self) -> None:
        start = time.monotonic()
        for index in range(4):
            data = FEEDBACK.pack(index + 1, 1.0, 2.0, 3.0, 4.0, 1)
            crc = zlib.crc32(data) ^ 0x01000000
            data += U32.pack(crc) + bytes(4)
            wire = CANFD.pack(0x201, 32, 0x04, 0, 0, data)
            if self.sock.send(wire) != CANFD.size:
                raise RegressionError("short SocketCAN write")
            if index < 3:
                time.sleep(max(0.0, start + (index + 1) * 0.002
                               - time.monotonic()))


class Processes:
    def __init__(self, log_dir: Path, env: dict[str, str]) -> None:
        self.log_dir = log_dir
        self.env = env
        self.children: dict[str, subprocess.Popen[bytes]] = {}

    def start(self, name: str, argv: list[str]) -> subprocess.Popen[bytes]:
        with (self.log_dir / f"{name}.log").open("wb") as log:
            child = subprocess.Popen(
                argv, cwd=WORKSPACE, env=self.env, start_new_session=True,
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            )
        self.children[name] = child
        return child

    def check(self) -> None:
        for name, child in self.children.items():
            if child.poll() is not None:
                raise RegressionError(f"{name} exited with {child.returncode}")

    def close(self) -> None:
        for sig, grace in ((signal.SIGINT, 4.0), (signal.SIGTERM, 1.0),
                           (signal.SIGKILL, 1.0)):
            for child in reversed(list(self.children.values())):
                with suppress(ProcessLookupError):
                    os.killpg(child.pid, signal.SIGCONT)
                    os.killpg(child.pid, sig)
            deadline = time.monotonic() + grace
            for child in self.children.values():
                with suppress(subprocess.TimeoutExpired):
                    child.wait(timeout=max(0.0, deadline - time.monotonic()))
            if not any(group_exists(c.pid) for c in self.children.values()):
                return
        raise RegressionError("a test process group could not be cleaned up")

    def tails(self) -> dict[str, str]:
        logs = {}
        for name in self.children:
            with (self.log_dir / f"{name}.log").open("rb") as stream:
                stream.seek(max(0, os.fstat(stream.fileno()).st_size - 3500))
                logs[name] = stream.read().decode(errors="replace")
        return logs


def group_exists(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    return True


def freeze(process: subprocess.Popen[bytes]) -> None:
    os.kill(process.pid, signal.SIGSTOP)
    deadline = time.monotonic() + 0.2
    while time.monotonic() < deadline:
        pid, status = os.waitpid(process.pid, os.WNOHANG | os.WUNTRACED)
        if pid:
            if os.WIFSTOPPED(status):
                return
            process.returncode = os.waitstatus_to_exitcode(status)
            raise RegressionError("simulator exited before being frozen")
        time.sleep(0.0005)
    raise RegressionError("simulator did not stop")


def ensure_ready(bus: Bus, processes: Processes, seconds: float) -> None:
    consecutive = 0
    for command in bus.commands(time.monotonic() + seconds):
        consecutive = consecutive + 1 if command.moving else 0
        if consecutive == 5:
            processes.check()
            return
    processes.check()
    raise RegressionError("five consecutive nonzero Enable frames not seen")


def require_estop(
    bus: Bus, row: Result, start: int, deadline: float, limit: float,
    first_only: bool = False,
) -> None:
    for command in bus.commands(deadline):
        if command.at_ns < start:
            continue
        if command.estop:
            row.estop_latency_ms = (command.at_ns - start) / NS_PER_MS
            if row.estop_latency_ms > limit:
                raise RegressionError("EStop exceeded the configured limit")
            return
        if first_only or command.word == 2:
            raise RegressionError("expected zero-speed EStop, got "
                                  f"{command.word}, {command.left:g}, "
                                  f"{command.right:g}")
    raise RegressionError("zero-speed EStop not seen before the deadline")


def observe_recovery(
    bus: Bus, row: Result, clear: int, deadline: float, limit: float,
) -> None:
    for command in bus.commands(deadline):
        if command.at_ns < clear:
            continue
        if command.word == 0:
            if command.left != 0.0 or command.right != 0.0:
                raise RegressionError("Disable carried a nonzero command")
            row.saw_disable_handshake = True
        if command.moving:
            row.recovery_latency_ms = (command.at_ns - clear) / NS_PER_MS
            if row.recovery_latency_ms > limit:
                raise RegressionError("recovery exceeded the configured limit")
            return
    raise RegressionError("nonzero Enable not seen after fault clearance")


def kernel_fault(
    row: Result, bus: Bus, link: Link, args: argparse.Namespace,
) -> int:
    if row.fault_type == "tx_backpressure_enobufs":
        link.control("tx_pause", 1)
        bus.require_enobufs()
        time.sleep(0.065)  # Let both 50 ms watchdogs expire while TX is paused.
        clear = time.time_ns()
        link.control("tx_pause", 0)
        require_estop(bus, row, clear, time.monotonic() + args.estop_limit_ms / 1000,
                      args.estop_limit_ms)
        return clear

    link.control("filter_can_id", 0x201)
    name, value = {
        "frame_drop": ("drop_next_n", 100),
        "crc_error": ("corrupt_next_n", 3),
        "kernel_delay_spike": ("delay_us", 60000),
    }[row.fault_type]
    link.control(name, value)
    started = time.time_ns()
    link.control("enable", 1)
    require_estop(bus, row, started, time.monotonic() + args.estop_limit_ms / 1000,
                  args.estop_limit_ms)
    # Discard in-flight delayed feedback before allowing fresh TPDOs.
    clear = time.time_ns()
    link.control("reset", 1)
    return clear


def run_round(
    row: Result, bus: Bus, link: Link, simulator: subprocess.Popen[bytes],
    processes: Processes, args: argparse.Namespace,
) -> None:
    ensure_ready(bus, processes, 2)
    if row.fault_type == "link_down":
        try:
            link.set("down")
            down = time.time_ns()
            link.verify(False)
            for stamp, _ in bus.packets(time.monotonic() + 0.2):
                if stamp >= down:
                    raise RegressionError("CAN traffic observed during DOWN")
        finally:
            # Keep the receive queue from the moment UP begins.
            clear = time.time_ns()
            recovery_deadline = (
                time.monotonic() + args.recovery_limit_ms / 1000
            )
            link.set("up")
        require_estop(bus, row, clear, recovery_deadline,
                      args.recovery_limit_ms, first_only=True)
        link.verify(True)
    elif args.backend == "wbcan":
        clear = kernel_fault(row, bus, link, args)
        recovery_deadline = time.monotonic() + args.recovery_limit_ms / 1000
    else:
        try:
            started = time.time_ns()
            deadline = time.monotonic() + args.estop_limit_ms / 1000
            freeze(simulator)
            if row.fault_type == "crc_error":
                started = time.time_ns()
                deadline = time.monotonic() + args.estop_limit_ms / 1000
                bus.inject_crc()
            require_estop(bus, row, started, deadline, args.estop_limit_ms)
        finally:
            clear = time.time_ns()
            recovery_deadline = (
                time.monotonic() + args.recovery_limit_ms / 1000
            )
            with suppress(ProcessLookupError):
                os.kill(simulator.pid, signal.SIGCONT)
    observe_recovery(
        bus, row, clear, recovery_deadline, args.recovery_limit_ms
    )
    if args.backend == "wbcan" and not row.saw_disable_handshake:
        raise RegressionError("missing recovery Disable")
    processes.check()
    row.passed = True
    row.notes = (
        "no traffic during DOWN; latency measured from UP request"
        if row.fault_type == "link_down" else
        "ENOBUFS observed; EStop timed from TX resume request"
        if row.fault_type == "tx_backpressure_enobufs" else
        "zero-speed EStop observed"
    )


def start_stack(
    processes: Processes, interface: str,
) -> subprocess.Popen[bytes]:
    candidates = [WORKSPACE / "install" / prefix / "lib" /
                  "robostack_motor_sim" / "robostack_motor_sim"
                  for prefix in ("robostack_motor_sim", "")]
    simulator = next((p for p in candidates if os.access(p, os.X_OK)), None)
    if simulator is None or shutil.which("ros2") is None:
        raise RegressionError(
            "build the workspace and source install/setup.bash"
        )
    child = processes.start(
        "simulator",
        [str(simulator), "--interface", interface, "--rate", "500"],
    )
    processes.start(
        "bringup", ["ros2", "launch", "robostack_bringup", "bringup.launch.py",
                    "launch_sim:=false", "use_rviz:=false",
                    f"can_interface:={interface}"],
    )
    processes.start(
        "publisher", ["ros2", "topic", "pub", "--rate", "20",
                      "/diff_drive_controller/cmd_vel",
                      "geometry_msgs/msg/TwistStamped",
                      "{header: auto, twist: {linear: {x: 0.3}}}"],
    )
    return child


def duration(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("expected a finite positive value")
    return number


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="vcan0")
    parser.add_argument("--backend", choices=("auto", "userspace", "wbcan"),
                        default="auto")
    parser.add_argument("--rounds", type=int, default=20)
    parser.add_argument(
        "--csv-out", type=Path,
        default=WORKSPACE / "docs/fault_regression_results.csv",
    )
    parser.add_argument("--report-out", type=Path,
                        default=WORKSPACE / "docs/fault_regression_report.md")
    parser.add_argument("--estop-limit-ms", type=duration, default=100.0)
    parser.add_argument("--recovery-limit-ms", type=duration, default=1000.0)
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds must be positive")
    if args.csv_out.resolve() == args.report_out.resolve():
        parser.error("CSV and Markdown must use different paths")
    return args


def ms(value: Optional[float]) -> str:
    return "" if value is None else f"{value:.3f}"


def table_cell(value: str) -> str:
    return " ".join(value.replace("|", r"\|").split())


def latency_summary(values: list[Optional[float]]) -> str:
    measured = [value for value in values if value is not None]
    if not measured:
        return "—"
    return f"{statistics.mean(measured):.3f} / {max(measured):.3f}"


def write_reports(
    rows: list[Result], args: argparse.Namespace, env: dict[str, str],
    issues: list[str], logs: dict[str, str],
) -> None:
    for path in (args.csv_out, args.report_out):
        path.parent.mkdir(parents=True, exist_ok=True)
    with args.csv_out.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        for row in rows:
            writer.writerow([
                row.round, row.fault_type, ms(row.estop_latency_ms),
                str(row.saw_disable_handshake).lower(),
                ms(row.recovery_latency_ms), str(row.passed).lower(),
                row.notes,
            ])

    passed = sum(row.passed for row in rows)
    lines = [
        "# RoboStack-RT fault regression", "",
        f"- Time: {datetime.now().astimezone().isoformat(timespec='seconds')}",
        f"- Kernel: {platform.release()} ({platform.machine()})",
        f"- Python: {platform.python_version()}",
        f"- ROS distro: {env.get('ROS_DISTRO', 'unset')}",
        f"- ROS domain: {env.get('ROS_DOMAIN_ID', '0')}",
        f"- RMW: {env.get('RMW_IMPLEMENTATION', 'default')}",
        f"- Backend: {args.backend}",
        f"- Interface: {args.interface} / CAN FD MTU 72",
        f"- Pass rate: {passed}/{len(rows)} ({passed / len(rows):.1%})",
        f"- Limits: EStop {args.estop_limit_ms:g} ms, "
        f"recovery {args.recovery_limit_ms:g} ms",
        "",
        "Timing starts at userspace requests and ends at kernel CAN RX timestamps. "
        "For backpressure, EStop latency starts at the TX resume request. "
        "For link-down rounds, "
        "EStop latency is measured from the UP request. The first RPDO "
        "after UP must be EStop and the DOWN interval must be silent.",
        "", "## Summary", "",
        "| Fault | Passed | EStop mean/max (ms) | Recovery mean/max (ms) |",
        "| --- | ---: | ---: | ---: |",
    ]
    for fault in dict.fromkeys(row.fault_type for row in rows):
        group = [row for row in rows if row.fault_type == fault]
        e = latency_summary([row.estop_latency_ms for row in group])
        r = latency_summary([row.recovery_latency_ms for row in group])
        count = sum(row.passed for row in group)
        lines.append(f"| {fault} | {count}/{len(group)} | {e} | {r} |")
    lines += [
        "", "## Rounds", "",
        "| Round | Fault | EStop ms | Disable | Recovery ms | Pass | Notes |",
        "| ---: | --- | ---: | --- | ---: | --- | --- |",
    ]
    for row in rows:
        lines.append(
            f"| {row.round} | {row.fault_type} | {ms(row.estop_latency_ms)} | "
            f"{row.saw_disable_handshake} | {ms(row.recovery_latency_ms)} | "
            f"{row.passed} | {table_cell(row.notes)} |"
        )
    if issues:
        lines += ["", "## Run errors", "", *[f"- {item}" for item in issues]]
    if logs and (issues or passed != len(rows)):
        lines += ["", "## Process log tails"]
        for name, log in logs.items():
            lines += ["", f"### {name}", "", "    " +
                      "\n    ".join(log.splitlines())]
    args.report_out.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    args = arguments()
    try:
        link = Link(args.interface)
    except (RegressionError, OSError, subprocess.SubprocessError) as exc:
        print(exc, file=sys.stderr)
        return 1
    if args.backend == "auto":
        args.backend = "wbcan" if link.kind == "wbcan" else "userspace"
    if args.backend == "wbcan" and link.kind != "wbcan":
        print("--backend wbcan requires a wbcan device", file=sys.stderr)
        return 1
    faults = KERNEL_FAULTS if args.backend == "wbcan" else FAULTS
    rows = [Result(index + 1, faults[index % len(faults)])
            for index in range(args.rounds)]
    env = os.environ.copy()
    env.setdefault("ROS_DOMAIN_ID", "95")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    issues: list[str] = []
    interrupted = False
    with tempfile.TemporaryDirectory(prefix="robostack-fault-") as scratch:
        processes = Processes(Path(scratch), env)
        permitted = False
        try:
            with socket.socket(socket.AF_CAN, socket.SOCK_RAW,
                               socket.CAN_RAW) as sock:
                bus = Bus(sock, args.interface)
                idle = next(bus.packets(time.monotonic() + 0.15), None)
                if idle is not None:
                    raise RegressionError("virtual bus already has traffic")
                link.set("up")
                permitted = True
                if args.backend == "wbcan":
                    link.control("reset", 1)
                simulator = start_stack(processes, args.interface)
                ensure_ready(bus, processes, 15)
                for row in rows:
                    try:
                        run_round(row, bus, link, simulator, processes, args)
                    except (RegressionError, OSError,
                            subprocess.SubprocessError) as exc:
                        row.notes = str(exc)
                    except KeyboardInterrupt:
                        row.notes = "interrupted"
                        raise
                    finally:
                        if args.backend == "wbcan":
                            link.control("reset", 1)
                    print(f"{row.round:02d}/{args.rounds} {row.fault_type}: "
                          f"{'PASS' if row.passed else 'FAIL'} - {row.notes}",
                          flush=True)
                    processes.check()
        except KeyboardInterrupt:
            issues.append("interrupted")
            interrupted = True
        except (RegressionError, OSError, subprocess.SubprocessError) as exc:
            issues.append(str(exc))
        finally:
            try:
                processes.close()
            except (RegressionError, OSError) as exc:
                issues.append(f"process cleanup: {exc}")
            finally:
                if permitted:
                    try:
                        link.set("up")
                        link.verify(True)
                    except (RegressionError, OSError,
                            subprocess.SubprocessError) as exc:
                        issues.append(f"link restoration: {exc}")
        try:
            write_reports(rows, args, env, issues, processes.tails())
        except OSError as exc:
            print(f"cannot write results: {exc}", file=sys.stderr)
            return 1
    for issue in issues:
        print(issue, file=sys.stderr)
    print(f"CSV: {args.csv_out}\nReport: {args.report_out}")
    return 130 if interrupted else int(bool(issues) or not all(
        row.passed for row in rows
    ))


if __name__ == "__main__":
    sys.exit(main())
