#!/usr/bin/env python3
"""Run a 12 s lead-in, inject a watchdog fault, collect and replay."""

import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Iterator

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/mujoco_sim"))
from run_demo import check_bus, stop_group
from mujoco_motor_sim import simulate, interrupted
from generate_report import generate, read_can, timing
from replay_mujoco import replay
import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped


@contextmanager
def child(command: list[str], log: Path) -> Iterator[subprocess.Popen[bytes]]:
    with log.open("wb") as output:
        proc = subprocess.Popen(
            command,
            stdin=subprocess.DEVNULL,
            stdout=output,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            yield proc
        finally:
            stop_group(proc)


def verify_bag(folder: Path, trigger: int) -> None:
    import rosbag2_py as bag

    reader = bag.SequentialReader()
    reader.open(
        bag.StorageOptions(uri=str(folder / "rosbag"), storage_id="mcap"),
        bag.ConverterOptions("cdr", "cdr"),
    )
    spans: dict[str, list[int]] = {
        "/joint_states": [],
        "/diff_drive_controller/cmd_vel": [],
    }
    while reader.has_next():
        name, _, stamp = reader.read_next()
        if name in spans:
            spans[name].append(stamp - trigger)
    for name, times in spans.items():
        if not times or times[0] > -9_900_000_000 or times[-1] < 4_900_000_000:
            raise RuntimeError(f"Incomplete ROS coverage: {name}")
        print(
            f"{name}: {len(times)} messages, {times[0]/1e9:+.4f}..{times[-1]/1e9:+.4f} s",
            flush=True,
        )


def run(folder: Path, interface: str) -> Path:
    prefix = subprocess.check_output(
        ["ros2", "pkg", "prefix", "robostack_blackbox"], text=True
    ).strip()
    recorder = Path(prefix) / "lib/robostack_blackbox/blackbox_node"
    bb_log = folder / "blackbox.log"
    launch_log = folder / "bringup.log"
    cmd = [
        str(recorder),
        "--ros-args",
        "-p",
        f"interface:={interface}",
        "-p",
        f"output_dir:={folder}",
    ]
    launch = [
        "ros2",
        "launch",
        "robostack_bringup",
        "bringup.launch.py",
        "launch_sim:=false",
        "enable_rt:=true",
        "use_rviz:=false",
        f"can_interface:={interface}",
    ]
    with child(cmd, bb_log) as box:
        deadline = time.monotonic() + 12
        while "Blackbox armed" not in bb_log.read_text(errors="replace"):
            if box.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(bb_log.read_text(errors="replace"))
            time.sleep(0.1)
        if os.sched_getscheduler(box.pid) != os.SCHED_OTHER:
            raise RuntimeError("Recorder is not SCHED_OTHER")
        with child(launch, launch_log) as ros:
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("blackbox_test_driver")
            pub = node.create_publisher(
                TwistStamped, "/diff_drive_controller/cmd_vel", 1
            )
            msg = TwistStamped()
            deadline = time.monotonic() + 25
            next_pub = 0.0

            def publish(linear: float, angular: float) -> None:
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.twist.linear.x = linear
                msg.twist.angular.z = angular
                pub.publish(msg)

            def control(t: float) -> bool:
                nonlocal next_pub
                if ros.poll() is not None or box.poll() is not None:
                    raise RuntimeError(f"See {launch_log} and {bb_log}")
                if t < 0:
                    if time.monotonic() > deadline:
                        raise TimeoutError(str(launch_log))
                    # The recorder is itself a subscriber, so a positive count is insufficient.
                    if not any(
                        info.node_name == "diff_drive_controller"
                        for info in node.get_subscriptions_info_by_topic(
                            "/diff_drive_controller/cmd_vel"
                        )
                    ):
                        return False
                    return (
                        "Configured and activated diff_drive_controller"
                        in launch_log.read_text(errors="replace")
                    )
                if t >= next_pub:
                    next_pub = t + 0.05
                    publish(0.18 if t < 17.2 else 0.0, 0.55 if 4 < t < 9 else 0.0)
                return True

            try:
                result = simulate(
                    interface,
                    inject_after=12.0,
                    duration=18.0,
                    hook=control,
                    hold_ms=1500,
                )
            finally:
                try:
                    publish(0.0, 0.0)
                finally:
                    node.destroy_node()
                    rclpy.shutdown()
            if (
                not all(
                    (
                        result.moving,
                        result.turned,
                        result.estop,
                        result.disabled,
                        result.stopped,
                        result.resumed,
                    )
                )
                or result.drops
            ):
                raise RuntimeError("Incomplete motion / handshake or dropped feedback")
        deadline = time.monotonic() + 50
        fault = folder / "fault_001"
        while True:
            if box.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"Missing completed incident: {bb_log}")
            if (fault / "metadata.json").exists():
                events = json.loads((fault / "event_log.json").read_text())
                if events[-1]["event"] == "cooldown_end":
                    break
            time.sleep(0.2)
    meta = json.loads((fault / "metadata.json").read_text())
    verify_bag(fault, meta["trigger_realtime_ns"])
    if any(meta["capacity_drops_total"]) or meta["oversize_total"]:
        raise RuntimeError("Blackbox dropped samples")
    tx, rx, _ = read_can(fault, meta["trigger_realtime_ns"])
    if not all(timing(tx, rx)) or not meta["joint_states"] or not meta["cmd_vel"]:
        raise RuntimeError("Missing ROS topics or CAN handshake")
    if not rx or rx[0].ns > -9_900_000_000 or rx[-1].ns < 4_900_000_000:
        raise RuntimeError("Insufficient TPDO coverage")
    return fault


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="vcan0")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=ROOT / "blackbox_records" / time.strftime("demo_%Y%m%d_%H%M%S"),
    )
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, interrupted)
    os.environ.setdefault("ROS_DOMAIN_ID", "96")
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    os.environ.pop("ROBOSTACK_TX_TRACE_PATH", None)
    if not (Path("/sys/class/net") / args.interface).exists():
        parser.error(
            f"{args.interface} missing. Run sudo ./scripts/setup_vcan.sh first"
        )
    check_bus(args.interface)
    folder = args.out_dir.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    print(folder, flush=True)
    fault = run(folder, args.interface)
    subprocess.run(["ros2", "bag", "info", str(fault / "rosbag")], check=True)
    print(generate(fault), flush=True)
    print(replay(fault), flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
