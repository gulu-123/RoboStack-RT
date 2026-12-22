#!/usr/bin/env python3
"""Drive the stock ros2_control stack over vcan0 with the MuJoCo endpoint."""

import argparse
from contextlib import suppress
import os
from pathlib import Path
import signal
import subprocess
import time
import socket

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped
from mujoco_motor_sim import simulate, record_movie, interrupted


def check_bus(interface: str) -> None:
    info = Path("/sys/class/net") / interface
    if not interface.startswith("vcan") or (info / "mtu").read_text().strip() != "72":
        raise RuntimeError("Use an idle virtual CAN FD interface (MTU 72)")
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        bus.bind((interface,))
        bus.settimeout(0.25)
        try:
            bus.recv(72)
        except TimeoutError:
            return
        raise RuntimeError(
            "CAN traffic detected. Stop other simulators and controllers first."
        )


def stop_group(child: subprocess.Popen[bytes]) -> None:
    for sig in (signal.SIGINT, signal.SIGTERM):
        with suppress(ProcessLookupError):
            os.killpg(child.pid, sig)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            child.poll()
            try:
                os.killpg(child.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.05)
    raise RuntimeError(f"Launch group {child.pid} still present")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="vcan0")
    parser.add_argument("--record", type=Path)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--inject-fault-after", type=float, default=8.0)
    parser.add_argument("--duration", type=float, default=30.0)
    args = parser.parse_args()
    if args.record and args.record.suffix.lower() not in (".mp4", ".gif"):
        parser.error("Use .mp4 or .gif")
    if not 1 <= args.inject_fault_after <= args.duration - 4:
        parser.error("Leave at least 1 s before injection and 4 s for recovery")
    check_bus(args.interface)
    os.environ.setdefault("ROS_DOMAIN_ID", "96")
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    os.environ.pop("ROBOSTACK_TX_TRACE_PATH", None)
    signal.signal(signal.SIGTERM, interrupted)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("mujoco_demo")
    publisher = node.create_publisher(TwistStamped, "/diff_drive_controller/cmd_vel", 1)
    command = TwistStamped()

    def publish(linear: float, angular: float) -> None:
        command.header.stamp = node.get_clock().now().to_msg()
        command.twist.linear.x = linear
        command.twist.angular.z = angular
        publisher.publish(command)

    start = time.monotonic()
    next_pub = 0.0

    def drive(t: float) -> bool:
        nonlocal next_pub
        if launch.poll() is not None:
            raise RuntimeError("bringup exited")
        if t < 0:
            if time.monotonic() - start > 25:
                raise TimeoutError("No diff_drive_controller subscription")
            return publisher.get_subscription_count() > 0
        if t >= next_pub:
            next_pub = t + 0.05
            if t >= args.duration - 1:
                publish(0.0, 0.0)
            elif t < 4:
                publish(0.19, 0.0)
            elif t < 8:
                publish(0.15, 0.54)
            elif t < 14:
                publish(0.18, 0.0)
            elif t < 19:
                publish(0.13, -0.84)
            elif t < 22:
                publish(0.0, 1.25)
            elif t < 26:
                publish(0.19, 0.42)
            else:
                publish(0.14, -0.32)
        return True

    try:
        launch = subprocess.Popen(
            [
                "ros2",
                "launch",
                "robostack_bringup",
                "bringup.launch.py",
                "launch_sim:=false",
                "use_rviz:=false",
                f"can_interface:={args.interface}",
            ],
            stdin=subprocess.DEVNULL,
            start_new_session=True,
        )
        try:
            result = simulate(
                args.interface,
                args.viewer,
                bool(args.record),
                args.inject_fault_after,
                args.duration,
                drive,
                1500,
            )
        finally:
            try:
                publish(0.0, 0.0)
            finally:
                stop_group(launch)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    checks = ("moving", "turned", "injected", "estop", "stopped", "disabled", "resumed")
    failed = [key for key in checks if not getattr(result, key)]
    if failed or result.drops:
        raise RuntimeError(f"Demo validation failed: {failed}, dropped={result.drops}")
    print("Verified motion, turn, fault, physical stop and handshake.", flush=True)
    if args.record:
        record_movie(result.frames, args.record)
        print(f"Saved {len(result.frames)} frames to {args.record}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
