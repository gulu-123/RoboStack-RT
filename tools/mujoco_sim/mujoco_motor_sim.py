#!/usr/bin/env python3
"""MuJoCo CAN FD wheel endpoint. No ROS dependencies in the simulation loop."""

import argparse
from contextlib import ExitStack
from dataclasses import dataclass
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import threading
from types import FrameType
from typing import Any, Callable

if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco as mj
import numpy as np
import can_protocol as can
from can_protocol import Control, Status, Error

MODEL = Path(__file__).parent / "models/diff_drive.xml"
FPS = 30
WIDTH, HEIGHT = 800, 448
Snapshot = tuple[np.ndarray, np.ndarray, Status]
Hook = Callable[[float], bool]


class Drive:
    """State transitions mirror MotorSimCore. Times are integer milliseconds."""

    def __init__(self) -> None:
        self.state = Status.READY
        self.target = (0.0, 0.0)
        self.last_cmd = self.last_hb = self.seq = 0
        self.crc_latched = self.crc_pending = self.watchdog = False
        self.lock_until = 0
        self.last_control: Control | None = None

    def stop(self, state: Status = Status.FAULT) -> None:
        self.state = state
        self.target = (0.0, 0.0)

    def inject(self, now: int, hold: int = 0) -> None:
        self.stop()
        self.watchdog = True
        self.lock_until = now + hold

    def command(self, payload: bytes, now: int) -> None:
        try:
            _, left, right, word = can.decode(can.RPDO, payload)
        except can.CrcError:
            self.stop()
            if not self.crc_latched:
                self.crc_latched = self.crc_pending = True
            return
        except ValueError:
            return
        self.last_control = Control(word)
        if word == Control.ESTOP:
            self.stop()
        elif word == Control.DISABLE:
            if now >= self.lock_until:
                self.stop(Status.READY)
                self.crc_latched = False
        elif self.state != Status.FAULT:
            self.target = (max(-20.0, min(20.0, left)), max(-20.0, min(20.0, right)))
            self.state = Status.RUNNING
            self.last_cmd = now

    def tick(self, now: int) -> list[tuple[int, bytes]]:
        if self.state == Status.RUNNING and now - self.last_cmd > 50:
            self.inject(now)
        self.seq = (self.seq + 1) & can.MASK
        frames = []
        if self.watchdog:
            frames.append((can.EMCY, can.encode(can.EMCY, Error.WATCHDOG, 1)))
            self.watchdog = False
        elif self.crc_pending:
            frames.append((can.EMCY, can.encode(can.EMCY, Error.CRC, 2)))
            self.crc_pending = False
        if now - self.last_hb >= 50:
            self.last_hb = now - now % 50
            frames.append(
                (
                    can.HEARTBEAT,
                    can.encode(can.HEARTBEAT, self.state + 1, now & can.MASK),
                )
            )
        return frames


def camera(cam: mj.MjvCamera) -> None:
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.distance = 0.94
    cam.elevation = -29
    cam.azimuth = 132


def beacon(model: mj.MjModel, state: Status) -> None:
    model.geom("beacon").rgba[:] = (
        (0.98, 0.04, 0.02, 1) if state == Status.FAULT else (0.12, 1, 0.76, 1)
    )


@dataclass
class Result:
    frames: list[Snapshot]
    steps: int = 0
    drops: int = 0
    injected: bool = False
    estop: bool = False
    disabled: bool = False
    resumed: bool = False
    stopped: bool = False
    moving: bool = False
    turned: bool = False


def simulate(
    interface: str,
    viewer: bool = False,
    record: bool = False,
    inject_after: float | None = None,
    duration: float | None = None,
    hook: Hook | None = None,
    hold_ms: int = 0,
    stop: threading.Event | None = None,
) -> Result:
    model = mj.MjModel.from_xml_path(str(MODEL))
    data = mj.MjData(model)
    wheels = [model.joint(side + "_wheel_joint") for side in ("left", "right")]
    q = [int(j.qposadr[0]) for j in wheels]
    v = [int(j.dofadr[0]) for j in wheels]
    drive = Drive()
    result = Result([])
    with ExitStack() as stack:
        bus = can.Bus(interface)
        stack.callback(bus.close)
        view = None
        if viewer:
            from mujoco.viewer import launch_passive

            # Handle.close only signals the passive viewer. Let its GL thread
            # finish before Python runs GLFW termination callbacks.
            existing = set(threading.enumerate())
            view = launch_passive(model, data)
            for worker in set(threading.enumerate()) - existing:
                if worker.daemon:
                    stack.callback(worker.join, 4.0)
            stack.callback(view.close)
            camera(view.cam)
        epoch = deadline = next_view = time.monotonic()
        origin = None if hook else epoch
        while True:
            now = time.monotonic()
            ms = int((now - epoch) * 1000)
            elapsed = now - origin if origin is not None else -1.0
            if stop is not None and stop.is_set():
                break
            if hook and hook(elapsed) and origin is None:
                origin = now
                elapsed = 0.0
            if duration is not None and elapsed >= duration:
                break
            for _, packet in bus.receive():
                drive.command(packet, ms)
                if result.injected:
                    if drive.last_control == Control.ESTOP:
                        result.estop = True
                    if result.estop and drive.state == Status.READY:
                        result.disabled = True
            if (
                inject_after is not None
                and elapsed >= inject_after
                and not result.injected
            ):
                drive.inject(ms, hold_ms)
                result.injected = True
                print(f"FAULT {elapsed:.3f}s: watchdog EMCY", flush=True)
            messages = drive.tick(ms)
            data.ctrl[:] = drive.target
            mj.mj_step(model, data)
            result.steps += 1
            left, right = data.qvel[v]
            bus.send(
                can.TPDO,
                can.encode(
                    can.TPDO, drive.seq, *data.qpos[q], left, right, drive.state
                ),
            )
            for ident, payload in messages:
                bus.send(ident, payload)
            speed = max(abs(left), abs(right))
            if not result.injected:
                result.moving |= bool(speed > 1.0)
            if abs(left - right) > 1.0:
                result.turned = True
            if drive.state == Status.FAULT and result.injected and speed < 0.08:
                result.stopped = True
            if (
                result.disabled
                and drive.state == Status.RUNNING
                and speed > 1.0
                and not result.resumed
            ):
                result.resumed = True
                print(
                    f"RECOVERED {elapsed:.3f}s: EStop -> Disable -> Enable", flush=True
                )
            if record and elapsed >= 0 and len(result.frames) <= elapsed * FPS:
                snapshot = (data.qpos.copy(), data.qvel.copy(), drive.state)
                while len(result.frames) <= elapsed * FPS:
                    result.frames.append(snapshot)
            if view is not None and now >= next_view:
                if not view.is_running():
                    break
                beacon(model, drive.state)
                view.cam.lookat[:] = data.qpos[:3]
                view.sync()
                next_view = now + 1 / FPS
            deadline += model.opt.timestep
            wait = deadline - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -model.opt.timestep:
                deadline = time.monotonic()
        result.drops = bus.drops
        print(
            f"steps={result.steps} elapsed={now-epoch:.3f}s drops={bus.drops}",
            flush=True,
        )
    return result


def render_frames(frames: list[Snapshot], movie: Path) -> None:
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw, ImageFont

    model = mj.MjModel.from_xml_path(str(MODEL))
    data = mj.MjData(model)
    cam = mj.MjvCamera()
    camera(cam)

    def font(size: int) -> Any:
        try:
            return ImageFont.truetype("DejaVuSans-Bold.ttf", size)
        except OSError:
            return ImageFont.load_default()

    heading, small, number = font(19), font(12), font(15)
    with mj.Renderer(model, height=HEIGHT, width=WIDTH) as renderer, imageio.get_writer(
        str(movie), fps=FPS, codec="libx264", quality=8, ffmpeg_log_level="error"
    ) as writer:
        for i, (pose, vel, state) in enumerate(frames):
            data.qpos[:] = pose
            data.qvel[:] = vel
            mj.mj_forward(model, data)
            beacon(model, state)
            cam.lookat[:] = pose[:3]
            renderer.update_scene(data, camera=cam)
            image = Image.fromarray(renderer.render())
            pen = ImageDraw.Draw(image, "RGBA")
            accent = "#FF745C" if state == Status.FAULT else "#63EAC8"
            dark = (8, 17, 31, 225)
            pen.rounded_rectangle((18, 16, 293, 56), 9, dark)
            pen.text((30, 23), "RoboStack", font=heading, fill="white")
            pen.text((147, 28), "RT    /    MUJOCO   07", font=small, fill=accent)
            pen.rounded_rectangle((597, 16, 782, 56), 9, dark)
            pen.ellipse((610, 32, 619, 41), fill=accent)
            label = "FAULT   /   STOP" if state == Status.FAULT else state.name
            pen.text((629, 26), label, font=number, fill=accent)
            pen.rounded_rectangle((18, 379, 782, 432), 9, dark)
            for x, side, rpm in [(34, "LEFT", vel[-2]), (223, "RIGHT", vel[-1])]:
                pen.text(
                    (x, 389), f"{side}   {rpm:+.2f} rad/s", font=number, fill="white"
                )
                pen.rectangle((x, 416, x + 152, 418), fill="#445469")
                point = x + 76 + max(-76, min(76, int(rpm * 7)))
                pen.line((x + 76, 417, point, 417), width=3, fill=accent)
            pen.text(
                (436, 389), "CAN FD    /    500 Hz target", font=number, fill="white"
            )
            pen.text(
                (436, 410), "STEP   2 ms      /      VCAN", font=small, fill="#A6BCCD"
            )
            pen.text((698, 395), f"{i/FPS:05.2f} s", font=number, fill=accent)
            writer.append_data(np.asarray(image))


def record_movie(frames: list[Snapshot], path: Path) -> None:
    import imageio_ffmpeg

    if not frames:
        raise ValueError("No snapshots to render")
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        movie = Path(tmp) / "render.mp4"
        render_frames(frames, movie)
        if path.suffix.lower() == ".gif":
            gif = Path(tmp) / "render.gif"
            subprocess.run(
                [
                    imageio_ffmpeg.get_ffmpeg_exe(),
                    "-v",
                    "error",
                    "-i",
                    str(movie),
                    "-filter_complex",
                    "scale=640:-2:flags=lanczos,split[x][y];[x]palettegen=stats_mode=diff[p];[y][p]paletteuse=dither=bayer:bayer_scale=4",
                    "-loop",
                    "0",
                    str(gif),
                ],
                check=True,
            )
            movie = gif
        movie.replace(path)


def interrupted(signum: int, frame: FrameType | None) -> None:
    raise KeyboardInterrupt


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="vcan0")
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--record", type=Path)
    parser.add_argument("--duration", type=float)
    parser.add_argument("--inject-fault-after", type=float)
    args = parser.parse_args()
    if args.record and args.record.suffix.lower() not in (".mp4", ".gif"):
        parser.error("Use .mp4 or .gif")
    if args.duration is not None and args.duration <= 0:
        parser.error("Duration must be positive")
    if args.inject_fault_after is not None and args.inject_fault_after < 0:
        parser.error("Injection delay cannot be negative")
    stop = threading.Event()

    def finish(signum: int, frame: FrameType | None) -> None:
        stop.set()

    signal.signal(signal.SIGINT, finish)
    signal.signal(signal.SIGTERM, finish)
    result = simulate(
        args.interface,
        args.viewer,
        bool(args.record),
        args.inject_fault_after,
        args.duration or (30 if args.record else None),
        stop=stop,
    )
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    if args.record and result.frames:
        record_movie(result.frames, args.record)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
