#!/usr/bin/env python3
"""Render measured encoder angles. Base pose is dead reckoning, not ground truth."""

import argparse
import bisect
import json
import math
from pathlib import Path
import sys
import tempfile
from typing import Any

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.dont_write_bytecode = True
from generate_report import read_can, Sample
from mujoco_motor_sim import mj, MODEL, camera, beacon, Status, FPS, HEIGHT, WIDTH


def poses(rx: list[Sample]) -> list[tuple[float, float, float]]:
    x = y = yaw = 0.0
    result = [(x, y, yaw)]
    for a, b in zip(rx, rx[1:]):
        dl = 0.05 * (b.lp - a.lp)
        dr = 0.05 * (b.rp - a.rp)
        turn = (dr - dl) / 0.34
        distance = (dr + dl) / 2
        x += distance * math.cos(yaw + turn / 2)
        y += distance * math.sin(yaw + turn / 2)
        yaw += turn
        result.append((x, y, yaw))
    return result


def font(size: int) -> Any:
    try:
        return ImageFont.truetype("DejaVuSans-Bold.ttf", size)
    except OSError:
        return ImageFont.load_default()


def replay(folder: Path) -> Path:
    meta = json.loads((folder / "metadata.json").read_text())
    _, rx, code = read_can(folder, meta["trigger_realtime_ns"])
    if len(rx) < 2:
        raise ValueError("Need at least two valid TPDOs")
    stamps = [row.ns for row in rx]
    path = poses(rx)
    start = max(-meta["pre_seconds"], math.ceil(stamps[0] / 1e9 * FPS - 0.5) / FPS)
    end = min(meta["post_seconds"], (stamps[-1] / 1e9) + 1 / FPS)
    if end <= start:
        raise ValueError("No feedback in requested window")
    model = mj.MjModel.from_xml_path(str(MODEL))
    data = mj.MjData(model)
    cam = mj.MjvCamera()
    camera(cam)
    title, small = font(20), font(15)
    target = folder / "replay.mp4"
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        movie = Path(tmp) / target.name
        with mj.Renderer(
            model, height=HEIGHT, width=WIDTH
        ) as renderer, imageio.get_writer(
            str(movie), fps=FPS, codec="libx264", quality=8, ffmpeg_log_level="error"
        ) as video:
            for i in range(round((end - start) * FPS)):
                t = start + i / FPS
                ns = round(t * 1e9)
                idx = max(0, min(len(rx) - 2, bisect.bisect_right(stamps, ns) - 1))
                a, b = rx[idx : idx + 2]
                gap = b.ns - a.ns
                stale = gap > 50_000_000 or gap <= 0
                u = 0.0 if stale else max(0.0, min(1.0, (ns - a.ns) / gap))

                def mix(first: float, second: float) -> float:
                    return first + u * (second - first)

                x, y, yaw = [mix(l, r) for l, r in zip(path[idx], path[idx + 1])]
                data.qpos[:2] = x, y
                data.qpos[3:7] = math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
                data.qpos[-2:] = mix(a.lp, b.lp), mix(a.rp, b.rp)
                left, right = mix(a.left, b.left), mix(a.right, b.right)
                data.qvel[-2:] = left, right
                mj.mj_forward(model, data)
                state = Status(a.word)
                beacon(model, state)
                cam.lookat[:] = data.qpos[:3]
                renderer.update_scene(data, camera=cam)
                frame = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame, "RGBA")
                dark = (8, 17, 31, 229)
                accent = "#ff755f" if state == Status.FAULT or stale else "#66ead0"
                draw.rounded_rectangle((18, 16, 782, 68), 10, dark)
                draw.text(
                    (36, 29), f"BLACKBOX    /    {t:+07.3f} s", font=title, fill="white"
                )
                label = "DATA GAP" if stale else state.name
                draw.text((756, 30), label, anchor="ra", font=title, fill=accent)
                draw.rounded_rectangle((18, 361, 782, 434), 10, dark)
                draw.text(
                    (36, 373),
                    f"L  {left:+.2f} rad/s     R  {right:+.2f} rad/s",
                    font=small,
                    fill="white",
                )
                draw.text(
                    (758, 373),
                    f"TPDO {a.seq}     EMCY 0x{code:04X}",
                    font=small,
                    fill=accent,
                    anchor="ra",
                )

                def xpos(s: float) -> float:
                    return 38 + 724 * (s - start) / (end - start)

                draw.line((38, 412, 762, 412), fill="#546887", width=4)
                draw.line((38, 412, xpos(t), 412), fill=accent, width=4)
                draw.line((xpos(0), 400, xpos(0), 424), fill="#ff755f", width=4)
                video.append_data(np.asarray(frame))
        movie.replace(target)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(replay(parser.parse_args().folder))
