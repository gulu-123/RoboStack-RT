#!/usr/bin/env python3
"""Recompute evidence directly from one immutable incident directory."""

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
from html import escape
import json
from pathlib import Path
import sys
from typing import Any

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mujoco_sim"))
import can_protocol as can

Point = tuple[float, float]


@dataclass
class Sample:
    ns: int
    seq: int
    left: float
    right: float
    word: int
    lp: float = 0.0
    rp: float = 0.0

    @property
    def speed(self) -> float:
        return max(abs(self.left), abs(self.right))


def read_can(folder: Path, anchor: int) -> tuple[list[Sample], list[Sample], int]:
    tx, rx = [], []
    fault = None
    latest = 0
    last: dict[int, int] = {}
    with (folder / "can_frames.csv").open() as stream:
        for row in csv.DictReader(stream):
            stamp = int(row["kernel_ts_ns"])
            ident = int(row["can_id"], 0)
            # Independent senders can enqueue nearly simultaneous packets
            # in a different order. Never reorder a stream or modify stamps.
            if stamp < last.get(ident, 0) or latest - stamp > 100_000:
                raise ValueError("Kernel clock reversed or records reordered")
            last[ident] = stamp
            latest = max(latest, stamp)
            if ident not in can.LAYOUT:
                continue
            try:
                fields = can.decode(ident, bytes.fromhex(row["data_hex"]))
            except ValueError:
                continue
            if ident == can.EMCY and stamp == anchor and fields[0]:
                fault = int(fields[0])
            elif ident == can.RPDO:
                seq, l, r, word = fields
                tx.append(Sample(stamp - anchor, int(seq), l, r, int(word)))
            elif ident == can.TPDO:
                seq, lp, rp, l, r, status = fields
                rx.append(Sample(stamp - anchor, int(seq), l, r, int(status), lp, rp))
    if fault is None:
        raise ValueError("Trigger EMCY absent from retained kernel frames")
    return tx, rx, fault


def timing(
    tx: list[Sample], rx: list[Sample]
) -> tuple[Sample | None, Sample | None, Sample | None, Sample | None]:
    stop = next(
        (r for r in tx if r.ns >= 0 and r.word == can.Control.ESTOP and r.speed == 0),
        None,
    )
    if stop is None:
        return None, None, None, None
    brake = next((r for r in rx if r.ns >= stop.ns and r.speed <= 0.08), None)
    disable = next(
        (r for r in tx if r.ns >= stop.ns and r.word == can.Control.DISABLE), None
    )
    enable = next(
        (
            r
            for r in tx
            if disable and r.ns > disable.ns and r.word == can.Control.ENABLE
        ),
        None,
    )
    return stop, brake, disable, enable


def graph(
    title: str, points: list[Point], left: float, right: float, color: str
) -> str:
    if not points:
        return f"<p>{title} · 无有效样本</p>"
    lo = min(p[1] for p in points)
    hi = max(p[1] for p in points)

    def x(t: float) -> float:
        return 22 + 936 * (t - left) / max(0.001, right - left)

    def y(value: float) -> float:
        return 92 - 73 * (value - lo) / (hi - lo) if hi > lo else 56

    # Preserve short extrema instead of dropping spikes during downsampling.
    stride = max(1, len(points) // 600)
    reduced = []
    for i in range(0, len(points), stride):
        chunk = points[i : i + stride]
        reduced.extend(
            sorted((min(chunk, key=lambda p: p[1]), max(chunk, key=lambda p: p[1])))
        )
    coords = " ".join(f"{x(t):.1f},{y(v):.1f}" for t, v in reduced)
    ticks = "".join(
        f'<text x="{x(t)}" y="114" text-anchor="middle">{t:+g}s</text>'
        for t in sorted({left, 0, right})
    )
    return f"""<section><b>{title}</b>　{lo:.3f} ~ {hi:.3f}
    <svg viewBox="0 0 980 120"><path d="M22 95H958" stroke="#cedade"/>
    <polyline points="{coords}" stroke="{color}" stroke-width="2" fill="none"/>
    <path d="M{x(0)} 3V98" stroke="#c43b32" stroke-dasharray="4 3"/>{ticks}</svg></section>"""


def ros_curve(folder: Path, anchor: int) -> list[Point]:
    try:
        import rosbag2_py as bag
        from rclpy.serialization import deserialize_message
        from geometry_msgs.msg import TwistStamped
    except ImportError:
        return []
    if not (folder / "rosbag/metadata.yaml").exists():
        return []
    reader = bag.SequentialReader()
    reader.open(
        bag.StorageOptions(uri=str(folder / "rosbag"), storage_id="mcap"),
        bag.ConverterOptions("cdr", "cdr"),
    )
    points = []
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic == "/diff_drive_controller/cmd_vel":
            points.append(
                (
                    (t - anchor) / 1e9,
                    deserialize_message(data, TwistStamped).twist.linear.x,
                )
            )
    return points


def generate(folder: Path) -> Path:
    meta = json.loads((folder / "metadata.json").read_text())
    events = json.loads((folder / "event_log.json").read_text())
    real, mono = meta["trigger_realtime_ns"], meta["trigger_monotonic_ns"]
    tx, rx, code = read_can(folder, real)
    stop, brake, disable, enable = timing(tx, rx)
    prev = next((r for r in reversed(rx) if r.ns < 0), None)
    cpu, mem, rss = [], [], []
    with (folder / "system_metrics.csv").open() as stream:
        for row in csv.DictReader(stream):
            t = (int(row["monotonic_ns"]) - mono) / 1e9
            for key, series in (
                ("cpu_total_pct", cpu),
                ("mem_avail_mb", mem),
                ("rt_node_rss_mb", rss),
            ):
                v = float(row[key])
                if v >= 0:
                    series.append((t, v))
    pre_cpu = [v for t, v in cpu if t < 0]
    pre_mem = [v for t, v in mem if t < 0]
    resource = "采样不足"
    if pre_cpu and pre_mem:
        flag = max(pre_cpu) >= 90 or min(pre_mem) < 512
        resource = (
            f"CPU 峰值 {max(pre_cpu):.1f}% · 最少可用 {min(pre_mem):.1f} MiB · "
            + ("触及预警线" if flag else "未触及预警线")
        )
    recovery = "缺少完整握手"
    if disable and enable:
        segment = [r for r in tx if disable.ns <= r.ns <= enable.ns + 200_000_000]
        peak = max(
            (
                max(abs(b.left - a.left), abs(b.right - a.right))
                for a, b in zip(segment, segment[1:])
            ),
            default=0.0,
        )
        missing = any(
            (b.seq - a.seq) & can.MASK != 1 for a, b in zip(segment, segment[1:])
        )
        anomaly = peak > 1 or any(r.word == 0 and r.speed != 0 for r in segment)
        verdict = "发现跳变或非零 Disable" if anomaly else "未见超限跳变"
        if missing:
            verdict += "，序号缺口限制判断"
        recovery = f"Disable +{disable.ns/1e6:.3f} ms → Enable +{enable.ns/1e6:.3f} ms，最大变化 {peak:.3f} rad/s，{verdict}"
    utc = datetime.fromtimestamp(real // 10**9, timezone.utc).strftime(
        "%Y-%m-%d %H:%M:%S"
    )
    questions = [
        ("何时触发？", f"{utc}.{real%10**9:09d} UTC · EMCY 0x{code:04X}"),
        ("故障前资源压力？", resource),
        (
            "最后有效反馈？",
            (
                f"seq {prev.seq} · {real+prev.ns} ns · {prev.ns/1e6:.3f} ms"
                if prev
                else "无前置反馈"
            ),
        ),
        (
            "故障至零速 EStop？",
            f"{stop.ns/1000:.3f} µs · {stop.ns/1e6:.6f} ms" if stop else "未观测到",
        ),
        (
            "EStop 至双轮静止？",
            f"{(brake.ns-stop.ns)/1e6:.3f} ms" if brake and stop else "未观测到",
        ),
        ("恢复期指令跳变？", recovery),
    ]
    rows = "".join(
        f"<tr><th>{key}</th><td>{escape(value)}</td></tr>" for key, value in questions
    )
    start, end = -meta["pre_seconds"], meta["post_seconds"]
    charts = "".join(
        graph(label, series, start, end, color)
        for label, series, color in [
            ("TPDO 左轮 · rad/s", [(r.ns / 1e9, r.left) for r in rx], "#047e78"),
            ("TPDO 右轮 · rad/s", [(r.ns / 1e9, r.right) for r in rx], "#355fa2"),
            ("ROS cmd_vel · m/s", ros_curve(folder, real), "#7354a3"),
            ("CPU · %", cpu, "#bc651e"),
            ("可用内存 · MiB", mem, "#047e78"),
            ("控制进程 RSS · MiB", rss, "#355fa2"),
        ]
    )
    timeline = " · ".join(
        f"{escape(e['event'])} {(e['monotonic_ns']-mono)/1e9:+.3f}s" for e in events
    )
    html = f"""<!doctype html><html lang="zh"><meta charset="utf-8">
    <meta name="viewport" content="width=device-width,initial-scale=1">
    <title>RoboStack-RT | {escape(folder.name)}</title>
    <style>body{{max-width:1000px;margin:auto;padding:3%;font:16px/1.6 sans-serif;color:#163147;background:#f4f7f9}}
    header{{background:#123148;color:white;padding:24px;border-left:6px solid #fa7257}}
    table,section{{background:white;width:100%;margin:16px 0;border-collapse:collapse}}
    section{{box-sizing:border-box;padding:12px}}th,td{{padding:12px;text-align:left;border-bottom:1px solid #dde5e7}}
    th{{width:26%}}svg{{width:100%;display:block;font-size:13px}}small{{overflow-wrap:anywhere}}
    @media print{{section,tr{{break-inside:avoid}}}}</style>
    <header>ROBOSTACK-RT　/　BLACKBOX　 {escape(folder.name)}<h1>故障响应时间线</h1>
    <small>REALTIME {real} ns　·　MONOTONIC {mono} ns</small></header>
    <table>{rows}</table>
    <p>时间零点为 CAN 内核收到触发帧的时刻。仅比较同源总线时间戳。静止取两轮首次同时 ≤0.08 rad/s（绝对值）。
    预警线为 CPU ≥90% 或可用内存 &lt;512 MiB。跳变检查从 Disable 到重新使能后 200 ms，相邻指令任一轮变化 &gt;1 rad/s 即标记。阈值用于筛查，不证明因果。</p>
    <b>CAN {meta['can_frames']} 帧 · ROS {meta['ros_messages']} 条 · 系统 {meta['metric_samples']} 点</b>
    <p>{timeline}</p>{charts}<small>缓存容量淘汰累计（CAN / ROS / 资源）{meta.get('capacity_drops_total',[])}　超大消息 {meta.get('oversize_total',0)}</small></html>"""
    target = folder / "report.html"
    target.write_text(html, encoding="utf-8")
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(generate(parser.parse_args().folder))
