#!/usr/bin/env python3
"""Correlate one run using monotonic TX windows and kernel event end times."""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
from dataclasses import dataclass
import math
from pathlib import Path
import re
import sys

sys.dont_write_bytecode = True
import align_tx_rx as align  # noqa: E402

SCHED = "guest_sched_delay"
WRITE = "syscall_write_stall"
UNKNOWN = "unexplained_in_guest (candidate: hypervisor_vcpu_preempt)"
INVALID = "unpaired"
MIN_US = 500


@dataclass
class Window:
    seq: int
    start: int
    before: int
    end: int
    rx: float
    reason: str

    @property
    def tx(self) -> float:
        return (self.before - self.start) / 1000

    @property
    def call(self) -> float:
        return (self.end - self.before) / 1000


def windows(tx_path: Path, rx_path: Path, limit: float) -> list[Window]:
    tx = align.read_csv(tx_path)
    rx = align.read_csv(rx_path)
    ids = [int(row["seq"]) for row in tx]
    rids = [int(row["seq"]) for row in rx]
    counts, seen = Counter(ids), Counter(rids)
    pos = {seq: i for i, seq in enumerate(ids)}
    result = []
    for i, row in enumerate(rx):
        seq = rids[i]
        prev = (seq - 1) & align.MASK
        j = pos.get(seq, -1)
        dt = float(row["dt_us"])
        stamp = int(row["timestamp_ns"])
        if not math.isfinite(dt):
            raise ValueError(f"Non-finite RX interval at row {i}")
        item = Window(seq, 0, 0, 0, dt, "")
        if (j < 1 or ids[j - 1] != prev or counts[prev] != 1
                or counts[seq] != 1):
            item.reason = "tx_missing_or_duplicate"
        else:
            left, right = tx[j - 1], tx[j]
            item.start = int(left["t_before_ns"])
            item.before = int(right["t_before_ns"])
            item.end = int(right["t_after_ns"])
            if (left["send_ok"], right["send_ok"]) != ("1", "1"):
                item.reason = "send_failed"
            elif not (0 < item.start <= int(left["t_after_ns"])
                      <= item.before <= item.end):
                item.reason = "tx_clock"
            elif (int(row["seq_gap"]) or seen[seq] != 1
                  or (i and (rids[i - 1] != prev or seen[prev] != 1))):
                item.reason = "rx_discontinuity"
            elif (dt <= 0 or stamp <= 0 or
                  (i and abs(stamp - int(rx[i - 1]["timestamp_ns"])
                             - dt * 1000) > 0.51)):
                item.reason = "rx_clock"
        if dt > limit or item.tx > limit:
            result.append(item)
    return sorted(result, key=lambda w: max(w.tx, w.rx), reverse=True)


def events(log: str) -> list[tuple[int, int, str, str]]:
    records = []
    for line in log.splitlines():
        if not line.startswith("EVENT,"):
            continue
        _, kind, ts, duration, details = line.split(",", 4)
        if kind == "WRITE_SPIKE":
            ret, cpu = details.split(",")
            details = f"ret={int(ret)} cpu={int(cpu)}"
        elif kind in ("WAKEUP_SPIKE", "PREEMPT_SPIKE"):
            comm, pid, cpu = details.rsplit(",", 2)
            details = f"prev={comm} pid={int(pid)} cpu={int(cpu)}"
        else:
            raise ValueError(f"Unknown event {kind}")
        records.append((int(ts), int(duration), kind, details))
    return sorted(records)


def report(frames: list[Window], log: str) -> str:
    if not log.strip() or re.search(r"ERROR:|lost [1-9]\d* events", log, re.I):
        raise ValueError("Empty, failed or lossy trace. Do not infer causes")
    ready = re.findall(r"^READY,(\w+),(\d+),(\d+)", log, re.M)
    end = re.findall(r"^END,(\w+),(\d+),(\d+)", log, re.M)
    if ready or end:
        if len(ready) != 1 or len(end) != 1 or ready[0][:2] != end[0][:2]:
            raise ValueError("Incomplete trace or mixed TIDs")
        scope = f"{ready[0][0]} TID {ready[0][1]}"
        if int(end[0][2]) <= int(ready[0][2]):
            raise ValueError("Invalid trace clock")
    else:
        scope = "外部日志，未验证覆盖范围"
    data = events(log)
    if not ready and not data:
        raise ValueError("No trace markers or events")
    times = [row[0] for row in data]
    counts: Counter[str] = Counter()
    lines = []
    for rank, frame in enumerate(frames, 1):
        if ready and not frame.reason and (
            frame.start < int(ready[0][2]) or frame.end > int(end[0][2])
        ):
            raise ValueError("TX window outside trace. Check run and clock")
        hits = [] if frame.reason else data[
            bisect_left(times, frame.start):bisect_right(times, frame.end)
        ]
        labels = {WRITE if kind == "WRITE_SPIKE" else SCHED
                  for _, us, kind, _ in hits if us >= MIN_US}
        if frame.reason:
            labels = {INVALID}
        elif not labels:
            labels = {UNKNOWN}
        counts.update(labels)
        label = ", ".join(sorted(labels))
        lines.append(f"### {rank}. seq={frame.seq} · {label}")
        if frame.reason:
            lines.append(f"rx_dt_us={frame.rx:.3f} · {frame.reason}")
            continue
        lines.extend([
            "```text",
            f"tx_dt_us={frame.tx:.3f} call_us={frame.call:.3f} "
            f"rx_dt_us={frame.rx:.3f}",
            f"{frame.start} previous_before",
        ])
        timeline = [(frame.before, "current_before"),
                    (frame.end, "current_after")]
        for ts, us, kind, details in hits:
            timeline.append((ts, f"{kind} {us}us {details}"))
        lines.extend(f"{ts} {text}" for ts, text in sorted(timeline))
        lines.append("```")
        lines.append("")
    heading = [
        "# RoboTrace 单轮时间线", "",
        f"范围 {scope}，异常帧 {len(frames)}，事件阈值 ≥500 μs。",
        "窗口内共现不代表因果。双命中分别计数。未命中也可能来自未追踪路径。",
        "", "|类别|帧数|", "|---|---:|",
        *[f"|{key}|{counts[key]}|"
          for key in (SCHED, WRITE, UNKNOWN, INVALID)],
        "", "## 按较长间隔降序排列", "",
    ]
    return "\n".join(heading + lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("tx-csv", "rx-csv", "bpf-log"):
        parser.add_argument("--" + name, required=True, type=Path)
    parser.add_argument("--threshold-us", type=float, default=2500.0)
    parser.add_argument("--out-md", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.threshold_us) or args.threshold_us <= 0:
        parser.error("Expected a positive finite threshold")
    frames = windows(args.tx_csv, args.rx_csv, args.threshold_us)
    text = report(frames, args.bpf_log.read_text(errors="replace"))
    print(text.split("\n### 6. ", 1)[0])
    if args.out_md:
        args.out_md.write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
