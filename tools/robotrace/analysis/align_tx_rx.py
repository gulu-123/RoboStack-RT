#!/usr/bin/env python3
"""Compare intervals within each clock domain. Inputs must be from one run."""

import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any

MASK = (1 << 32) - 1
LABELS = ("发送前已晚", "发送调用拉长", "传输/接收侧拉长", "无法判断")
Row = dict[str, str]


def read_csv(path: Path) -> list[Row]:
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not rows or any(not 0 <= int(r["seq"]) <= MASK for r in rows):
        raise ValueError(f"{path}: empty input or invalid uint32 sequence")
    return rows


def gaps(ids: list[int]) -> int:
    deltas = ((b - a) & MASK for a, b in zip(ids, ids[1:]))
    return sum(delta - 1 for delta in deltas if 1 < delta < 2**31)


def analyze(tx_path: Path, rx_path: Path, threshold: float) -> dict[str, Any]:
    if not math.isfinite(threshold) or threshold <= 0:
        raise ValueError("threshold must be finite and positive")
    tx, rx = read_csv(tx_path), read_csv(rx_path)
    tids = [int(r["seq"]) for r in tx]
    rids = [int(r["seq"]) for r in rx]
    tx_counts, rx_counts = Counter(tids), Counter(rids)
    index = {seq: i for i, seq in enumerate(tids)}
    before = [int(r["t_before_ns"]) for r in tx]
    after = [int(r["t_after_ns"]) for r in tx]
    stamps = [int(r["timestamp_ns"]) for r in rx]
    bad_tx = {
        i for i, start in enumerate(before)
        if start <= 0 or after[i] < start
        or (i > 0 and start < after[i - 1])
    }
    stats = {
        "tx_records": len(tx), "rx_intervals": len(rx),
        "tx_duplicates": len(tx) - len(tx_counts),
        "rx_duplicates": len(rx) - len(rx_counts),
        "tx_gaps": gaps(tids), "rx_gaps": gaps(rids),
        "send_failed": sum(r["send_ok"] != "1" for r in tx),
        "tx_clock_errors": len(bad_tx), "rx_clock_errors": 0,
        "rx_without_tx": sum(seq not in index for seq in rids),
        "valid_pairs": 0, "unpaired": 0, "long_intervals": 0,
        **dict.fromkeys(LABELS, 0),
    }
    events = []
    for i, row in enumerate(rx):
        seq = rids[i]
        gap = int(row["seq_gap"])
        if not i and 0 < gap < 2**31:
            stats["rx_gaps"] += gap
        # The probe omits the warmup anchor. Infer it only for a zero gap.
        prev = rids[i - 1] if i else (seq - 1) & MASK
        dt = float(row["dt_us"])
        valid_clock = math.isfinite(dt) and dt > 0 and stamps[i] > 0
        if i:
            measured = (stamps[i] - stamps[i - 1]) / 1000
            valid_clock &= abs(measured - dt) < 0.00051 and measured > 0
        if not valid_clock:
            stats["rx_clock_errors"] += 1
        j = index.get(seq, -1)
        reason = ""
        if not valid_clock:
            reason = "rx_clock"
        elif gap or (seq - prev) & MASK != 1:
            reason = "rx_discontinuity"
        elif rx_counts[seq] != 1 or (i and rx_counts[prev] != 1):
            reason = "rx_duplicate"
        elif tx_counts[seq] != 1 or tx_counts[prev] != 1:
            reason = "tx_missing_or_duplicate"
        elif j < 1 or tids[j - 1] != prev:
            reason = "tx_discontinuity"
        elif j in bad_tx or j - 1 in bad_tx:
            reason = "tx_clock"
        elif tx[j]["send_ok"] != "1" or tx[j - 1]["send_ok"] != "1":
            reason = "send_failed"
        stats["unpaired" if reason else "valid_pairs"] += 1
        if not math.isfinite(dt) or dt <= threshold:
            continue
        call = tx_dt = None
        label = LABELS[3]
        if not reason:
            tx_dt = (before[j] - before[j - 1]) / 1000
            call = (after[j] - before[j]) / 1000
            label = LABELS[0] if tx_dt > threshold else (
                LABELS[1] if call > 500 else LABELS[2]
            )
        stats[label] += 1
        stats["long_intervals"] += 1
        events.append(dict(sample_idx=int(row["sample_idx"]), seq=seq,
                           tx_dt_us=tx_dt, tx_call_us=call, rx_dt_us=dt,
                           category=label, reason=reason))
    events.sort(key=lambda event: event["rx_dt_us"], reverse=True)
    return {"threshold_us": threshold, "summary": stats, "events": events}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tx-csv", type=Path, required=True)
    parser.add_argument("--rx-csv", type=Path, required=True)
    parser.add_argument("--threshold-us", type=float, default=2500.0)
    parser.add_argument("--out-json", type=Path)
    args = parser.parse_args()
    result = analyze(args.tx_csv, args.rx_csv, args.threshold_us)
    if args.out_json:
        args.out_json.write_text(json.dumps(result, ensure_ascii=False,
                                            indent=2), encoding="utf-8")
    print("|指标|数量|\n|---|---:|")
    for key, value in result["summary"].items():
        print(f"|{key}|{value}|")
    print("\n### Top 10 (μs)\n")
    print("|sample|seq|TX 间隔|调用|RX 间隔|分类|原因|")
    print("|---:|---:|---:|---:|---:|---|---|")
    for event in result["events"][:10]:
        print("|{sample_idx}|{seq}|{tx_dt_us}|{tx_call_us}|{rx_dt_us}|"
              "{category}|{reason}|".format(**event))


if __name__ == "__main__":
    main()
