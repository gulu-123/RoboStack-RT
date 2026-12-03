#!/usr/bin/env python3
"""Render a jitter ECDF and percentile comparison from completed CSVs."""

import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
from typing import Any

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt  # noqa: E402


PERCENTILES = (500, 990, 999)
LABELS = ("P50", "P99", "P99.9", "Max")
COLORS = ("#3b577a", "#bd5b32")


@dataclass(frozen=True)
class Series:
    name: str
    samples: list[float]
    gaps: int

    def values(self) -> tuple[float, float, float, float]:
        n = len(self.samples)
        p50, p99, p999 = [self.samples[(n * p + 999) // 1000 - 1]
                          for p in PERCENTILES]
        return p50, p99, p999, self.samples[-1]


def read_csv(
    path: Path, name: str, value_column: str = "jitter_us"
) -> Series:
    values = []
    gaps = 0
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not {value_column, "seq_gap"} <= set(reader.fieldnames or ()):
            raise ValueError(
                f"{path} requires {value_column} and seq_gap columns"
            )
        for row in reader:
            jitter = float(row[value_column])
            gap = int(row["seq_gap"])
            if not math.isfinite(jitter) or jitter < 0 or gap < 0:
                raise ValueError(f"{path}:{reader.line_num}: invalid value")
            values.append(jitter)
            gaps += gap
    if not values:
        raise ValueError(f"no samples in {path}")
    return Series(name, sorted(values), gaps)


def read_meta(path: Path) -> dict[str, Any]:
    if not path.is_file():
        return {}
    meta = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(meta, dict):
        raise ValueError("metadata must be a JSON object")
    return meta


def plot(
    groups: tuple[Series, Series], out_dir: Path, meta: dict[str, Any],
) -> None:
    fig, (ecdf, bars) = plt.subplots(
        1, 2, figsize=(12, 5.2), constrained_layout=True,
    )
    try:
        positive = min(
            (x for group in groups for x in group.samples if x > 0),
            default=1.0,
        )
        has_zero = any(group.samples[0] == 0 for group in groups)
        floor = positive / 2
        for group, color in zip(groups, COLORS):
            x = [max(value, floor) for value in group.samples]
            n = len(x)
            y = [i / n for i in range(1, n + 1)]
            ecdf.step(
                [x[0], *x], [0.0, *y], where="post", color=color,
                label=f"{group.name} ({n:,})", linewidth=1.6,
            )
        ecdf.set_xscale("log")
        ecdf.set_ylim(0, 1)
        ecdf.set_title("Empirical cumulative distribution")
        ecdf.set_xlabel("Absolute period jitter (µs)")
        ecdf.set_ylabel("Cumulative probability")
        for value, label, label_y, arrow_x in (
            (0.99, "P99", 0.915, 0.81),
            (0.999, "P99.9", 0.96, 0.92),
        ):
            ecdf.axhline(
                value, color="#696969", linestyle="--", linewidth=0.75,
                zorder=3,
            )
            ecdf.annotate(
                label, (arrow_x, value), xytext=(0.985, label_y),
                xycoords=("axes fraction", "data"),
                textcoords=("axes fraction", "data"), ha="right", fontsize=8,
                arrowprops={"arrowstyle": "-", "color": "#696969", "lw": 0.7},
            )
        if has_zero:
            ecdf.annotate(
                f"Exact zero shown at {floor:.4g} µs", (0.02, 0.04),
                xycoords="axes fraction", fontsize=8,
            )
        ecdf.grid(True, alpha=0.22)
        ecdf.legend(loc="lower right", frameon=False)

        width = 0.34
        offsets = (-width / 2, width / 2)
        for offset, group, color in zip(offsets, groups, COLORS):
            sticks = bars.bar(
                [i + offset for i in range(len(LABELS))], group.values(),
                width=width, label=group.name, color=color,
            )
            bars.bar_label(sticks, fmt="%.2f", padding=3, fontsize=8)
        peak = max(group.samples[-1] for group in groups)
        bars.set_ylim(0, 1.18 * peak if peak > 0 else 1)
        bars.set_xticks(range(len(LABELS)), LABELS)
        bars.set_title("Median and tail jitter")
        bars.set_ylabel("Absolute period jitter (µs)")
        bars.grid(axis="y", alpha=0.22)
        bars.set_axisbelow(True)
        bars.legend(frameon=False)

        nominal = meta.get("nominal_period_us", 2000)
        fig.suptitle(f"RoboStack-RT CAN FD jitter · nominal {nominal:g} µs")
        out_dir.mkdir(parents=True, exist_ok=True)
        for suffix in ("png", "svg"):
            fig.savefig(out_dir / f"jitter_cdf.{suffix}", dpi=300)
    finally:
        plt.close(fig)


def print_summary(groups: tuple[Series, Series]) -> None:
    print("| Mode | Samples | Seq gaps | P50 µs | P99 µs | "
          "P99.9 µs | Max µs |")
    print("| --- | ---: | ---: | ---: | ---: | ---: | ---: |")
    for group in groups:
        values = " | ".join(f"{value:.3f}" for value in group.values())
        print(f"| {group.name} | {len(group.samples)} | {group.gaps} | "
              f"{values} |")
    print("\n| Tail | RT reduction vs Baseline |")
    print("| --- | ---: |")
    base, rt = (group.values() for group in groups)
    for index, label in ((1, "P99"), (2, "P99.9")):
        value = (f"{(base[index] - rt[index]) / base[index]:.2%}"
                 if base[index] > 0 else "—")
        print(f"| {label} | {value} |")



@dataclass(frozen=True)
class RmwSeries:
    mode: str
    payload: int
    latency: Series
    pub_sub: dict[str, float]
    total: dict[str, float]


def read_rmw(path: Path) -> list[RmwSeries]:
    meta = read_meta(path)
    if not meta.get("cases") or meta.get("error"):
        raise ValueError(f"{path} does not contain a completed RMW run")
    groups = []
    seen: set[tuple[int, str]] = set()
    for case in meta["cases"]:
        mode = case["mode"]
        payload = int(case["payload_bytes"])
        if mode not in ("fastdds", "zenoh") or (payload, mode) in seen:
            raise ValueError("unexpected or duplicate RMW case")
        seen.add((payload, mode))
        filename = Path(case["csv"])
        if filename.name != case["csv"]:
            raise ValueError("RMW CSV paths must be relative filenames")
        latency = read_csv(path.parent / filename, mode, "latency_us")
        if len(latency.samples) != meta["samples"]:
            raise ValueError(f"{filename}: not the expected sample count")
        resources = case["resources"]
        groups.append(RmwSeries(
            mode, payload, latency, resources["pub_sub"], resources["total"]
        ))
    if any({(payload, "fastdds"), (payload, "zenoh")} - seen
           for payload in {group.payload for group in groups}):
        raise ValueError("each payload needs both FastDDS and Zenoh")
    return sorted(groups, key=lambda group: (group.payload, group.mode))


def payload_label(size: int) -> str:
    return f"{size // 1024} KiB" if size % 1024 == 0 else f"{size} B"


def plot_rmw(groups: list[RmwSeries], out_dir: Path) -> None:
    labels = {"fastdds": "FastDDS", "zenoh": "Zenoh"}
    positions = {size: i for i, size in
                 enumerate(sorted({group.payload for group in groups}))}
    fig, (latency, cpu) = plt.subplots(
        1, 2, figsize=(12.5, 5.5), constrained_layout=True,
    )
    try:
        rss = cpu.twinx()
        width = 0.18
        for mode, color, base_offset in (
            ("fastdds", COLORS[0], -0.20), ("zenoh", COLORS[1], 0.20),
        ):
            subset = [group for group in groups if group.mode == mode]
            x = [positions[group.payload] + base_offset for group in subset]
            values = [group.latency.values() for group in subset]
            for quantile, attr, offset, alpha in (
                ("P50", 0, -0.09, 0.52), ("P99", 1, 0.09, 1.0),
            ):
                latency.bar(
                    [point + offset for point in x],
                    [value[attr] for value in values],
                    width=width, color=color, alpha=alpha,
                    label=f"{labels[mode]} {quantile}",
                )
            pub_cpu = [group.pub_sub["mean_cpu_pct"] for group in subset]
            cpu.bar(
                x, pub_cpu, width=0.29, color=color,
                label=f"{labels[mode]} Pub+Sub CPU",
            )
            if mode == "zenoh":
                cpu.bar(
                    x, [group.total["mean_cpu_pct"] - base
                        for group, base in zip(subset, pub_cpu)],
                    bottom=pub_cpu, width=0.29, color=color, alpha=0.42,
                    hatch="//", label="Zenoh router CPU",
                )
                rss.scatter(
                    x, [group.pub_sub["peak_rss_kib"] / 1024
                        for group in subset],
                    facecolors="white", edgecolors=color, marker="o",
                    label="Zenoh Pub+Sub peak RSS", zorder=5,
                )
            rss.scatter(
                x, [group.total["peak_rss_kib"] / 1024 for group in subset],
                color=color, marker="D",
                label=f"{labels[mode]} total peak RSS", zorder=6,
            )

        x = list(positions.values())
        sizes = [payload_label(size) for size in positions]
        for ax in (latency, cpu):
            ax.set_xticks(x, sizes)
            ax.set_xlabel("Payload bytes")
            ax.set_axisbelow(True)
            ax.grid(axis="y", alpha=0.23)
            ax.set_ylim(bottom=0)
        cpu.set_ylim(0, max(
            (group.total["mean_cpu_pct"] for group in groups), default=0
        ) * 1.12 or 1)
        rss.set_ylim(0, max(
            (group.total["peak_rss_kib"] / 1024 for group in groups), default=0
        ) * 1.12 or 1)
        latency.set_title("End-to-end latency")
        latency.set_ylabel("Latency (µs)")
        latency.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16),
                       ncols=2, frameon=False, fontsize=8)
        cpu.set_title("CPU and simultaneous peak RSS")
        cpu.set_ylabel("Mean CPU (% of one logical CPU)")
        rss.set_ylabel("Peak RSS (MiB)")
        handles, names = cpu.get_legend_handles_labels()
        other_handles, other_names = rss.get_legend_handles_labels()
        cpu.legend(handles + other_handles, names + other_names,
                   loc="upper center", bbox_to_anchor=(0.5, -0.16),
                   ncols=2, frameon=False, fontsize=8)
        fig.suptitle("RoboStack-RT · FastDDS vs Zenoh")
        out_dir.mkdir(parents=True, exist_ok=True)
        for suffix in ("png", "svg"):
            fig.savefig(out_dir / f"rmw_comparison.{suffix}", dpi=300)
    finally:
        plt.close(fig)


def print_rmw(groups: list[RmwSeries]) -> None:
    print("| RMW | Bytes | Samples | Gaps | P50 µs | P99 µs | P99.9 µs | "
          "Max µs | Pub+Sub CPU % / RSS MiB | Total CPU % / RSS MiB |")
    print("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | "
          "---: | ---: |")
    for group in groups:
        timing = " | ".join(f"{value:.3f}" for value in group.latency.values())
        p = group.pub_sub
        t = group.total
        print(
            f"| {group.mode} | {group.payload} | {len(group.latency.samples)} "
            f"| {group.latency.gaps} | {timing} | "
            f"{p['mean_cpu_pct']:.2f} / {p['peak_rss_kib']/1024:.2f} | "
            f"{t['mean_cpu_pct']:.2f} / {t['peak_rss_kib']/1024:.2f} |"
        )


def arguments() -> argparse.Namespace:
    default = Path("docs/benchmarks")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mode", choices=("jitter", "rmw", "all"), default="jitter"
    )
    parser.add_argument(
        "--rmw-meta", type=Path, default=default / "rmw_meta.json"
    )
    parser.add_argument("--baseline", type=Path,
                        default=default / "jitter_baseline.csv")
    parser.add_argument("--rt-tuned", type=Path,
                        default=default / "jitter_rt_tuned.csv")
    parser.add_argument(
        "--meta", type=Path, default=default / "jitter_meta.json"
    )
    parser.add_argument("--out-dir", type=Path, default=default)
    return parser.parse_args()


def main() -> int:
    args = arguments()
    try:
        if args.mode in ("jitter", "all"):
            groups = (
                read_csv(args.baseline, "Baseline"),
                read_csv(args.rt_tuned, "RT-Tuned"),
            )
            plot(groups, args.out_dir, read_meta(args.meta))
            print_summary(groups)
        if args.mode in ("rmw", "all"):
            cases = read_rmw(args.rmw_meta)
            plot_rmw(cases, args.out_dir)
            print_rmw(cases)
    except (OSError, ValueError, KeyError) as error:
        print(f"plot_benchmarks: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
