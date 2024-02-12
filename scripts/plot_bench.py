#!/usr/bin/env python3
"""Plot le_bench results.

    python3 scripts/plot_bench.py out/bench/multi_robot        # needs matplotlib

Writes <dir>/plots/<scene>.png for every scene, plus all.png when there are
several. Each figure has three panels:

  * Solved over time: the share of runs solved within t seconds. Higher and
    further left is better. This is the fairest single view: it shows speed and
    reliability together, and failures are visible as the gap below 100%.
  * Time per run (box plot over every run; failures at the limit).
  * Path length of solved runs.
"""
import csv
import math
import os
import sys
from collections import OrderedDict, defaultdict


def load(path):
    with open(os.path.join(path, "runs.csv"), newline="") as f:
        return list(csv.DictReader(f))


def time_limit(path):
    """max_seconds from the saved benchmark, or None."""
    try:
        with open(os.path.join(path, "bench.textproto")) as f:
            for line in f:
                line = line.strip()
                if line.startswith("max_seconds:"):
                    return float(line.split(":", 1)[1])
    except OSError:
        pass
    return None


def plot_scene(plt, title, runs, limit, out_png):
    by_planner = OrderedDict()
    for r in runs:
        by_planner.setdefault(r["planner"], []).append(r)

    fig, (ax_cdf, ax_box, ax_len) = plt.subplots(1, 3, figsize=(16, 4.8))
    fig.suptitle(title)

    for planner, rs in by_planner.items():
        solved = sorted(float(r["seconds"]) for r in rs if r["solved"] == "1")
        n = len(rs)
        xs, ys = [0.0], [0.0]
        for i, t in enumerate(solved, 1):
            xs += [t, t]
            ys += [ys[-1], i / n]
        xs.append(limit if limit else (solved[-1] if solved else 1.0))
        ys.append(ys[-1])
        ax_cdf.plot(xs, [100 * y for y in ys], label=f"{planner} ({len(solved)}/{n})")
    ax_cdf.set_xlabel("time (s)")
    ax_cdf.set_ylabel("runs solved (%)")
    ax_cdf.set_ylim(0, 102)
    ax_cdf.set_title("Solved within time t")
    ax_cdf.grid(alpha=0.3)
    ax_cdf.legend(fontsize=8)

    labels = list(by_planner)
    times = [[float(r["seconds"]) if r["solved"] == "1" or not limit else limit
              for r in by_planner[p]] for p in labels]
    ax_box.boxplot(times, showfliers=True)
    ax_box.set_xticks(range(1, len(labels) + 1), labels)
    if limit:
        ax_box.axhline(limit, color="grey", linestyle="--", linewidth=1)
    ax_box.set_ylabel("time (s), failures at the limit")
    ax_box.set_title("Time per run")
    ax_box.tick_params(axis="x", rotation=30)

    lengths = [[float(r["path_length"]) for r in by_planner[p] if r["solved"] == "1"] for p in labels]
    if any(lengths):
        ax_len.boxplot([l if l else [math.nan] for l in lengths])
        ax_len.set_xticks(range(1, len(labels) + 1), labels)
    ax_len.set_ylabel("path length (solved runs)")
    ax_len.set_title("Solution quality")
    ax_len.tick_params(axis="x", rotation=30)

    fig.tight_layout()
    fig.savefig(out_png, dpi=120)
    plt.close(fig)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = sys.argv[1]
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        sys.exit("matplotlib is needed: pip install matplotlib")

    runs = load(path)
    if not runs:
        sys.exit(f"no runs in {path}/runs.csv")
    limit = time_limit(path)
    os.makedirs(os.path.join(path, "plots"), exist_ok=True)

    by_scene = defaultdict(list)
    for r in runs:
        by_scene[r["scene"]].append(r)
    if len(by_scene) > 1:
        by_scene["all"] = runs
    for scene, rs in by_scene.items():
        out = os.path.join(path, "plots", f"{scene}.png")
        plot_scene(plt, f"{os.path.basename(os.path.normpath(path))}: {scene}", rs, limit, out)
        print(out)


if __name__ == "__main__":
    main()
