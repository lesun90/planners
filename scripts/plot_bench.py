#!/usr/bin/env python3
"""Plot le_bench results as one HTML page. Python standard library only.

    python3 scripts/plot_bench.py out/bench/multi_robot    # writes out/bench/multi_robot/report.html

./le bench runs it at the end. Open the page in a browser. For every scene
(and all scenes together) it has:

  * Solved within time t: the share of runs with a solution by t (log time).
    Higher and further left is better: speed and reliability in one view.
  * Best cost over time: the median over seeds of the best solution cost at t,
    with a 95% confidence band for the median. A run with no solution yet is
    infinite, so a line starts when half of the runs have a solution. Anytime
    planners (rrt_star) go down; the others stay at their first cost.
  * Final path length: every solved run, and the median.
  * The summary table (summary.csv).

Hover a line or a dot for its values.
"""
import csv
import html
import math
import os
import sys
from collections import OrderedDict, defaultdict

# Categorical slots, in fixed order (light, dark): the dataviz reference palette.
SERIES = [("#257de0", "#338ced"), ("#f47230", "#e76624"), ("#00b894", "#00a888"), ("#f2a600", "#d28e05"),
          ("#ee7fac", "#e24d8b"), ("#008a17", "#0aac23"), ("#6a4ce2", "#9887ef"), ("#ec4647", "#eb6263")]
W, H = 460, 300                      # one chart
L, R, T, B = 56, 16, 12, 40          # margins
INF = math.inf


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def time_limit(path):
    """max_seconds of the saved benchmark, or None."""
    try:
        with open(os.path.join(path, "bench.conf")) as f:
            for line in f:
                line = line.strip()
                if line.startswith("max_seconds:"):
                    return float(line.split(":", 1)[1])
    except OSError:
        pass
    return None


def solve_time(r):
    first = r.get("first_solution_seconds") or ""
    return float(first) if first else float(r["seconds"])


def median_ci(values):
    """Median and a 95% confidence interval for it (order statistics), with inf for 'none yet'."""
    v = sorted(values)
    n = len(v)
    med = v[n // 2] if n % 2 else (INF if math.isinf(v[n // 2]) else (v[n // 2 - 1] + v[n // 2]) / 2)
    half = 0.98 * math.sqrt(n)
    lo = v[max(0, math.floor(n / 2 - half))]
    hi = v[min(n - 1, math.ceil(n / 2 + half))]
    return med, lo, hi


# ---- axes --------------------------------------------------------------------------------------

def fmt_time(t):
    return f"{t * 1000:g} ms" if t < 1 else f"{t:g} s"


def nice_ticks(lo, hi, n=5):
    if hi <= lo:
        hi = lo + 1
    step = 10 ** math.floor(math.log10((hi - lo) / n))
    for m in (1, 2, 2.5, 5, 10):
        if (hi - lo) / (step * m) <= n:
            step *= m
            break
    first = math.ceil(lo / step) * step
    return [round(first + i * step, 10) for i in range(int((hi - first) / step) + 1)]


class Chart:
    """One SVG plot: x linear or log, y linear."""

    def __init__(self, title, x0, x1, y0, y1, xlog=False, xlabel="", ylabel="", left=L):
        self.left = left
        self.title, self.xlog, self.xlabel, self.ylabel = title, xlog, xlabel, ylabel
        self.x0, self.x1, self.y0, self.y1 = x0, x1, y0, y1
        self.parts = []

    def X(self, x):
        if self.xlog:
            x = max(x, self.x0)
            f = (math.log10(x) - math.log10(self.x0)) / (math.log10(self.x1) - math.log10(self.x0))
        else:
            f = (x - self.x0) / (self.x1 - self.x0)
        return self.left + f * (W - self.left - R)

    def Y(self, y):
        return H - B - (y - self.y0) / (self.y1 - self.y0) * (H - T - B)

    def axes(self, yfmt=lambda v: f"{v:g}", ycats=None):
        out = []
        if ycats is None:
            for v in nice_ticks(self.y0, self.y1):
                y = self.Y(v)
                out.append(f'<line class="grid" x1="{self.left}" x2="{W - R}" y1="{y:.1f}" y2="{y:.1f}"/>'
                           f'<text class="tick" x="{self.left - 6}" y="{y + 4:.1f}" text-anchor="end">{yfmt(v)}</text>')
        else:
            for i, name in enumerate(ycats):
                out.append(f'<text class="tick" x="{self.left - 6}" y="{self.Y(i) + 4:.1f}" text-anchor="end">'
                           f'{html.escape(name)}</text>')
        if self.xlog:
            ticks = [10 ** k for k in range(math.ceil(math.log10(self.x0)), math.floor(math.log10(self.x1)) + 1)]
            label = fmt_time
        else:
            ticks, label = nice_ticks(self.x0, self.x1), (lambda v: f"{v:g}")
        for v in ticks:
            x = self.X(v)
            out.append(f'<line class="grid" x1="{x:.1f}" x2="{x:.1f}" y1="{T}" y2="{H - B}"/>'
                       f'<text class="tick" x="{x:.1f}" y="{H - B + 16}" text-anchor="middle">{label(v)}</text>')
        out.append(f'<line class="axis" x1="{self.left}" x2="{W - R}" y1="{H - B}" y2="{H - B}"/>')
        out.append(f'<text class="label" x="{(self.left + W - R) / 2}" y="{H - 6}" text-anchor="middle">{self.xlabel}</text>')
        out.append(f'<text class="label" transform="translate(13,{(T + H - B) / 2}) rotate(-90)" '
                   f'text-anchor="middle">{self.ylabel}</text>')
        self.parts[:0] = out

    def svg(self):
        return (f'<figure><figcaption>{html.escape(self.title)}</figcaption>'
                f'<svg viewBox="0 0 {W} {H}" width="{W}" height="{H}" role="img" '
                f'aria-label="{html.escape(self.title)}">{"".join(self.parts)}</svg></figure>')


# ---- the three charts ------------------------------------------------------------------------

def chart_solved(planners, color, runs, limit, tmin):
    c = Chart("Solved within time t", tmin, limit, 0, 100, xlog=True, xlabel="time (log)", ylabel="runs solved (%)")
    for i, p in enumerate(planners):
        rs = runs[p]
        times = sorted(solve_time(r) for r in rs if r["solved"] == "1")
        pts, share = [(tmin, 0)], 0
        for k, t in enumerate(times, 1):
            pts += [(t, share), (t, 100 * k / len(rs))]
            share = 100 * k / len(rs)
        pts.append((limit, share))
        d = "M" + " L".join(f"{c.X(x):.1f},{c.Y(y):.1f}" for x, y in pts)
        c.parts.append(f'<path class="line s{color[p]}" d="{d}"><title>{html.escape(p)}: {len(times)}/{len(rs)} solved'
                       f'</title></path>')
    c.axes(yfmt=lambda v: f"{v:g}%")
    return c


def chart_cost(planners, color, runs, traces, limit, tmin):
    # Per planner: the best cost of each run on a log time grid.
    grid = [tmin * (limit / tmin) ** (k / 160) for k in range(161)]
    bands, lo_all, hi_all = {}, INF, -INF
    for p in planners:
        per_run = []
        for r in runs[p]:
            pts = traces.get((p, r["scene"], r["seed"]), [])
            if not pts and r["solved"] == "1":   # results without a trace: one point
                pts = [(solve_time(r), float(r["path_length"]))]
            per_run.append(pts)
        rows = []
        for t in grid:
            costs = []
            for pts in per_run:
                best = INF
                for s, cost in pts:
                    if s > t:
                        break
                    best = min(best, cost)
                costs.append(best)
            med, lo, hi = median_ci(costs)
            rows.append((t, med, lo, hi))
            if math.isfinite(med):
                lo_all, hi_all = min(lo_all, lo), max(hi_all, med if math.isinf(hi) else hi)
        bands[p] = rows
    if not math.isfinite(lo_all):
        return None
    pad = 0.05 * max(hi_all - lo_all, 1e-9)
    c = Chart("Best cost over time (median, 95% CI)", tmin, limit, lo_all - pad, hi_all + pad, xlog=True,
              xlabel="time (log)", ylabel="best cost")
    for i, p in enumerate(planners):
        rows = [r for r in bands[p] if math.isfinite(r[1])]
        if not rows:
            continue
        top = [(t, min(hi, c.y1)) for t, _, _, hi in rows]
        band = "M" + " L".join(f"{c.X(t):.1f},{c.Y(lo):.1f}" for t, _, lo, _ in rows) + " L" + \
               " L".join(f"{c.X(t):.1f},{c.Y(y):.1f}" for t, y in reversed(top)) + " Z"
        line = "M" + " L".join(f"{c.X(t):.1f},{c.Y(m):.1f}" for t, m, _, _ in rows)
        end = rows[-1]
        c.parts.append(f'<path class="band s{color[p]}" d="{band}"/>')
        c.parts.append(f'<path class="line s{color[p]}" d="{line}"><title>{html.escape(p)}: median {end[1]:.2f} at '
                       f'{fmt_time(end[0])} (95% CI {end[2]:.2f} to {end[3]:.2f})</title></path>')
    c.axes()
    return c


def chart_length(planners, color, runs):
    lengths = {p: sorted(float(r["path_length"]) for r in runs[p] if r["solved"] == "1") for p in planners}
    flat = [v for vs in lengths.values() for v in vs]
    if not flat:
        return None
    lo, hi = min(flat), max(flat)
    pad = 0.05 * max(hi - lo, 1e-9)
    c = Chart("Final path length (solved runs)", lo - pad, hi + pad, -0.6, len(planners) - 0.4,
              xlabel="path length", ylabel="", left=12 + 7 * max(len(p) for p in planners))
    for i, p in enumerate(planners):
        y = c.Y(len(planners) - 1 - i)
        for k, v in enumerate(lengths[p]):
            jitter = ((k * 7) % 11 - 5) * 1.6
            c.parts.append(f'<circle class="dot s{color[p]}" cx="{c.X(v):.1f}" cy="{y + jitter:.1f}" r="4">'
                           f'<title>{html.escape(p)}: {v:.2f}</title></circle>')
        if lengths[p]:
            m = median_ci(lengths[p])[0]
            c.parts.append(f'<line class="median" x1="{c.X(m):.1f}" x2="{c.X(m):.1f}" y1="{y - 12:.1f}" '
                           f'y2="{y + 12:.1f}"><title>{html.escape(p)}: median {m:.2f}</title></line>')
    c.axes(ycats=list(reversed(planners)))
    return c


# ---- the page --------------------------------------------------------------------------------

def style():
    light = "".join(f"--s{i}:{a};" for i, (a, _) in enumerate(SERIES))
    dark = "".join(f"--s{i}:{b};" for i, (_, b) in enumerate(SERIES))
    series = "".join(f".s{i}{{--c:var(--s{i})}}" for i in range(len(SERIES)))
    return f"""<style>
.viz-root{{color-scheme:light;--surface:#fff;--text:#191919;--muted:#666;--grid:#e6e6e6;--axis:#999;{light}
 font:14px system-ui,sans-serif;background:var(--surface);color:var(--text);margin:0;padding:24px}}
@media (prefers-color-scheme:dark){{.viz-root{{color-scheme:dark;--surface:#191919;--text:#efefef;--muted:#9c9c9c;
 --grid:#2e2e2e;--axis:#666;{dark}}}}}
{series}
h1{{font-size:20px;margin:0 0 4px}} h2{{font-size:16px;margin:28px 0 8px}} p{{color:var(--muted);margin:4px 0}}
.charts{{display:flex;flex-wrap:wrap;gap:16px}} figure{{margin:0}} figcaption{{font-weight:600;margin-bottom:4px}}
.legend{{display:flex;gap:16px;margin:8px 0;flex-wrap:wrap}} .legend span::before{{content:"";display:inline-block;
 width:14px;height:3px;border-radius:2px;background:var(--c);vertical-align:middle;margin-right:6px}}
.grid{{stroke:var(--grid);stroke-width:1}} .axis{{stroke:var(--axis)}} .tick,.label{{fill:var(--muted);font-size:11px}}
.line{{fill:none;stroke:var(--c);stroke-width:2;stroke-linejoin:round}} .line:hover{{stroke-width:4}}
.band{{fill:var(--c);opacity:.15;stroke:none}} .dot{{fill:var(--c);stroke:var(--surface);stroke-width:2}}
.median{{stroke:var(--text);stroke-width:2}}
table{{border-collapse:collapse;margin-top:8px}} td,th{{padding:4px 10px;text-align:right;border-bottom:1px solid var(--grid)}}
th{{color:var(--muted);font-weight:500}} td:first-child,th:first-child{{text-align:left}}
</style>"""


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = sys.argv[1]
    runs_all = read_csv(os.path.join(path, "runs.csv"))
    if not runs_all:
        sys.exit(f"no runs in {path}/runs.csv")
    traces = defaultdict(list)
    for t in read_csv(os.path.join(path, "traces.csv")):
        traces[(t["planner"], t["scene"], t["seed"])].append((float(t["seconds"]), float(t["cost"])))
    summary = read_csv(os.path.join(path, "summary.csv"))
    planners = list(OrderedDict.fromkeys(r["planner"] for r in runs_all))
    color = {p: i % len(SERIES) for i, p in enumerate(planners)}   # follows the planner, in every scene
    times = [solve_time(r) for r in runs_all if r["solved"] == "1"] + [t for v in traces.values() for t, _ in v]
    limit = time_limit(path) or max([float(r["seconds"]) for r in runs_all] + [1e-3])
    tmin = 10 ** math.floor(math.log10(max(min([t for t in times if t > 0], default=limit / 100), limit * 1e-6)))

    by_scene = OrderedDict()
    for r in runs_all:
        by_scene.setdefault(r["scene"], []).append(r)
    if len(by_scene) > 1:
        by_scene["all"] = runs_all

    name = os.path.basename(os.path.normpath(path))
    body = [f"<h1>Benchmark {html.escape(name)}</h1><p>{len(runs_all)} runs, limit {fmt_time(limit)} per run. "
            "Times are to the first solution.</p>"]
    for scene, rs in by_scene.items():
        runs = OrderedDict((p, [r for r in rs if r["planner"] == p]) for p in planners)
        runs = OrderedDict((p, v) for p, v in runs.items() if v)
        ps = list(runs)
        body.append(f"<h2>{'All scenes' if scene == 'all' else 'Scene ' + html.escape(scene)}</h2>")
        body.append('<div class="legend">' + "".join(
            f'<span class="s{color[p]}">{html.escape(p)}</span>' for p in ps) + "</div>")
        charts = [chart_solved(ps, color, runs, limit, tmin), chart_cost(ps, color, runs, traces, limit, tmin),
                  chart_length(ps, color, runs)]
        body.append('<div class="charts">' + "".join(c.svg() for c in charts if c) + "</div>")
        rows = [s for s in summary if s["scene"] == scene]
        if rows:
            body.append("<table><tr><th>planner</th><th>solved</th><th>median s</th><th>q25 s</th><th>q75 s</th>"
                        "<th>path length</th><th>iterations</th></tr>" + "".join(
                f"<tr><td>{html.escape(s['planner'])}</td><td>{s['solved']}/{s['runs']}</td>"
                f"<td>{'> ' if s['time_median_censored'] == '1' else ''}{float(s['time_median']):.3g}</td>"
                f"<td>{float(s['time_q25']):.3g}</td><td>{float(s['time_q75']):.3g}</td>"
                f"<td>{float(s['path_length_mean']):.2f}</td><td>{float(s['iterations_median']):.0f}</td></tr>"
                for s in rows) + "</table>")
    out = os.path.join(path, "report.html")
    with open(out, "w") as f:
        f.write(f'<!DOCTYPE html><html><head><meta charset="utf-8"><title>Benchmark {html.escape(name)}</title>'
                f'{style()}</head><body class="viz-root">{"".join(body)}</body></html>')
    print(out)


if __name__ == "__main__":
    main()
