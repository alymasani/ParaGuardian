#!/usr/bin/env python3
"""Render the vertical-estimator benchmark as SVG charts (standard library only).

    python3 Tools/vertical_bench/plot.py <bench_out_dir>

Reads timeseries_*.csv / metrics.csv / outages.csv written by vertical_bench and writes
plot_*.svg next to them. Colours: 3-state = blue, 4-state aero off = grey (identical to 3-state
by construction), 4-state aero on = orange, truth = black.
"""
import csv
import math
import os
import sys
from collections import defaultdict

COL = {"truth": "#111111", "3-state": "#1f6fd1", "4-state aero off": "#9a9a9a", "4-state aero on": "#e8740c",
       "w truth": "#111111", "w aero on": "#e8740c"}
MODES = ["3-state", "4-state aero off", "4-state aero on"]


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def nice_ticks(lo, hi, n=5):
    if hi <= lo:
        hi = lo + 1
    span = hi - lo
    step = 10 ** math.floor(math.log10(span / n))
    for m in (1, 2, 2.5, 5, 10):
        if span / (step * m) <= n:
            step *= m
            break
    start = math.floor(lo / step) * step
    ticks, t = [], start
    while t <= hi + 1e-9:
        if t >= lo - 1e-9:
            ticks.append(round(t, 10))
        t += step
    return ticks


class Svg:
    def __init__(self, w=900, h=320):
        self.w, self.h, self.items = w, h, []

    def add(self, s):
        self.items.append(s)

    def text(self, x, y, s, size=12, anchor="start", color="#222", weight="normal"):
        s = s.replace("&", "&amp;").replace("<", "&lt;")
        self.add(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{anchor}" fill="{color}" '
                 f'font-family="Helvetica,Arial,sans-serif" font-weight="{weight}">{s}</text>')

    def save(self, path):
        with open(path, "w") as f:
            f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" '
                    f'viewBox="0 0 {self.w} {self.h}"><rect width="100%" height="100%" fill="white"/>')
            f.write("\n".join(self.items))
            f.write("</svg>\n")


def line_chart(path, title, xs, series, ylabel, xlabel="time (s)", shade=None, w=900, h=320):
    """series: list of (label, ys, colour, dashed)."""
    svg = Svg(w, h)
    L, R, T, B = 70, 180, 36, 46
    pw, ph = w - L - R, h - T - B
    vals = [y for _, ys, _, _ in series for y in ys if y is not None and math.isfinite(y)]
    lo, hi = min(vals), max(vals)
    pad = 0.05 * (hi - lo or 1)
    lo, hi = lo - pad, hi + pad
    x0, x1 = xs[0], xs[-1]
    X = lambda x: L + (x - x0) / (x1 - x0) * pw
    Y = lambda y: T + (hi - y) / (hi - lo) * ph
    svg.text(L, 22, title, 15, weight="bold")
    for a, b in shade or []:
        svg.add(f'<rect x="{X(a):.1f}" y="{T}" width="{X(b) - X(a):.1f}" height="{ph}" fill="#fde2e2"/>')
    for t in nice_ticks(lo, hi):
        svg.add(f'<line x1="{L}" x2="{L + pw}" y1="{Y(t):.1f}" y2="{Y(t):.1f}" stroke="#e6e6e6"/>')
        svg.text(L - 6, Y(t) + 4, f"{t:g}", 11, "end", "#555")
    for t in nice_ticks(x0, x1, 8):
        svg.text(X(t), T + ph + 16, f"{t:g}", 11, "middle", "#555")
    svg.add(f'<rect x="{L}" y="{T}" width="{pw}" height="{ph}" fill="none" stroke="#999"/>')
    svg.text(L + pw / 2, h - 8, xlabel, 12, "middle", "#333")
    svg.add(f'<text x="16" y="{T + ph / 2:.1f}" font-size="12" fill="#333" text-anchor="middle" '
            f'font-family="Helvetica,Arial,sans-serif" transform="rotate(-90 16 {T + ph / 2:.1f})">{ylabel}</text>')
    for i, (label, ys, colour, dashed) in enumerate(series):
        pts = " ".join(f"{X(x):.1f},{Y(y):.1f}" for x, y in zip(xs, ys) if y is not None and math.isfinite(y))
        dash = ' stroke-dasharray="5,3"' if dashed else ""
        svg.add(f'<polyline points="{pts}" fill="none" stroke="{colour}" stroke-width="1.6"{dash}/>')
        ly = T + 14 + i * 18
        svg.add(f'<line x1="{L + pw + 12}" x2="{L + pw + 34}" y1="{ly - 4}" y2="{ly - 4}" stroke="{colour}" stroke-width="2.5"{dash}/>')
        svg.text(L + pw + 40, ly, label, 11)
    svg.save(path)


def bar_chart(path, title, groups, values, ylabel, w=980, h=360, log=False):
    """values: {mode: [value per group]}"""
    svg = Svg(w, h)
    L, R, T, B = 70, 20, 50, 110
    pw, ph = w - L - R, h - T - B
    allv = [v for m in MODES for v in values[m] if v is not None]
    hi = max(allv) * 1.1
    lo = 0.0
    f = (lambda v: math.log10(max(v, 1e-3))) if log else (lambda v: v)
    if log:
        lo, hi = math.floor(f(min(allv))), math.ceil(f(hi))
    Y = lambda v: T + (hi - f(v)) / (hi - lo) * ph
    svg.text(L, 22, title, 15, weight="bold")
    ticks = range(int(lo), int(hi) + 1) if log else nice_ticks(lo, hi)
    for t in ticks:
        yy = T + (hi - t) / (hi - lo) * ph
        svg.add(f'<line x1="{L}" x2="{L + pw}" y1="{yy:.1f}" y2="{yy:.1f}" stroke="#e6e6e6"/>')
        svg.text(L - 6, yy + 4, f"{10 ** t:g}" if log else f"{t:g}", 11, "end", "#555")
    gw = pw / len(groups)
    bw = gw * 0.8 / len(MODES)
    for gi, g in enumerate(groups):
        for mi, m in enumerate(MODES):
            v = values[m][gi]
            x = L + gi * gw + gw * 0.1 + mi * bw
            y = Y(v)
            svg.add(f'<rect x="{x:.1f}" y="{y:.1f}" width="{bw - 1:.1f}" height="{T + ph - y:.1f}" fill="{COL[m]}"/>')
        cx = L + gi * gw + gw / 2
        svg.add(f'<text x="{cx:.1f}" y="{T + ph + 12}" font-size="11" fill="#333" text-anchor="end" '
                f'font-family="Helvetica,Arial,sans-serif" transform="rotate(-35 {cx:.1f} {T + ph + 12})">{g}</text>')
    svg.add(f'<rect x="{L}" y="{T}" width="{pw}" height="{ph}" fill="none" stroke="#999"/>')
    for mi, m in enumerate(MODES):
        x = L + 10 + mi * 170
        svg.add(f'<rect x="{x}" y="32" width="12" height="10" fill="{COL[m]}"/>')
        svg.text(x + 16, 41, m, 11)
    svg.add(f'<text x="16" y="{T + ph / 2:.1f}" font-size="12" fill="#333" text-anchor="middle" '
            f'font-family="Helvetica,Arial,sans-serif" transform="rotate(-90 16 {T + ph / 2:.1f})">{ylabel}</text>')
    svg.save(path)


def main(out):
    metrics = read_csv(os.path.join(out, "metrics.csv"))
    scen = []
    for r in metrics:
        if r["scenario"] not in scen:
            scen.append(r["scenario"])
    agg = defaultdict(list)
    for r in metrics:
        agg[(r["scenario"], r["mode"], "v")].append(float(r["v_rmse"]))
        agg[(r["scenario"], r["mode"], "h")].append(float(r["h_rmse"]))
    mean = lambda xs: sum(xs) / len(xs)
    for key, label, fname in (("v", "vertical velocity RMSE (m/s)", "plot_velocity_rmse.svg"),
                              ("h", "altitude RMSE (m, log scale)", "plot_altitude_rmse.svg")):
        values = {m: [mean(agg[(s, m, key)]) for s in scen] for m in MODES}
        bar_chart(os.path.join(out, fname), f"{label.split(' (')[0]} by scenario (mean over seeds)", scen, values,
                  label, log=(key == "h"))

    outs = read_csv(os.path.join(out, "outages.csv"))
    og = defaultdict(list)
    order = []
    for r in outs:
        og[(r["scenario"], r["seed"], r["mode"])].append(float(r["h_end"]))
    labels, values = [], {m: [] for m in MODES}
    for s in scen:
        seeds = sorted({k[1] for k in og if k[0] == s})
        if not seeds:
            continue
        n = len(og[(s, seeds[0], MODES[0])])
        lengths = [float(r["length_s"]) for r in outs if r["scenario"] == s and r["seed"] == seeds[0] and r["mode"] == MODES[0]]
        for k in range(n):
            labels.append(f"{s} #{k + 1} ({lengths[k]:.0f}s)")
            for m in MODES:
                values[m].append(mean([og[(s, sd, m)][k] for sd in seeds]))
    if labels:
        bar_chart(os.path.join(out, "plot_outage_altitude_error.svg"),
                  "altitude error at the END of each baro+GNSS outage (mean over seeds, log scale)", labels, values,
                  "|h error| at outage end (m)", log=True)

    def ts(name):
        rows = read_csv(os.path.join(out, f"timeseries_{name}.csv"))
        col = lambda c: [float(r[c]) if r[c] not in ("nan", "") else None for r in rows]
        return rows, col

    for name in ("thermal", "outages", "outage_airmass_change", "outage_brake_release", "brake_changes"):
        path = os.path.join(out, f"timeseries_{name}.csv")
        if not os.path.exists(path):
            continue
        rows, col = ts(name)
        t = col("t")
        # shade barometer + GNSS outage windows (flag column written by vertical_bench)
        sh, start = [], None
        for r in rows:
            on = r["outage"] == "1"
            if on and start is None:
                start = float(r["t"])
            if not on and start is not None:
                sh.append((start, float(r["t"])))
                start = None
        vt = col("v_true")
        line_chart(os.path.join(out, f"plot_{name}_velocity.svg"), f"{name}: vertical velocity (seed 1)", t,
                   [("truth", vt, COL["truth"], False), ("3-state", col("v3"), COL["3-state"], False),
                    ("4-state aero on", col("v4a"), COL["4-state aero on"], True)], "m/s", shade=sh)
        ht = col("h_true")
        err = lambda c: [None if (a is None or b is None) else a - b for a, b in zip(col(c), ht)]
        line_chart(os.path.join(out, f"plot_{name}_altitude_error.svg"), f"{name}: altitude error (seed 1)", t,
                   [("3-state", err("h3"), COL["3-state"], False), ("4-state aero on", err("h4a"), COL["4-state aero on"], True)],
                   "estimate - truth (m)", shade=sh)
        line_chart(os.path.join(out, f"plot_{name}_airmass.svg"), f"{name}: air-mass vertical velocity w (seed 1)", t,
                   [("w truth", col("w_true"), COL["w truth"], False), ("w aero on", col("w4a"), COL["w aero on"], True)],
                   "m/s", shade=sh)
    print("plots written to", out)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "Docs/vertical_benchmark")
