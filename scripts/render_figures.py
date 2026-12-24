"""Render the README from an actual benchmark MAT, FIS and amplitude CSV.

From the project root, run run_gimbal() and run_amplitude_study() first.
See docs/experiments.md for the distinction between the two noise sources.
"""
import argparse
import csv
from pathlib import Path
import re

import matplotlib as mpl
mpl.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap, TwoSlopeNorm
from matplotlib.ticker import ScalarFormatter
import numpy as np
from scipy.io import loadmat

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
INK, PLOT, GRID = "#091321", "#0e1d30", "#243951"
WHITE, TEXT, DIM = "#f1f7ff", "#b7c9dd", "#829ab7"
MINT, GOLD, BLUE, PINK = "#42ebca", "#ffb560", "#78abff", "#dc99ff"
mpl.rcParams.update({
    "figure.facecolor": INK, "axes.facecolor": PLOT, "axes.edgecolor": GRID,
    "text.color": WHITE, "xtick.color": TEXT, "ytick.color": TEXT,
    "axes.labelcolor": TEXT, "font.family": "DejaVu Sans", "font.size": 12,
    "axes.axisbelow": True, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": .7, "xtick.major.size": 0, "ytick.major.size": 0,
    "lines.solid_capstyle": "round", "axes.unicode_minus": True,
    "path.simplify": False,
})


def label(fig, x, y, text, size=12, color=WHITE, bold=False, right=False, mono=False):
    return fig.text(x, y, text, color=color, size=size, va="center",
                    ha="right" if right else "left", weight="bold" if bold else "normal",
                    family="DejaVu Sans Mono" if mono else "DejaVu Sans")


def save(fig, folder, stem):
    fig.savefig(folder / (stem + ".png"), dpi=156, facecolor=INK)
    plt.close(fig)


def axes(fig, box, xlim, ylim, xticks, yticks, fs=12):
    ax = fig.add_axes(box, xlim=xlim, ylim=ylim)
    ax.set_xticks(xticks)
    ax.set_yticks(yticks)
    ax.tick_params(labelsize=fs, pad=7)
    return ax


def replay(ref, folder, animate):
    """Closed-loop LOS trajectory, shown with uniform time steps in slow motion."""
    t = ref["stimulus"]["t"]
    ix = np.flatnonzero((t >= 1.4 - 1e-8) & (t <= 1.6 + 1e-8))
    assert len(ix) == 201
    ms = np.arange(len(ix)) - 100
    pitch, roll = ref["runs"][3]["los"][:, ix] * 1e3
    fig = plt.figure(figsize=(13.6, 4.95), dpi=100)
    label(fig, .034, .918, "LINE OF SIGHT", 16, MINT, True)
    label(fig, .253, .918, "Mamdani PID   /   Isolation on", 14, WHITE, True)
    label(fig, .963, .918, "D    ·    SEED 42    /    1 kHz", 12, TEXT, right=True, mono=True)
    a = axes(fig, [.062, .181, .225, .618], (-6, 6), (-6, 6), [-4, 0, 4], [-4, 0, 4])
    a.set_aspect("equal")
    a.set_xlabel("Pitch  (mrad)", labelpad=6)
    a.set_ylabel("Roll  (mrad)", labelpad=5)
    for rad in [2, 4, 6]:
        a.add_patch(plt.Circle((0, 0), rad, color="#314d6a", lw=.9, ls="--", fill=False))
    a.axhline(0, color="#476581", lw=.9)
    a.axvline(0, color="#476581", lw=.9)
    a.plot(pitch, roll, color="#40607d", lw=1.35)
    pts = np.c_[pitch, roll]
    segments = np.stack([pts[:-1], pts[1:]], axis=1)
    trail = LineCollection([], linewidths=2.45, capstyle="round", zorder=3)
    a.add_collection(trail)
    head, = a.plot([], [], "o", ms=8, mec=MINT, mew=2, mfc=WHITE, zorder=5)
    ax = axes(fig, [.366, .181, .597, .618], (-100, 100), (-6, 6),
              np.arange(-100, 101, 25), [-5, -2.5, 0, 2.5, 5])
    ax.set_ylabel("LOS error  (mrad)", labelpad=7)
    ax.set_xlabel("Time from first burst centre  (ms)", labelpad=6)
    ax.axhline(0, color="#55708c", lw=1)
    ax.axvspan(-12, 12, color=BLUE, alpha=.062)
    markers, numbers = [], []
    for y, color, x, name in [(pitch, MINT, .366, "Pitch"), (roll, GOLD, .587, "Roll")]:
        ax.plot(ms, y, lw=2.5, color=color)
        label(fig, x, .846, name, 13, color, True)
        numbers.append(label(fig, x + .055, .846, "", 12, TEXT, mono=True))
        markers.append(ax.plot([], [], "o", ms=7.5, mec=WHITE, mew=1, mfc=color, zorder=5)[0])
    clock = label(fig, .963, .846, "", 13, WHITE, right=True, mono=True)
    cursor = ax.axvline(0, color=WHITE, alpha=.85, lw=1.1, zorder=4)
    cmap = LinearSegmentedColormap.from_list("trail", ["#435f8e", BLUE, MINT, "#bbfff6"])

    def update(i):
        j = max(0, i - 68)
        trail.set_segments(segments[j:i])
        trail.set_color(cmap(np.linspace(.02, 1, i - j)))
        head.set_data([pitch[i]], [roll[i]])
        cursor.set_xdata([ms[i]] * 2)
        clock.set_text(f"t = {t[ix[i]]:.3f} s")
        for y, dot, number in zip([pitch, roll], markers, numbers):
            dot.set_data([ms[i]], [y[i]])
            number.set_text(f"{y[i]:+5.2f} mrad")
        return [head, trail, cursor, clock] + markers + numbers

    update(104)
    fig.savefig(folder / "motion.png", dpi=150)
    if animate:
        anim = FuncAnimation(fig, update, frames=list(range(0, 201, 4)) + [200] * 6,
                             interval=80, cache_frame_data=False)
        anim.save(folder / "motion.gif", writer=PillowWriter(fps=12.5), dpi=100)
    plt.close(fig)


def gallery(ref, c, folder):
    stim, runs = ref["stimulus"], ref["runs"]
    t = stim["t"]
    a, b, _, d = runs[:4]
    for i, (name, title, unit, ymax) in enumerate([
            ("base", "Base motion", "mrad", 22),
            ("mount", "Isolation", "mrad", 22),
            ("torque", "Motor torque", "mN·m", 40)]):
        fig = plt.figure(figsize=(6.4, 4.65))
        label(fig, .047, .893, f"0{i+1}", 20, MINT, True, mono=True)
        label(fig, .168, .893, title, 21, WHITE, True)
        label(fig, .948, .893, unit, 17, TEXT, right=True)
        lim = (0, 5) if i == 0 else (1.4, 1.6)
        ticks = range(6) if i == 0 else [1.4, 1.5, 1.6]
        yt = 20 if i != 2 else 30
        ax = axes(fig, [.137, .202, .798, .567], lim, (-ymax, ymax), ticks, [-yt, 0, yt], 16)
        if i == 0:
            for center in c["burstTimes"]:
                ax.axvspan(center-.1, center+.1, color=GOLD, alpha=.2)
            ax.plot(t, stim["base"][0] * 1e3, color=BLUE, lw=1.35)
            label(fig, .137, .049, "Pitch", 15, BLUE, True)
            label(fig, .935, .049, "Time  (s)", 15, TEXT, right=True)
        else:
            if i == 1:
                x, y = a["los"][0] * 1e3, b["los"][0] * 1e3
                names, colors = ("A   Off", "B   On"), (BLUE, MINT)
            else:
                x, y = [z["current"][0] * c["Ktm"] * 1e3 for z in (b, d)]
                names, colors = ("B   PID", "D   Mamdani"), (MINT, GOLD)
            for ydata, col, left, text in zip((x, y), colors, (.137, .390), names):
                ax.plot(t, ydata, color=col, lw=3)
                label(fig, left, .049, text, 15, col, True)
            label(fig, .935, .049, "t  (s)", 15, TEXT, right=True)
        save(fig, folder, name)


def frequency(ref, s, folder):
    a, b, _, d = ref["runs"][:4]
    lin = s["linear"]
    fig = plt.figure(figsize=(13.6, 8.45))
    label(fig, .037, .937, "Pitch power spectral density", 20, WHITE, True)
    label(fig, .96, .937, "15–45 Hz     /     SEED 42", 13, GOLD, True, right=True, mono=True)
    label(fig, .101, .871, "Base input", 13, TEXT, True)
    label(fig, .311, .871, "B   Fixed PID", 13, MINT, True)
    label(fig, .548, .871, "D   Mamdani PID", 13, GOLD, True)
    label(fig, .96, .871, "Hann window", 13, TEXT, right=True)
    ax = fig.add_axes([.101, .54, .854, .284], ylim=(-150, 25))
    low = fig.add_axes([.101, .103, .854, .26], ylim=(-9.2, 5.3))
    for p in (ax, low):
        p.set_xscale("log")
        p.set_xlim(2, 90)
        p.set_xticks([2, 3, 5, 8.5, 15, 24, 37, 45, 60, 90])
        p.get_xaxis().set_major_formatter(ScalarFormatter())
        p.set_xticklabels(["2", "3", "5", "8.5", "15", "24", "37", "45", "60", "90"])
        p.tick_params(axis="both", which="both", length=0, pad=7, labelsize=12)
        p.axvspan(*s["cfg"]["band"], color=GOLD, alpha=.095)
        for edge in s["cfg"]["band"]:
            p.axvline(edge, color=GOLD, alpha=.69, lw=1, ls="--")
    ax.set_yticks([-150, -125, -100, -75, -50, -25, 0, 25])
    ax.set_ylabel("dB re 1 mrad²/Hz", labelpad=12)
    for run, idx, color, style, w in [(a, 0, TEXT, "--", 1.9), (b, 2, MINT, "-", 2.35),
                                      (d, 2, GOLD, (0, (2, 3)), 1.95)]:
        m = run["metrics"]
        f = m["freq"]
        keep = (f > 1) & (f < 100)
        power = m["psd"][idx, keep] * 1e6
        ax.plot(f[keep], 10*np.log10(np.maximum(1e-30, power)), color=color, lw=w, ls=style)
    label(fig, .037, .422, "Fixed PID sensitivity", 20, WHITE, True)
    label(fig, .506, .422, "Pitch", 13, MINT, True)
    label(fig, .612, .422, "Roll", 13, GOLD, True)
    label(fig, .96, .422, "Independent axes", 13, TEXT, right=True)
    low.set_yticks([-8, -4, 0, 4])
    low.axhline(0, lw=1.1, color=DIM, ls="--")
    low.set_xlabel("Frequency  (Hz)", labelpad=10)
    low.set_ylabel("20 log₁₀ |S|  (dB)", labelpad=12)
    for i, color in enumerate([MINT, GOLD]):
        low.plot(lin["freq"], lin["sensitivityDb"][i], lw=2.55, ls=["-", "--"][i], color=color)
    save(fig, folder, "frequency")


def infer_fis(path, inputs):
    """Independent check of the exported 49-rule, triangular Mamdani system."""
    fis = path.read_text(encoding="utf-8")
    rules = re.findall(r"(\d) (\d), (\d) (\d) (\d) \(1\) : 1", fis)
    if len(rules) != 49 or len(set(r[:2] for r in rules)) != 49:
        raise ValueError("Expected exactly 49 input pairs")
    r = np.asarray(rules, dtype=int) - 1
    mf = np.array([list(map(float, q.split())) for q in
                   re.findall(r"'trimf',\[(.+)\]", fis)]).reshape((5, 7, 3))
    limits = np.array([list(map(float, q.split())) for q in re.findall(r"Range=\[(.+)\]", fis)])

    def tri(samples, triangles):
        a, b, c = triangles.T
        left = (samples[:, None] - a) / (b - a)
        right = (c - samples[:, None]) / (c - b)
        return np.maximum(0, np.minimum(left, right))

    x = np.clip(inputs, *limits[:2].T)
    strength = np.minimum(tri(x[:, 0], mf[0])[:, r[:, 0]], tri(x[:, 1], mf[1])[:, r[:, 1]])
    values = []
    for k in range(2, 5):
        grid = np.linspace(*limits[k], 121)
        shapes = tri(grid, mf[k])
        h = np.stack([strength[:, r[:, k] == j].max(1) for j in range(7)], axis=1)
        curve = np.zeros((len(x), len(grid)))
        for j in range(7):
            np.maximum(curve, np.minimum(shapes[:, j], h[:, j, None]), out=curve)
        values.append(curve @ grid / curve.sum(axis=1))
    return np.column_stack(values)


def scheduler(ref, c, folder):
    path = RESULTS / "scheduler_mamdani.fis"
    d = ref["runs"][3]
    alpha = c["N_deriv"] * c["dt"] / (1 + c["N_deriv"] * c["dt"])
    # Reconstruct filtered error rate for both axes as an independent export check.
    for axis in range(2):
        error = -d["state"][10+2*axis] - ref["stimulus"]["noise"][axis]
        v = 0.
        rate = []
        for step in np.diff(error, prepend=0):
            v += alpha*(step/c["dt"] - v)
            rate.append(v)
        gains = infer_fis(path, np.c_[error, rate]) + [c["Kp0"], c["Ki0"], c["Kd0"]]
        np.testing.assert_allclose(gains, d["gains"][axis].T, atol=1e-9, rtol=0)
    e, rate = np.meshgrid(np.linspace(-2, 2, 121), np.linspace(-50, 50, 121))
    z = infer_fis(path, np.c_[e.ravel(), rate.ravel()] / 1e3)
    cmap = LinearSegmentedColormap.from_list("gain", [BLUE, "#434d9f", "#19233b", "#107678", MINT])
    fig = plt.figure(figsize=(13.6, 5.64))
    label(fig, .036, .909, "Mamdani gain adjustments", 20, WHITE, True)
    label(fig, .965, .909, "49 RULES    /    121 CENTROID SAMPLES", 12, MINT, True, True, True)
    for j, (span, name) in enumerate(zip(c["outputSpan"], ["ΔKₚ", "ΔKᵢ", "ΔKᴅ"])):
        x = .078 + j*.314
        ax = axes(fig, [x, .295, .249, .486], (-2, 2), (-50, 50),
                  [-2, -1, 0, 1, 2], [-50, -25, 0, 25, 50], 11)
        ax.grid(False)
        a = z[:, j].reshape(e.shape)
        im = ax.pcolormesh(e, rate, a, cmap=cmap, shading="gouraud",
                           norm=TwoSlopeNorm(0, -span, span))
        ax.contour(e, rate, a, levels=span*np.arange(-.8, .9, .2), colors=WHITE,
                   alpha=.34, linewidths=.68, linestyles="solid")
        ax.set_title(name, color=WHITE, weight="bold", size=15, pad=6)
        if j == 0:
            ax.set_ylabel("Filtered rate  (mrad/s)", labelpad=7)
        ax.set_xlabel("Error  (mrad)", labelpad=4)
        bar = fig.colorbar(im, cax=fig.add_axes([x, .104, .249, .023]),
                           orientation="horizontal", ticks=[-span, 0, span])
        bar.ax.tick_params(labelsize=11, pad=5)
    save(fig, folder, "gains")


def sweep(folder):
    with (RESULTS / "amplitude_sweep.csv").open(encoding="utf-8-sig", newline="") as f:
        records = list(csv.DictReader(f))
    assert len(records) == 15 and all(r["seed"] == "42" for r in records)
    scale = np.array([.50, .75, 1, 1.25, 1.5])
    rows = {(float(r["scale"]), r["case"]): r for r in records}

    def data(case, axis):
        return np.array([float(rows[s, case][axis+"_rms_mrad"]) for s in scale])

    fig = plt.figure(figsize=(13.6, 5.45))
    label(fig, .036, .91, "Base amplitude sweep", 20, WHITE, True)
    label(fig, .963, .91, "5 LEVELS   /   3 CONTROLLERS   /   REPLAY 42", 12, GOLD, True, True, True)
    ax = axes(fig, [.076, .173, .378, .515], (.44, 1.56), (.36, 1.78), scale,
              [.5, .75, 1, 1.25, 1.5, 1.75], 11)
    bx = axes(fig, [.574, .173, .378, .515], (.44, 1.56), (-1, 30), scale, [0, 5, 10, 15, 20, 25, 30], 11)
    label(fig, .076, .786, "D   Mamdani PID", 14, WHITE, True)
    label(fig, .325, .786, "Pitch", 12, MINT, True)
    label(fig, .402, .786, "Roll", 12, GOLD, True)
    label(fig, .574, .786, "Pitch vs. fixed PID", 14, WHITE, True)
    label(fig, .792, .786, "D − B", 12, BLUE, True)
    label(fig, .902, .786, "F − B", 12, PINK, True)
    for p in (ax, bx):
        p.set_xticklabels([f"{v:g}×" for v in scale])
        p.set_xlabel("Base motion scale", labelpad=8)
        p.axvline(1, color=DIM, ls=":", lw=1.35)
    ax.axhline(1, color=TEXT, ls="--", lw=1.25)
    ax.text(.485, 1.042, "1 mrad", color=TEXT, size=11)
    ax.set_ylabel("LOS RMS  (mrad)", labelpad=9)
    bx.set_ylabel("Extra pitch RMS  (µrad)", labelpad=9)
    for key, color, marker in [("pitch", MINT, "o"), ("roll", GOLD, "s")]:
        ax.plot(scale, data("D", key), color=color, lw=2.6, marker=marker, markersize=7)
    for key, color, marker in [("D", BLUE, "o"), ("F", PINK, "D")]:
        extra = (data(key, "pitch") - data("B", "pitch"))*1000
        bx.plot(scale, extra, color=color, lw=2.6, marker=marker, markersize=7)
    save(fig, folder, "amplitude")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mat", type=Path, default=RESULTS / "gimbal_run.mat")
    parser.add_argument("--out", type=Path, default=ROOT / "docs" / "figures")
    parser.add_argument("--static", action="store_true", help="Skip GIF rendering")
    args = parser.parse_args()
    d = loadmat(args.mat, simplify_cells=True)
    ref, s = d["reference"], d["summary"]
    c = s["cfg"]
    assert s["checks"]["passed"] and ref["stimulus"]["seed"] == 42
    assert s["labels"] == "ABCDEF" and np.allclose(c["band"], [15, 45])
    assert c["dt"] == .001 and c["duration"] == 5 and c["burstTimes"][0] == 1.5
    for i, run in enumerate(ref["runs"]):
        m = run["metrics"]
        trace = run["los"][:, ref["stimulus"]["t"] >= c["settle"]]
        np.testing.assert_allclose(1000*np.sqrt((trace**2).mean(axis=1)), s["rms"][i, :, 0])
        mask = (m["freq"] >= 15) & (m["freq"] <= 45)
        p = m["psd"][:, mask].sum(axis=1)
        np.testing.assert_allclose(10*np.log10(p[:2]/p[2:]), m["bandDb"])
    args.out.mkdir(parents=True, exist_ok=True)
    scheduler(ref, c, args.out)
    sweep(args.out)
    gallery(ref, c, args.out)
    frequency(ref, s, args.out)
    replay(ref, args.out, not args.static)
    print("Verified RMS, spectral ratios and Mamdani gain trajectories.")
    print(f"Figures saved to {args.out}")


if __name__ == "__main__":
    main()
