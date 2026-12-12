#!/usr/bin/env python3
"""Figures 1-9 for the README (PNG, 150 dpi) into docs/figures/.

Inputs are the saved result files only:
  --bench DIR     aero_bench results directory (rt.json, ring.json, mc.json, rt/hist_*, rt/trace_c.csv)
  --mc DIR        aero_mc output with mc_scenarios.csv (run with --per-scenario-csv)
  --ablation DIR  aero_mc --ablate-gate output
  --log FILE      a telemetry log for the trajectory figure, with --refs CSV from `aero_replay refs`

usage: tools/plot.py --bench DIR --mc DIR --ablation DIR --log LOG --refs CSV [--out docs/figures]
Requires matplotlib and numpy (optional dependencies, not part of the C++ build).
"""
import argparse
import csv
import json
import math
import os
import statistics
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import aero_log  # noqa: E402

# Fixed categorical order (never cycled); recessive text and grid.
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({
    "figure.dpi": 150, "savefig.dpi": 150, "font.size": 9, "axes.edgecolor": TEXT2, "axes.labelcolor": TEXT,
    "xtick.color": TEXT2, "ytick.color": TEXT2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "lines.linewidth": 1.6,
    "axes.titlesize": 10, "axes.titleweight": "bold", "axes.axisbelow": True,
})


def kept(v):
    return v[1:] if len(v) > 1 else v


def med(v):
    return statistics.median(kept(v))


def save(fig, out, name):
    p = os.path.join(out, name)
    fig.savefig(p, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(p)


def read_hist(path):
    lo, cnt = [], []
    with open(path) as f:
        for r in csv.DictReader(f):
            lo.append(float(r["lower_ns"]))
            cnt.append(float(r["count"]))
    return np.array(lo), np.array(cnt)


# 1. latency CCDF + stage breakdown -------------------------------------------------------
def fig1(bench, out):
    rt = json.load(open(f"{bench}/rt.json"))
    names = [c["name"] for c in rt["configs"]]
    desc = {c["name"]: c["desc"] for c in rt["configs"]}
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
    for ax, metric in zip(axes[:2], ["tick_to_cmd_ns", "sched_to_cmd_ns"]):
        for i, n in enumerate(names):
            p = f"{bench}/rt/hist_{n}/{metric}.csv"
            if not os.path.exists(p):
                continue
            lo, cnt = read_hist(p)
            tot = cnt.sum()
            ccdf = 1.0 - np.cumsum(cnt) / tot
            keep = ccdf > 0
            ax.step(lo[keep] / 1000.0, ccdf[keep], where="post", color=SERIES[i], label=f"({n}) {desc[n]}")
        ax.set_xscale("log")
        ax.set_yscale("log")
        for q, lab in [(1e-2, "p99"), (1e-3, "p99.9"), (1e-4, "p99.99")]:
            ax.axhline(q, color=TEXT2, lw=0.6, ls=":")
            ax.text(ax.get_xlim()[1] if False else 0.98, q, lab, transform=ax.get_yaxis_transform(), ha="right",
                    va="bottom", color=TEXT2, fontsize=7)
        ax.set_xlabel("latency (us)")
        ax.set_ylabel("fraction of ticks above")
        ax.set_title(metric.replace("_ns", "") + " CCDF (last repetition)")
    h, l = axes[0].get_legend_handles_labels()
    fig.legend(h, l, fontsize=7, loc="lower center", ncol=3, bbox_to_anchor=(0.36, -0.1))
    # stacked stage breakdown for config (c)
    c = next(c for c in rt["configs"] if c["name"] == "c")
    stages = list(kept(c["reps"])[0]["latency_ns"]["stage_ns"].keys())
    ax = axes[2]
    for j, pct in enumerate(["p50", "p99"]):
        bottom = 0.0
        for k, s in enumerate(stages):
            v = med([r["latency_ns"]["stage_ns"][s][pct] for r in c["reps"]]) / 1000.0
            ax.bar(j, v, bottom=bottom, color=SERIES[k], width=0.55, edgecolor="white", linewidth=1.5,
                   label=s if j == 0 else None)
            bottom += v
    ax.set_xticks([0, 1], ["p50", "p99"])
    ax.set_ylabel("us (per-stage percentiles, stacked)")
    ax.set_title("Per-stage time, config (c)")
    ax.legend(fontsize=7, loc="upper left")
    fig.suptitle("Fig. 1: real-time loop latency (virtualized host; see SUMMARY.md conditions)", fontsize=10)
    save(fig, out, "fig1_latency_ccdf.png")


# 2. per-tick latency trace ----------------------------------------------------------------
def fig2(bench, out):
    p = f"{bench}/rt/trace_c.csv"
    t, v = [], []
    with open(p) as f:
        for r in csv.DictReader(f):
            t.append(int(r["tick"]))
            v.append(float(r["tick_to_cmd_ns"]) / 1000.0)
    t = np.array(t) / 1000.0
    v = np.array(v)
    fig, ax = plt.subplots(figsize=(10, 3.2))
    ax.plot(t, v, color=SERIES[0], lw=0.5)
    ax.set_yscale("log")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("tick_to_cmd (us)")
    ax.set_title("Fig. 2: per-tick tick_to_cmd latency, config (c), one run")
    save(fig, out, "fig2_latency_trace.png")


# 3. ring throughput -------------------------------------------------------------------------
def fig3(bench, out):
    ring = json.load(open(f"{bench}/ring.json"))
    order = ["default", "no_cached_index", "unpadded", "seq_cst", "mutex_deque"]
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.6))
    for ax, payload in zip(axes, [64, 704]):
        vals = []
        for n in order:
            v = next(v for v in ring["variants"] if v["name"] == n and v["payload_bytes"] == payload)
            vals.append(med([r["items_per_s"] for r in v["reps"]]) / 1e6)
        bars = ax.bar(range(len(order)), vals, color=[SERIES[0]] + [SERIES[1]] * 3 + [SERIES[7]], width=0.6)
        for b, x in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2, x, f"{x:.3g}", ha="center", va="bottom", fontsize=7, color=TEXT)
        ax.set_xticks(range(len(order)), order, rotation=20, fontsize=8)
        ax.set_ylabel("M items/s (median)")
        ax.set_title(f"{payload}-byte items")
    fig.suptitle("Fig. 3: SPSC ring throughput by variant (blue = default, orange = one ablation, red = mutex + deque)",
                 fontsize=10)
    save(fig, out, "fig3_ring_throughput.png")


# 4. MC ladder ---------------------------------------------------------------------------------
def fig4(bench, out):
    mc = json.load(open(f"{bench}/mc.json"))
    n = mc["scenarios"]
    hw = mc["hardware_threads"]
    levels = sorted({c["level"] for c in mc["ladder"]})
    fig, axes = plt.subplots(1, 2, figsize=(12, 3.8))
    for k, t in enumerate([1, hw]):
        w = {c["level"]: med([r["wall_s"] for r in c["reps"]]) for c in mc["ladder"] if c["threads"] == t}
        x = np.arange(len(levels)) + (k - 0.5) * 0.38
        sps = [n / w[L] for L in levels]
        axes[0].bar(x, sps, width=0.36, color=SERIES[k], label=f"{t} thread" + ("s" if t > 1 else ""))
        sp = [w[0] / w[L] for L in levels]
        axes[1].bar(x, sp, width=0.36, color=SERIES[k], label=f"{t} thread" + ("s" if t > 1 else ""))
        for xi, s in zip(x, sp):
            axes[1].text(xi, s, f"{s:.1f}", ha="center", va="bottom", fontsize=6.5, color=TEXT)
    for ax in axes:
        ax.set_xticks(range(len(levels)), [f"L{L}" for L in levels])
        ax.legend(fontsize=8)
    axes[0].set_ylabel("scenarios / s")
    axes[0].set_title(f"Throughput ({n} scenarios x {mc['horizon_s']:g} s)")
    axes[1].set_ylabel("speedup vs L0 (same thread count)")
    axes[1].set_title("Speedup vs L0")
    fig.suptitle("Fig. 4: Monte Carlo ladder (L0 naive, L1 mutex queue, L2 atomic groups, L3 structured covariance, "
                 "L4/L5/L6 lanes W=1/4/8)", fontsize=9)
    save(fig, out, "fig4_mc_ladder.png")


# 5. thread scaling ---------------------------------------------------------------------------
def fig5(bench, out):
    mc = json.load(open(f"{bench}/mc.json"))
    pts = sorted((c["threads"], med([r["wall_s"] for r in c["reps"]])) for c in mc["scaling"])
    t = np.array([p[0] for p in pts])
    w = np.array([p[1] for p in pts])
    fig, ax = plt.subplots(figsize=(5.5, 3.8))
    ax.plot(t, w[0] / w, marker="o", ms=6, color=SERIES[0], label="measured")
    ax.plot(t, t, ls="--", color=TEXT2, lw=1, label="linear")
    ax.set_xlabel("threads")
    ax.set_ylabel("speedup vs 1 thread")
    ax.set_xticks(t)
    ax.legend()
    ax.set_title(f"Fig. 5: thread scaling, L{mc['scaling_level']} ({mc['hardware_threads']} vCPUs)")
    save(fig, out, "fig5_thread_scaling.png")


def read_scen(mcdir):
    with open(f"{mcdir}/mc_scenarios.csv") as f:
        return list(csv.DictReader(f))


# 6. tail plot ---------------------------------------------------------------------------------
def fig6(mcdir, out):
    rows = read_scen(mcdir)
    cohorts = sorted({r["cohort_name"] for r in rows}, key=lambda c: (c != "nominal", c))
    fig, ax = plt.subplots(figsize=(8, 4.4))
    for i, c in enumerate(cohorts):
        v = np.sort(np.array([float(r["max_abs_e_h"]) for r in rows if r["cohort_name"] == c]))
        ccdf = 1.0 - np.arange(1, len(v) + 1) / len(v)
        keep = ccdf > 0
        # Eight categorical hues; a ninth cohort is drawn in neutral gray, dashed, never a generated hue.
        color, ls = (SERIES[i], "-") if i < len(SERIES) else (TEXT2, "--")
        ax.step(v[keep], ccdf[keep], where="post", color=color, ls=ls, label=f"{c} (n={len(v)})")
    ax.axvline(150, color=TEXT2, lw=0.8, ls=":")
    ax.text(150, 0.5, " 150 m: control-loss\n termination", fontsize=7, color=TEXT2, va="center")
    ax.set_yscale("log")
    ax.set_xscale("log")
    ax.set_xlabel("max |altitude error| over the run (m)")
    ax.set_ylabel("fraction of scenarios above")
    ax.legend(fontsize=7)
    ax.set_title(f"Fig. 6: tail of max altitude error by cohort ({len(rows)} scenarios)")
    save(fig, out, "fig6_tail_max_abs_e_h.png")


# 7. NEES ----------------------------------------------------------------------------------------
def fig7(mcdir, out):
    rows = read_scen(mcdir)
    v = np.array([float(r["mean_nees"]) for r in rows if r["cohort_name"] == "nominal" and float(r["mean_nees"]) > 0])
    fig, ax = plt.subplots(figsize=(6.5, 3.8))
    ax.hist(v, bins=40, color=SERIES[0], edgecolor="white", linewidth=1)
    ax.axvline(9, color=TEXT, ls="--", lw=1)
    ax.text(9, ax.get_ylim()[1] * 0.95, " expected 9", color=TEXT, fontsize=8, va="top")
    ax.axvline(v.mean(), color=SERIES[1], lw=1.5)
    ax.text(v.mean(), ax.get_ylim()[1] * 0.85, f" mean {v.mean():.2f}", color=TEXT, fontsize=8, va="top")
    ax.set_xlabel("per-scenario mean NEES (9 truth-observable states)")
    ax.set_ylabel("scenarios")
    ax.set_title(f"Fig. 7: EKF consistency, nominal cohort (n = {len(v)})")
    save(fig, out, "fig7_nees.png")


# 8. gate ablation ---------------------------------------------------------------------------------
def fig8(abl, out):
    d = json.load(open(f"{abl}/mc_summary.json"))
    arms = d["ablation"]["arms"]
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.8))
    ax = axes[0]
    for k, a in enumerate(arms):
        r = a["failure_rate"]
        ax.bar(k, r["est"] * 100, width=0.6, color=SERIES[k])
        ax.errorbar(k, r["est"] * 100, yerr=[[(r["est"] - r["lo"]) * 100], [(r["hi"] - r["est"]) * 100]],
                    color=TEXT, lw=1, capsize=4)
        ax.text(k, r["hi"] * 100, f"{a['failures']} / {d['scenarios']}", ha="center", va="bottom", fontsize=7.5,
                color=TEXT)
    ax.set_xticks(range(len(arms)), [a["name"] for a in arms])
    ax.set_ylabel("failure rate (%), Wilson 95% CI")
    ax.set_title("Failure rate by arm")
    ax = axes[1]
    for k, a in enumerate(arms):
        ax.bar(k, a["p99_max_abs_e_h"], width=0.6, color=SERIES[k])
        ax.text(k, a["p99_max_abs_e_h"], f"{a['p99_max_abs_e_h']:.0f}", ha="center", va="bottom", fontsize=7.5)
    ax.set_xticks(range(len(arms)), [a["name"] for a in arms])
    ax.set_ylabel("p99 of max altitude error (m)")
    ax.set_title("Altitude-error tail by arm")
    fig.suptitle(f"Fig. 8: EKF gate ablation on the same {d['scenarios']:,} scenarios", fontsize=10)
    save(fig, out, "fig8_gate_ablation.png")


# 9. trajectory ---------------------------------------------------------------------------------------
def fig9(log, refs, out):
    buf = open(log, "rb").read()
    fr = list(aero_log.iter_frames(buf))
    dec = 10
    fr = fr[::dec]
    t = np.array([f["tick"] for f in fr]) / 1000.0
    ref = {}
    with open(refs) as fh:
        for r in csv.DictReader(fh):
            ref[int(r["tick"])] = (float(r["h_ref"]), float(r["psi_ref"]), float(r["V_ref"]))
    h_ref = np.array([ref.get(f["tick"], (np.nan,) * 3)[0] for f in fr])
    psi_ref = np.array([ref.get(f["tick"], (np.nan,) * 3)[1] for f in fr])
    V_ref = np.array([ref.get(f["tick"], (np.nan,) * 3)[2] for f in fr])
    tp = np.array([f["t_p"] for f in fr])
    tq = np.array([f["t_q"] for f in fr])
    tv = np.array([f["t_v_body"] for f in fr])
    ekf = np.array([f["ekf"] for f in fr])
    Pd = np.array([f["P_diag"] for f in fr])
    h = -tp[:, 2]
    w, x, y, z = tq.T
    yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    V = np.linalg.norm(tv, axis=1)
    h_est = -ekf[:, 6]  # ekf = q[4], p[3], ...
    fig, axes = plt.subplots(2, 2, figsize=(12, 6.4), sharex=True)
    ax = axes[0, 0]
    ax.plot(t, h, color=SERIES[0], label="truth")
    ax.plot(t, h_est, color=SERIES[1], lw=1, label="estimate")
    ax.plot(t, h_ref, color=TEXT2, ls="--", lw=1, label="reference")
    ax.set_ylabel("altitude (m)")
    ax.legend(fontsize=7)
    ax = axes[0, 1]
    ax.plot(t, yaw, color=SERIES[0], label="truth")
    ax.plot(t, np.degrees(psi_ref), color=TEXT2, ls="--", lw=1, label="reference")
    ax.set_ylabel("heading (deg)")
    ax.legend(fontsize=7)
    ax = axes[1, 0]
    ax.plot(t, V, color=SERIES[0], label="truth |v_body|")
    ax.plot(t, V_ref, color=TEXT2, ls="--", lw=1, label="reference")
    ax.set_ylabel("body speed (m/s)")
    ax.set_xlabel("time (s)")
    ax.legend(fontsize=7)
    ax = axes[1, 1]
    err = h_est - h
    sig = np.sqrt(Pd[:, 2])
    ax.fill_between(t, -3 * sig, 3 * sig, color=SERIES[0], alpha=0.18, lw=0, label="+/- 3 sigma (P_diag)")
    ax.plot(t, err, color=SERIES[0], lw=0.8, label="altitude estimate error")
    ax.set_ylabel("m")
    ax.set_xlabel("time (s)")
    ax.legend(fontsize=7)
    hdr = aero_log.read_header(buf)
    fig.suptitle(f"Fig. 9: closed-loop run from a log (seed {hdr['scenario_seed']}, scenario {hdr['scenario_id']})",
                 fontsize=10)
    save(fig, out, "fig9_trajectory.png")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bench")
    ap.add_argument("--mc")
    ap.add_argument("--ablation")
    ap.add_argument("--log")
    ap.add_argument("--refs")
    ap.add_argument("--out", default="docs/figures")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if a.bench:
        for f in (fig1, fig2, fig3, fig4, fig5):
            f(a.bench, a.out)
    if a.mc:
        fig6(a.mc, a.out)
        fig7(a.mc, a.out)
    if a.ablation:
        fig8(a.ablation, a.out)
    if a.log and a.refs:
        fig9(a.log, a.refs, a.out)


if __name__ == "__main__":
    main()
