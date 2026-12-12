#!/usr/bin/env python3
"""Builds SUMMARY.md (and summary.json) from the raw aero_bench JSON in one results
directory, and optionally inlines the tables into README.md between
<!-- BEGIN:name --> / <!-- END:name --> markers and writes RESUME_NOTES.md.

Every number in the generated text comes from the JSON files; nothing is typed by hand.
The first repetition of every configuration is a warm-up and is discarded.

usage: tools/make_summary.py RESULTS_DIR [--mc-summary DIR] [--ablation DIR]
                             [--readme README.md] [--resume-notes RESUME_NOTES.md]
"""
import argparse
import json
import math
import os
import re
import statistics
import sys


def load(path):
    if not os.path.exists(path):
        return None
    with open(path) as f:
        return json.load(f)


def kept(values):
    """Drops the warm-up repetition (the first one)."""
    return values[1:] if len(values) > 1 else values


def agg(values):
    v = sorted(kept(values))
    if not v:
        return None
    q = statistics.quantiles(v, n=4, method="inclusive") if len(v) > 1 else [v[0]] * 3
    return {"median": statistics.median(v), "min": v[0], "max": v[-1], "iqr": q[2] - q[0], "n": len(v)}


def fmt(x, digits=3):
    if x is None:
        return "n/a"
    if isinstance(x, str):
        return x
    if x == 0:
        return "0"
    if abs(x) >= 1000:
        return f"{x:,.0f}"
    return f"{x:.{digits}g}"


def us(ns):
    return None if ns is None else ns / 1000.0


def table(headers, rows):
    out = ["| " + " | ".join(headers) + " |", "|" + "|".join("---" for _ in headers) + "|"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


# ---- sections ----------------------------------------------------------------------------
def platform_line(p):
    virt = p.get("virtualized", "unknown")
    return (f"{p.get('cpu_model', '?')}, {p.get('logical_cpus', '?')} logical CPUs, {p.get('os', '?')} "
            f"{p.get('kernel', '')} {p.get('arch', '')}, compiler {p.get('compiler', '?')}, "
            f"flags `{p.get('flags', '').strip()}`, governor {p.get('governor', '?')}, virtualized: {virt}")


RT_METRICS = ["wake_jitter_ns", "tick_to_cmd_ns", "tick_total_ns", "sched_to_cmd_ns"]
PCTS = ["p50", "p90", "p99", "p99_9", "p99_99", "max"]


def rt_section(rt, S):
    lines = ["## Real-time loop (`aero_bench rt`)", ""]
    lines.append(f"{rt['duration_s']:g} s measured per run after a 2 s warm-up, pinned CPU {rt['pin_cpu']} where "
                 "pinning applies; medians over repetitions (warm-up repetition dropped). Latencies in microseconds.")
    lines.append("")
    S["rt"] = {}
    for metric in RT_METRICS:
        rows = []
        for c in rt["configs"]:
            vals = {p: agg([r["latency_ns"][metric][p] for r in c["reps"]]) for p in PCTS}
            S["rt"].setdefault(c["name"], {"desc": c["desc"]})[metric] = {p: vals[p]["median"] for p in PCTS}
            rows.append([f"({c['name']}) {c['desc']}"] + [fmt(us(vals[p]["median"])) for p in PCTS])
        lines += [f"**{metric.replace('_ns', '')}** (us)", "", table(["config", *PCTS], rows), ""]
    rows = []
    for c in rt["configs"]:
        reps = kept(c["reps"])
        p0 = reps[0]["platform"]
        d = S["rt"][c["name"]]
        d["deadline_miss"] = [r["counters"]["deadline_miss"] for r in reps]
        d["claim_fail"] = [r["counters"]["claim_fail"] for r in reps]
        d["hot_path_allocs"] = [r["counters"]["hot_path_allocs"] for r in reps]
        d["ticks"] = reps[0]["latency_ns"]["tick_to_cmd_ns"]["count"]
        d["fifo"] = p0.get("sched_fifo_granted")
        d["pinned_cpu"] = p0.get("pinned_cpu")
        d["timer_overhead_ns"] = p0.get("timer_overhead_ns")
        rows.append([c["name"], d["ticks"], ",".join(map(str, d["deadline_miss"])), ",".join(map(str, d["claim_fail"])),
                     ",".join(map(str, d["hot_path_allocs"])), "yes" if d["fifo"] else "no",
                     d["pinned_cpu"], fmt(d["timer_overhead_ns"])])
    lines += ["Counters per kept repetition:", "",
              table(["config", "ticks/run", "deadline_miss", "claim_fail", "hot_path_allocs", "SCHED_FIFO", "pinned CPU",
                     "timer overhead ns"], rows), ""]
    # stage breakdown, config (c)
    c = next((c for c in rt["configs"] if c["name"] == "c"), rt["configs"][0])
    st = kept(c["reps"])[0]["latency_ns"]["stage_ns"]
    rows = []
    for name in st:
        rows.append([name] + [fmt(us(statistics.median(r["latency_ns"]["stage_ns"][name][p] for r in kept(c["reps"]))))
                              for p in ("p50", "p99", "p99_9", "max")])
    lines += [f"Per-stage time, config ({c['name']}) (us):", "", table(["stage", "p50", "p99", "p99.9", "max"], rows), ""]
    rows = []
    S["rt_asap"] = {}
    for a in rt["asap"]:
        spw = agg([r["run"]["sim_per_wall"] for r in a["reps"]])
        tps = spw["median"] * 1000.0
        S["rt_asap"][a["name"]] = {"sim_per_wall": spw["median"], "ticks_per_s": tps}
        rows.append([a["name"], fmt(spw["median"]), f"{fmt(spw['min'])} - {fmt(spw['max'])}", fmt(tps)])
    lines += ["`--pace asap` throughput (one core):", "",
              table(["run", "sim s / wall s (median)", "range", "ticks/s"], rows), ""]
    return lines


def ring_section(ring, S):
    lines = ["## Ring buffer (`aero_bench ring`)", ""]
    lines.append(f"{ring['seconds_per_rep']:g} s per throughput repetition, capacity {ring['capacity']}, producer CPU "
                 f"{ring['producer_cpu']}, consumer CPU {ring['consumer_cpu']} (pinned: {ring['pinned']}; SMT: "
                 f"{ring['smt_siblings']}). Latency phase: one item every {ring['latency_pacing_ns']} ns, one-way "
                 "TSC timestamp in the item.")
    lines.append("")
    S["ring"] = {}
    base = {}
    for v in ring["variants"]:
        if v["name"] == "default":
            base[v["payload_bytes"]] = agg([r["items_per_s"] for r in v["reps"]])["median"]
    rows = []
    for v in sorted(ring["variants"], key=lambda v: (v["payload_bytes"], v["name"] != "default", v["name"])):
        ips = agg([r["items_per_s"] for r in v["reps"]])
        gbs = agg([r["gb_per_s"] for r in v["reps"]])
        lat = {p: statistics.median(r["lat_ns"][p] for r in kept(v["reps"])) for p in ("p50", "p99", "p99_9", "max")}
        rel = ips["median"] / base[v["payload_bytes"]]
        S["ring"][f"{v['name']}_{v['payload_bytes']}"] = {"items_per_s": ips["median"], "gb_per_s": gbs["median"],
                                                         "rel_default": rel, "lat_ns": lat}
        rows.append([v["name"], v["payload_bytes"], fmt(ips["median"] / 1e6), f"{fmt(ips['min'] / 1e6)} - {fmt(ips['max'] / 1e6)}",
                     fmt(gbs["median"]), f"{rel:.2f}x", fmt(lat["p50"]), fmt(lat["p99"]), fmt(lat["p99_9"])])
    lines += [table(["variant", "payload B", "M items/s", "range", "GB/s", "vs default", "lat p50 ns", "lat p99 ns",
                     "lat p99.9 ns"], rows), ""]
    return lines


def mc_section(mc, S):
    n, ticks = mc["scenarios"], mc["ticks_per_scenario"]
    lines = ["## Monte Carlo ladder (`aero_bench mc`)", ""]
    lines.append(f"{n} scenarios x {mc['horizon_s']:g} s ({ticks} ticks each), {mc['hardware_threads']} hardware threads. "
                 "Each run is a separate process (peak RSS per run). Throughput from the median wall time.")
    lines.append("")
    S["mc"] = {"scenarios": n, "horizon_s": mc["horizon_s"], "levels": {}}
    allocs = {a["level"]: a["heap_allocations"] for a in mc["allocations"]}
    med = {}
    for c in mc["ladder"]:
        med[(c["level"], c["threads"])] = agg([r["wall_s"] for r in c["reps"]])
    l0 = {t: med[(0, t)]["median"] for (L, t) in med if L == 0}
    rows = []
    for c in sorted(mc["ladder"], key=lambda c: (c["threads"], c["level"])):
        L, t = c["level"], c["threads"]
        w = med[(L, t)]
        hashes = sorted({r["result_hash"] for r in c["reps"]})
        sps = n / w["median"]
        tpc = n * ticks / w["median"] / t
        prev = med.get((L - 1, t))
        sp0 = l0[t] / w["median"] if t in l0 else None
        spp = prev["median"] / w["median"] if prev else None
        rss = max(r["peak_rss_kb"] for r in c["reps"])
        S["mc"]["levels"][f"L{L}_t{t}"] = {"wall_s": w["median"], "scenarios_per_s": sps, "ticks_per_s_per_core": tpc,
                                           "speedup_vs_L0": sp0, "speedup_vs_prev": spp, "hash": hashes,
                                           "peak_rss_kb": rss, "heap_allocations": allocs.get(L)}
        rows.append([f"L{L}", t, fmt(w["median"]), f"{fmt(w['min'])} - {fmt(w['max'])}", fmt(sps),
                     fmt(sps * mc["horizon_s"]), fmt(tpc), fmt(sp0) + "x" if sp0 else "", fmt(spp) + "x" if spp else "",
                     ",".join(h[:8] for h in hashes), f"{rss / 1024:.1f}", fmt(allocs.get(L))])
    lines += [table(["level", "threads", "wall s", "range", "scenarios/s", "sim s / wall s", "ticks/s/core", "vs L0",
                     "vs prev", "result_hash", "peak RSS MB", "heap allocs (1 thread)"], rows), ""]
    dense = {r["result_hash"] for c in mc["ladder"] if c["level"] <= 2 for r in c["reps"]}
    struct = {r["result_hash"] for c in mc["ladder"] if c["level"] >= 3 for r in c["reps"]}
    S["mc"]["hash_dense_levels"] = sorted(dense)
    S["mc"]["hash_structured_levels"] = sorted(struct)
    lines.append(f"Result hashes over every repetition and thread count: L0-L2 {len(dense)} distinct "
                 f"({', '.join(sorted(dense))}), L3-L6 {len(struct)} distinct ({', '.join(sorted(struct))}). "
                 "L0-L2 run the same dense algorithm; L3-L6 use structured propagation, which changes rounding only.")
    lines.append("")
    rows = []
    base = None
    S["mc"]["scaling_level"] = mc["scaling_level"]
    S["mc"]["scaling"] = {}
    for c in sorted(mc["scaling"], key=lambda c: c["threads"]):
        w = agg([r["wall_s"] for r in c["reps"]])["median"]
        base = base or w
        S["mc"]["scaling"][c["threads"]] = {"wall_s": w, "speedup": base / w}
        rows.append([c["threads"], fmt(w), fmt(n / w), f"{base / w:.2f}x", f"{base / w / c['threads'] * 100:.0f}%"])
    lines += [f"Thread scaling, L{mc['scaling_level']}:", "",
              table(["threads", "wall s", "scenarios/s", "speedup", "efficiency"], rows), ""]
    return lines


def math_section(m, S):
    lines = ["## Kernels and per-stage cost (`aero_bench math`)", "",
             "Nanoseconds per lane (per scenario) per call; medians over repetitions.", ""]
    reps = kept(m["reps"])
    S["math"] = {}
    keys = ["ekf_propagate_dense_ns_per_lane", "ekf_propagate_structured_ns_per_lane", "ekf_update_m1_ns_per_lane",
            "tick_ns_per_lane"]
    rows = []
    for i, e in enumerate(reps[0]):
        vals = {k: statistics.median(r[i][k] for r in reps) for k in keys}
        stages = {k: statistics.median(r[i]["stage_ns_per_lane"][k] for r in reps) for k in e["stage_ns_per_lane"]}
        S["math"][e["type"]] = {**vals, "stages": stages}
        rows.append([e["type"]] + [fmt(vals[k]) for k in keys] + [fmt(stages[k]) for k in stages])
    stage_names = list(reps[0][0]["stage_ns_per_lane"].keys())
    lines += [table(["type", "propagate dense", "propagate structured", "update (M=1)", "whole tick", *stage_names], rows), ""]
    return lines


def perf_section(p, S):
    lines = ["## Hardware counters (`scripts/perf_stat.sh`)", ""]
    if p is None:
        lines.append("Not run.")
    elif not p.get("available"):
        lines.append(f"Unavailable: {p.get('reason')}. No counters are reported or estimated.")
    else:
        lines.append("See perf_*.csv in this directory.")
    S["perf"] = p
    return lines + [""]


# ---- Monte Carlo statistics (aero_mc output) ---------------------------------------------
def rate(r):
    return f"{r['est'] * 100:.3g}% [{r['lo'] * 100:.3g}, {r['hi'] * 100:.3g}]"


def qci(q):
    hi = q["ci_hi"]
    hi = "+inf" if isinstance(hi, str) else fmt(hi)
    return f"{fmt(q['value'])} [{fmt(q['ci_lo'])}, {hi}]"


def mc_stats_tables(d):
    out = [f"{d['scenarios']} scenarios x {d['horizon_s']:g} s, level L{d['level']}, {d['threads']} threads, "
           f"result_hash `{d['result_hash']}`. {d['note']}", ""]
    rows = []
    for name, c in [("all", d["overall"])] + list(d["cohorts"].items()):
        rows.append([name, c["n"], c["failures"], rate(c["failure_rate"]),
                     qci(c["quantiles"]["max_abs_e_h"]["p99"]) if c["n"] >= 100 else "n < 100",
                     qci(c["quantiles"]["max_abs_e_h"]["p99_9"]) if c["n"] >= 1000 else "n < 1000"])
    out += ["Failure rate (Wilson 95% CI) and altitude-error tail (distribution-free 95% CI, m) by cohort:", "",
            table(["cohort", "n", "failures", "failure rate", "max_abs_e_h p99", "max_abs_e_h p99.9"], rows), ""]
    e = d["ekf_consistency_nominal"]
    rows = [[s, fmt(v["nis_per_dim"]["est"]), f"[{fmt(v['nis_per_dim']['lo'])}, {fmt(v['nis_per_dim']['hi'])}]",
             v["updates"], v["rejects"], rate(v["false_reject_rate"])] for s, v in e["sensors"].items()]
    out += [f"EKF consistency on the nominal cohort (n = {e['n']}): mean NEES {fmt(e['mean_nees']['est'])} "
            f"[{fmt(e['mean_nees']['lo'])}, {fmt(e['mean_nees']['hi'])}] vs expected {e['expected_nees']}.", "",
            table(["sensor", "NIS per dim", "95% CI", "updates", "gate rejects", "false-reject rate"], rows), ""]
    return out


def ablation_tables(d):
    ab = d.get("ablation") or {}
    out = []
    rows = [[x["name"], x["failures"], rate(x["failure_rate"]), fmt(x["p99_max_abs_e_h"])] for x in ab.get("arms", [])]
    if rows:
        out += [f"Same {d['scenarios']:,} scenarios in every arm. Failure rate with Wilson 95% CI:", "",
                table(["arm", "failures", "failure rate", "max_abs_e_h p99 (m)"], rows), ""]
    rows = [[f"{p['first']} vs {p['second']}", p["b"], p["c"], f"{p['mcnemar_p']:.3g}",
             f"{fmt(p['delta_p99_max_abs_e_h']['est'])} [{fmt(p['delta_p99_max_abs_e_h']['lo'])}, "
             f"{fmt(p['delta_p99_max_abs_e_h']['hi'])}]"] for p in ab.get("pairs", [])]
    if rows:
        out += ["Paired comparisons (exact McNemar on discordant scenarios; paired bootstrap 95% CI for the p99 difference, second minus first"
                "):", "",
                table(["comparison", "fail only in first", "fail only in second", "McNemar p", "delta p99 max_abs_e_h (m)"], rows), ""]
    return out


def inline(readme, name, text):
    with open(readme) as f:
        s = f.read()
    pat = re.compile(rf"(<!-- BEGIN:{name} -->).*?(<!-- END:{name} -->)", re.S)
    if not pat.search(s):
        print(f"README has no {name} markers; skipped", file=sys.stderr)
        return
    s = pat.sub(lambda m: m.group(1) + "\n" + text.strip() + "\n" + m.group(2), s)
    with open(readme, "w") as f:
        f.write(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("results")
    ap.add_argument("--mc-summary", help="aero_mc output dir of the statistics run")
    ap.add_argument("--ablation", help="aero_mc --ablate-gate output dir")
    ap.add_argument("--readme")
    ap.add_argument("--resume-notes")
    a = ap.parse_args()
    R = a.results.rstrip("/")
    S = {"results_dir": R}
    md = [f"# Benchmark summary: `{os.path.basename(R)}`", "",
          "Generated by tools/make_summary.py from the JSON files in this directory.", ""]
    rt, ring, mc, mth, perf = (load(f"{R}/{n}.json") for n in ("rt", "ring", "mc", "math", "perf"))
    plat = next((x["platform"] for x in (rt, ring, mc, mth) if x), {})
    S["platform"] = plat
    md += [f"Machine: {platform_line(plat)}.", ""]
    if plat.get("virtualized") not in (None, "", "none") or plat.get("governor") != "performance":
        md += ["**Caveat:** this machine is virtualized and/or the CPU governor is not `performance`; tail "
               "latencies include hypervisor and neighbor noise and are not comparable to bare-metal numbers.", ""]
    if os.path.exists(f"{R}/env.txt"):
        md += ["Environment check (scripts/bench_env_check.sh): see env.txt.", ""]
    sections = {}
    for name, data, fn in (("rt", rt, rt_section), ("ring", ring, ring_section), ("mc", mc, mc_section),
                           ("math", mth, math_section)):
        if data:
            sections[name] = fn(data, S)
            md += sections[name]
    sections["perf"] = perf_section(perf, S)
    md += sections["perf"]
    with open(f"{R}/SUMMARY.md", "w") as f:
        f.write("\n".join(md) + "\n")
    with open(f"{R}/summary.json", "w") as f:
        json.dump(S, f, indent=1, default=str)

    stats = load(f"{a.mc_summary}/mc_summary.json") if a.mc_summary else None
    abl = load(f"{a.ablation}/mc_summary.json") if a.ablation else None
    if a.readme:
        for name, lines in sections.items():
            body = [l for l in lines if not l.startswith("## ")]
            inline(a.readme, f"bench-{name}", "\n".join(body))
        inline(a.readme, "machine", f"Measured on: {platform_line(plat)}. Results directory: `{R}`.")
        if stats:
            inline(a.readme, "mc-stats", "\n".join(mc_stats_tables(stats)))
        if abl:
            inline(a.readme, "mc-ablation", "\n".join(ablation_tables(abl)))
    if a.resume_notes:
        write_resume_notes(a.resume_notes, S, stats, abl, R, a.mc_summary, a.ablation)
    print(f"{R}/SUMMARY.md")


def write_resume_notes(path, S, stats, abl, R, mcdir, abldir):
    L = ["# Resume notes (generated)", "",
         "Generated by `tools/make_summary.py --resume-notes` from measured data. Every number below names its "
         "source file and field. Wording is yours to choose; drop any clause you cannot defend in an interview.", "",
         "Heading line:", "",
         "`aero-rt: Deterministic C++20 Flight Simulator & Monte Carlo Engine | C++20, CMake, TSan`", ""]
    plat = S.get("platform", {})
    cond_base = f"{plat.get('cpu_model', '?')}, {plat.get('logical_cpus', '?')} vCPUs, virtualized ({plat.get('virtualized')})"
    rt = S.get("rt", {})
    pick = "e" if "e" in rt else None
    if pick:
        c = rt[pick]
        p999 = us(c["tick_to_cmd_ns"]["p99_9"])
        s999 = us(c["sched_to_cmd_ns"]["p99_9"])
        cond = (f"config ({pick}): {c['desc']}; pinned CPU {c['pinned_cpu']}, SCHED_FIFO "
                f"{'granted' if c['fifo'] else 'not granted'}, with logging; {cond_base}")
        L += ["## Real-time loop", "",
              f"- \"Built a deterministic C++20 flight simulator with a 1 kHz fixed-step control loop and zero heap "
              f"allocation on the hot path (enforced by an `operator new` hook test); measured p99.9 tick-to-command "
              f"latency of {fmt(p999)} us over {c['ticks']:,} ticks per run.\"",
              f"  - Conditions: {cond}.",
              f"  - Sources: `{R}/rt.json` configs[name={pick}].reps[*].latency_ns.tick_to_cmd_ns.p99_9 (median of kept reps); "
              f"hot_path_allocs = {c['hot_path_allocs']}; deadline_miss = {c['deadline_miss']}; claim_fail = {c['claim_fail']}.",
              f"  - Honest headline including scheduling delay (coordinated omission): sched_to_cmd p99.9 = {fmt(s999)} us.", ""]
    ring = S.get("ring", {})
    if ring.get("default_704") and ring.get("mutex_deque_704"):
        d, m = ring["default_704"], ring["mutex_deque_704"]
        L += ["## Ring buffer", "",
              f"- \"Designed a lock-free SPSC telemetry ring (acquire/release, cache-line padded, cached indices) and a "
              f"packed binary log with CRC32C and bit-exact replay; the ring sustains {fmt(d['items_per_s'] / 1e6)} M "
              f"704-byte frames/s, {d['items_per_s'] / m['items_per_s']:.0f}x a mutex + deque queue; clean under ThreadSanitizer.\"",
              f"  - Sources: `{R}/ring.json` variants default/704 and mutex_deque/704 items_per_s (median). "
              f"64 B items: default {fmt(ring['default_64']['items_per_s'] / 1e6)} M/s vs mutex "
              f"{fmt(ring['mutex_deque_64']['items_per_s'] / 1e6)} M/s.",
              f"  - Ablations (704 B, relative to default): unpadded {ring['unpadded_704']['rel_default']:.2f}x, "
              f"no cached index {ring['no_cached_index_704']['rel_default']:.2f}x, seq_cst {ring['seq_cst_704']['rel_default']:.2f}x.",
              ""]
    mc = S.get("mc")
    if mc:
        lv = mc["levels"]
        hw = max(int(k.split("_t")[1]) for k in lv)
        best_k = min((k for k in lv if k.endswith(f"_t{hw}")), key=lambda k: lv[k]["wall_s"])
        l0 = lv.get(f"L0_t{hw}")
        l2 = lv.get(f"L2_t{hw}")
        l3 = lv.get(f"L3_t1")
        best1 = min((k for k in lv if k.endswith("_t1")), key=lambda k: lv[k]["wall_s"])
        tot = l0["wall_s"] / lv[best_k]["wall_s"] if l0 else None
        alloc_part = l0["wall_s"] / l2["wall_s"] if (l0 and l2) else None
        rest = l2["wall_s"] / lv[best_k]["wall_s"] if l2 else None
        L += ["## Monte Carlo engine", "",
              f"- \"Rewrote the Monte Carlo engine from an AoS, heap-allocating, mutex-queue baseline to a lane-batched "
              f"design on a thread pool: {tot:.1f}x throughput on {mc['scenarios']} scenarios x {mc['horizon_s']:g} s "
              f"({hw} threads), mostly from removing heap allocation and the mutex queue ({alloc_part:.1f}x, L0 to L2); "
              f"structured covariance propagation and SIMD lanes added a further {rest:.2f}x.\"",
              f"  - Sources: `{R}/mc.json` ladder wall_s medians; best level at {hw} threads: {best_k.split('_')[0]}; "
              f"best single-thread level: {best1.split('_')[0]} "
              f"({lv['L0_t1']['wall_s'] / lv[best1]['wall_s']:.1f}x over L0 single-thread).",
              "  - Do not credit SoA/SIMD lanes for the allocation-removal part; per-lane libm calls and an already "
              "auto-vectorized scalar covariance loop limit the lane gain (see DECISIONS.md).",
              "  - perf counters (IPC, cache misses): unavailable on this machine; omit that clause.", ""]
    if stats:
        o = stats["overall"]
        q = stats["cohorts"]["nominal"]["quantiles"]["max_abs_e_h"]["p99"]
        q95 = o["quantiles"]["max_abs_e_h"]["p95"]
        e = stats["ekf_consistency_nominal"]
        L += ["## Estimation and statistics", "",
              f"- \"Implemented a 17-state error-state EKF with Mahalanobis gating; across {stats['scenarios']:,} randomized "
              f"scenarios (Dryden turbulence, shear, sensor and actuator faults) the failure rate was "
              f"{o['failure_rate']['est'] * 100:.2f}% (Wilson 95% CI [{o['failure_rate']['lo'] * 100:.2f}%, "
              f"{o['failure_rate']['hi'] * 100:.2f}%]), with {stats['cohorts']['nominal']['failures']} failures in the {stats['cohorts']['nominal']['n']:,}-scenario "
              f"nominal cohort; nominal p99 of max altitude error {fmt(q['value'])} m (95% CI [{fmt(q['ci_lo'])}, {fmt(q['ci_hi'])}]).\"",
              f"  - Sources: `{mcdir}/mc_summary.json` overall.failure_rate, cohorts.nominal.failures, "
              "cohorts.nominal.quantiles.max_abs_e_h.p99.",
              f"  - All-scenario p95 of max altitude error: {fmt(q95['value'])} m. Do not quote the all-scenario p99/p99.9: "
              "they sit at the 150 m control-loss termination threshold, so they measure the failure definition, not tracking.",
              f"- \"Validated estimator consistency with NEES/NIS tests (mean NEES {fmt(e['mean_nees']['est'])} vs expected 9, "
              f"nominal cohort n = {e['n']}).\"",
              f"  - Source: `{mcdir}/mc_summary.json` ekf_consistency_nominal.mean_nees.", ""]
    if abl and abl.get("ablation"):
        f = {x["name"]: x["failures"] for x in abl["ablation"]["arms"]}
        pv = {f"{p['first']} vs {p['second']}": p["mcnemar_p"] for p in abl["ablation"]["pairs"]}
        L += ["## Gate ablation", "",
              "- Failures by arm: " + ", ".join(f"{k} {v}" for k, v in f.items()) +
              "; McNemar p: " + ", ".join(f"{k} {v:.3g}" for k, v in pv.items()) + ". Phrase the direction from these numbers.",
              f"  - Source: `{abldir}/mc_summary.json` ablation.arms[*].failures, ablation.pairs[*].mcnemar_p.", ""]
    L += ["Rules: say \"failure rate across N randomized scenarios\", not probability of failure; say "
          "\"Cessna-172-class\", not validated against a real aircraft; latency is in microseconds.", ""]
    with open(path, "w") as fh:
        fh.write("\n".join(L))


if __name__ == "__main__":
    main()
