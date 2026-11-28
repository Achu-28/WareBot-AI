#!/usr/bin/env python3
"""
benchmark.py - the performance comparison reported in the project report.

    python benchmark.py            full run (a few minutes)
    python benchmark.py --quick    smaller run (well under a minute)

Every experiment is seeded, so the numbers are reproducible.  Results go to
results/*.csv and results/summary.md; if matplotlib is installed the charts
are saved as results/*.png as well.

Measures used
  Module 1  path cost, % of runs that found the optimal path, states expanded,
            peak frontier size (memory), run time
  Module 2  route cost, gap to the optimal route, run time, evaluations
  Module 3  solved within the limits, assignments, backtracks, constraint
            checks, run time
"""
from __future__ import annotations

import argparse
import csv
import math
import random
import statistics
import sys
import time
from pathlib import Path

from warebot import picking, scheduling, search
from warebot.warehouse import generate_layout, random_order

OUT = Path(__file__).resolve().parent / "results"
SEARCH_ALGOS = list(search.ALGORITHMS)
PICK_ALGOS = list(picking.ALGORITHMS)
CSP_SOLVERS = list(scheduling.SOLVERS)
# one fixed colour per algorithm (same order as the dashboard)
PALETTE = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"]


def mean(values):
    values = [v for v in values if v is not None and not (isinstance(v, float) and math.isnan(v))]
    return statistics.mean(values) if values else float("nan")


def write_csv(name, rows):
    OUT.mkdir(exist_ok=True)
    path = OUT / name
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    return path


def progress(text):
    print(f"  {text}", flush=True)


# ====================================================================
#  Experiment 1 - path planning
# ====================================================================
def bench_search(quick):
    print("\nExperiment 1: path planning (BFS, DFS, IDS, UCS, Greedy Best-First, A*)")
    sizes = ("small", "medium") if quick else ("small", "medium", "large")
    runs = []
    for kind in ("warehouse", "maze", "open"):
        for size in sizes:
            wh = generate_layout(kind, size, seed=7)
            rng = random.Random(f"{kind}-{size}")
            cells = wh.free_cells()
            min_gap = (wh.rows + wh.cols) // 3
            n_pairs = 8 if quick else (10 if size == "large" else 25)
            pairs = []
            while len(pairs) < n_pairs:
                a, b = rng.sample(cells, 2)
                if abs(a[0] - b[0]) + abs(a[1] - b[1]) >= min_gap:
                    pairs.append((a, b))
            t0 = time.perf_counter()
            for pair_id, (start, goal) in enumerate(pairs):
                optimum = search.find_path(wh, start, goal, "UCS").cost
                for name in SEARCH_ALGOS:
                    limits = {"max_expansions": 1_000_000, "time_limit": 4.0} if name == "IDS" else {}
                    res = search.find_path(wh, start, goal, name, **limits)
                    runs.append({
                        "layout": kind, "size": size, "rows": wh.rows, "cols": wh.cols, "pair": pair_id,
                        "algorithm": name, "status": res.status,
                        "cost": res.cost if res.found else "", "optimal_cost": optimum,
                        "cost_ratio": round(res.cost / optimum, 5) if res.found and optimum else "",
                        "optimal": int(res.found and abs(res.cost - optimum) < 1e-9),
                        "steps": res.steps if res.found else "", "expanded": res.nodes_expanded,
                        "generated": res.nodes_generated, "max_frontier": res.max_frontier,
                        "time_ms": round(res.time_ms, 4)})
            progress(f"{kind:9s} {size:6s} {wh.rows}x{wh.cols}: {n_pairs} start/goal pairs  "
                     f"({time.perf_counter() - t0:.1f} s)")
    write_csv("search_runs.csv", runs)

    summary = []
    for kind in ("warehouse", "maze", "open"):
        for size in sizes:
            for name in SEARCH_ALGOS:
                sel = [r for r in runs if r["layout"] == kind and r["size"] == size and r["algorithm"] == name]
                solved = [r for r in sel if r["status"] == "solved"]
                summary.append({
                    "layout": kind, "size": size, "algorithm": name, "runs": len(sel), "solved": len(solved),
                    "optimal_pct": round(100 * sum(r["optimal"] for r in sel) / len(sel), 1),
                    "mean_cost_over_optimal_pct": round(100 * (mean([r["cost_ratio"] for r in solved]) - 1), 2),
                    "mean_expanded": round(mean([r["expanded"] for r in sel]), 1),
                    "mean_max_frontier": round(mean([r["max_frontier"] for r in sel]), 1),
                    "mean_time_ms": round(mean([r["time_ms"] for r in sel]), 3)})
    write_csv("search_summary.csv", summary)
    return summary


# ====================================================================
#  Experiment 2 - order picking
# ====================================================================
def bench_picking(quick):
    print("\nExperiment 2: order-picking route (NN, HC, random-restart HC, SA, exact UCS and A*)")
    wh = generate_layout("warehouse", "medium", seed=7)
    ks = (5, 8, 12, 20) if quick else (5, 8, 10, 12, 15, 20, 25, 30)
    per_k = 3 if quick else 8
    runs = []
    for k in ks:
        t0 = time.perf_counter()
        for inst in range(per_k):
            rng = random.Random(1000 * k + inst)
            prob = picking.PickingProblem(wh, random_order(wh, k, rng))
            results = {}
            for name in PICK_ALGOS:
                if name == "UCS (optimal)" and k > 12:
                    continue
                params = {"time_limit": 10.0} if name in picking.EXACT else {}
                results[name] = picking.optimise_order(prob, name, seed=inst, **params)
            proved = [r.cost for r in results.values() if r.optimal and r.status == "ok"]
            reference = min(proved) if proved else min(r.cost for r in results.values() if r.status == "ok")
            for name, r in results.items():
                runs.append({
                    "k": k, "instance": inst, "algorithm": name, "status": r.status,
                    "cost": r.cost if r.status == "ok" else "", "reference_cost": reference,
                    "reference_is_optimal": int(bool(proved)),
                    "gap_pct": round(100 * (r.cost / reference - 1), 3) if r.status == "ok" else "",
                    "time_ms": round(r.time_ms, 3), "evaluations": r.evaluations,
                    "states_expanded": r.states_expanded})
        progress(f"k = {k:2d} items: {per_k} orders  ({time.perf_counter() - t0:.1f} s)")
    write_csv("picking_runs.csv", runs)

    summary = []
    for k in ks:
        for name in PICK_ALGOS:
            sel = [r for r in runs if r["k"] == k and r["algorithm"] == name]
            if not sel:
                continue
            ok = [r for r in sel if r["status"] == "ok"]
            summary.append({
                "k": k, "algorithm": name, "runs": len(sel), "finished": len(ok),
                "mean_gap_pct": round(mean([r["gap_pct"] for r in ok]), 2),
                "max_gap_pct": round(max([r["gap_pct"] for r in ok], default=float("nan")), 2),
                "hit_reference_pct": round(100 * sum(1 for r in ok if r["gap_pct"] < 1e-6) / len(sel), 1),
                "mean_time_ms": round(mean([r["time_ms"] for r in sel]), 3),
                "mean_evaluations": round(mean([r["evaluations"] for r in sel]), 1),
                "mean_states_expanded": round(mean([r["states_expanded"] for r in sel]), 1)})
    write_csv("picking_summary.csv", summary)

    # convergence on one 30-item order: cost against neighbours evaluated
    k = 20 if quick else 30
    prob = picking.PickingProblem(wh, random_order(wh, k, random.Random(4242)))
    curves = {}
    hc = picking.hill_climbing(prob, rng=random.Random(1))
    per_step = k * (k - 1) // 2
    curves["Hill climbing (one run)"] = [(1 + step * per_step, cost) for step, cost, _ in hc.history]
    rng, evaluations, best, pts = random.Random(2), 0, math.inf, []
    for _ in range(20):
        res = picking.hill_climbing(prob, rng=rng)
        evaluations += res.evaluations
        best = min(best, res.cost)
        pts.append((evaluations, best))
    curves["Random-restart HC, best so far"] = pts
    sa = picking.simulated_annealing(prob, rng=random.Random(3))
    curves["Simulated annealing, current route"] = [(it + 200, cur) for it, cur, _b, _t in sa.history]
    curves["Simulated annealing, best so far"] = [(it + 200, b) for it, _c, b, _t in sa.history]
    optimum = picking.optimal_astar(prob, time_limit=30)
    conv_rows = [{"series": name, "evaluations": x, "cost": y} for name, pts in curves.items() for x, y in pts]
    write_csv("picking_convergence.csv", conv_rows)
    return summary, curves, (optimum.cost if optimum.status == "ok" else None), k


# ====================================================================
#  Experiment 3 - robot scheduling CSP
# ====================================================================
def bench_scheduling(quick):
    print("\nExperiment 3: robot scheduling CSP (backtracking variants, MAC, min-conflicts)")
    wh = generate_layout("warehouse", "small", seed=7)
    ns = (8, 14, 20) if quick else (8, 12, 16, 20, 24, 28)
    per_n = 3 if quick else 6
    runs = []
    for difficulty in ("medium", "tight"):
        for n in ns:
            t0 = time.perf_counter()
            for inst_id in range(per_n):
                inst = scheduling.generate_instance(n, 4, difficulty, seed=100 * n + inst_id, warehouse=wh)
                base = scheduling.ScheduleCSP(inst)
                stats = base.stats()
                for name in CSP_SOLVERS:
                    csp = scheduling.ScheduleCSP(inst)
                    res = scheduling.solve(csp, name, seed=inst_id, max_assignments=50_000, time_limit=3.0)
                    valid = res.solved and not scheduling.ScheduleCSP(inst).violations(res.assignment)
                    if res.solved and not valid:
                        raise AssertionError(f"{name} returned an invalid schedule")
                    runs.append({
                        "difficulty": difficulty, "orders": n, "instance": inst_id, "slots": inst.n_slots,
                        "domain_values": stats["domain_values"], "binary_constraints": stats["binary_constraints"],
                        "algorithm": name, "status": res.status, "solved": int(valid),
                        "assignments": res.assignments, "backtracks": res.backtracks, "checks": res.checks,
                        "pruned": res.pruned, "time_ms": round(res.time_ms, 3),
                        "ac3_preprocess_removed": res.extra.get("ac3_preprocess_removed", "")})
            progress(f"{difficulty:6s} {n:2d} orders: {per_n} shifts  ({time.perf_counter() - t0:.1f} s)")
    write_csv("scheduling_runs.csv", runs)

    summary = []
    for difficulty in ("medium", "tight"):
        for n in ns:
            for name in CSP_SOLVERS:
                sel = [r for r in runs if r["difficulty"] == difficulty and r["orders"] == n and r["algorithm"] == name]
                summary.append({
                    "difficulty": difficulty, "orders": n, "algorithm": name, "runs": len(sel),
                    "solved_pct": round(100 * sum(r["solved"] for r in sel) / len(sel), 1),
                    "mean_assignments": round(mean([r["assignments"] for r in sel]), 1),
                    "median_assignments": statistics.median([r["assignments"] for r in sel]),
                    "mean_backtracks": round(mean([r["backtracks"] for r in sel]), 1),
                    "mean_checks": round(mean([r["checks"] for r in sel]), 1),
                    "mean_time_ms": round(mean([r["time_ms"] for r in sel]), 3),
                    "mean_ac3_removed": round(mean([r["ac3_preprocess_removed"] for r in sel
                                                    if r["ac3_preprocess_removed"] != ""]), 1)
                    if name == "MAC (AC-3)" else ""})
    write_csv("scheduling_summary.csv", summary)
    return summary


# ====================================================================
#  Charts (matplotlib, optional)
# ====================================================================
def make_charts(search_summary, pick_summary, curves, conv_optimum, conv_k, csp_summary, quick):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib import font_manager
    except ImportError:
        print("\n  matplotlib is not installed - CSV files written, charts skipped (pip install matplotlib).")
        return []

    family = "DejaVu Sans"
    for candidate in ("Fira Sans", "Segoe UI", "Helvetica", "Arial"):
        try:
            font_manager.findfont(candidate, fallback_to_default=False)
            family = candidate
            break
        except Exception:
            continue
    plt.rcParams.update({
        "font.family": family, "font.size": 10, "axes.edgecolor": "#c3c2b7", "axes.linewidth": 1,
        "axes.labelcolor": "#52514e", "xtick.color": "#52514e", "ytick.color": "#52514e",
        "axes.titlesize": 12, "axes.titleweight": "semibold", "axes.titlecolor": "#0b0b0b",
        "axes.titlelocation": "left", "axes.titlepad": 12, "legend.frameon": False,
        "legend.fontsize": 9, "figure.dpi": 100, "savefig.dpi": 200, "axes.spines.top": False,
        "axes.spines.right": False, "axes.grid": True, "grid.color": "#e1e0d9", "grid.linewidth": 0.8,
        "axes.axisbelow": True, "xtick.major.size": 0, "ytick.major.size": 0,
    })
    files = []

    def save(fig, name):
        fig.savefig(OUT / name, bbox_inches="tight", facecolor="white")
        plt.close(fig)
        files.append(OUT / name)

    def number_axis(ax, log=False):
        from matplotlib.ticker import FuncFormatter
        if log:
            ax.set_yscale("log")
        ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:,.0f}" if v >= 1 else f"{v:g}"))

    # 1. states expanded by algorithm and warehouse size (grouped bars, log scale)
    sizes = ["small", "medium"] if quick else ["small", "medium", "large"]
    fig, ax = plt.subplots(figsize=(7.6, 3.6))
    width = 0.24
    for j, size in enumerate(sizes):
        vals = [next(r["mean_expanded"] for r in search_summary
                     if r["layout"] == "warehouse" and r["size"] == size and r["algorithm"] == a) for a in SEARCH_ALGOS]
        xs = [i + (j - (len(sizes) - 1) / 2) * (width + 0.02) for i in range(len(SEARCH_ALGOS))]
        ax.bar(xs, vals, width=width, color=PALETTE[j], label=f"{size.capitalize()} warehouse")
    ax.set_xticks(range(len(SEARCH_ALGOS)))
    ax.set_xticklabels([a.replace("Greedy Best-First", "Greedy") for a in SEARCH_ALGOS])
    number_axis(ax, log=True)
    ax.set_ylabel("States expanded (mean, log scale)")
    ax.set_title("States expanded per search, warehouse layouts")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper center", ncol=3, bbox_to_anchor=(0.5, -0.12))
    save(fig, "search_expanded.png")

    # 2. path cost above optimal by layout type (medium); DFS is far off the scale, so cap the axis
    fig, ax = plt.subplots(figsize=(7.6, 3.4))
    kinds = [("warehouse", "Warehouse racks"), ("maze", "Maze"), ("open", "Open floor")]
    size, cap = "medium", 50
    for j, (kind, label) in enumerate(kinds):
        vals = [next(r["mean_cost_over_optimal_pct"] for r in search_summary
                     if r["layout"] == kind and r["size"] == size and r["algorithm"] == a) for a in SEARCH_ALGOS]
        xs = [i + (j - 1) * (width + 0.02) for i in range(len(SEARCH_ALGOS))]
        ax.bar(xs, [min(v, cap) for v in vals], width=width, color=PALETTE[j], label=label)
        for x, v in zip(xs, vals):
            if v > cap:
                ax.text(x, cap - 1.5, f"+{v:.0f} %", rotation=90, ha="center", va="top", fontsize=8.5,
                        color="white", fontweight="semibold")
            elif v >= 1:
                ax.text(x, v + 0.8, f"{v:.0f}", ha="center", va="bottom", fontsize=8, color="#52514e")
    for i, a in enumerate(SEARCH_ALGOS):
        if a in ("UCS", "A*"):
            ax.text(i, 1.0, "optimal\non every\nlayout", ha="center", va="bottom", fontsize=8.5, color="#52514e")
    ax.set_ylim(0, cap)
    ax.set_xticks(range(len(SEARCH_ALGOS)))
    ax.set_xticklabels([a.replace("Greedy Best-First", "Greedy") for a in SEARCH_ALGOS])
    ax.set_ylabel("Path cost above optimal (%)")
    ax.set_title(f"How much longer than optimal the route is ({size} layouts, DFS bars cut at {cap} %)")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper center", ncol=3, bbox_to_anchor=(0.5, -0.12))
    save(fig, "search_cost_gap.png")

    # 3. local-search gap vs k
    local = ["Nearest Neighbour", "Hill Climbing", "Random-Restart HC", "Simulated Annealing"]
    ks = sorted({r["k"] for r in pick_summary})
    fig, ax = plt.subplots(figsize=(7.6, 3.6))
    for j, name in enumerate(local):
        ys = [next(r["mean_gap_pct"] for r in pick_summary if r["k"] == k and r["algorithm"] == name) for k in ks]
        ax.plot(ks, ys, color=PALETTE[PICK_ALGOS.index(name)], linewidth=2, marker="o", markersize=6,
                markeredgecolor="white", markeredgewidth=1.5, label=name)
        if name in ("Nearest Neighbour", "Hill Climbing"):            # the two lines that stand apart
            ax.annotate(name, (ks[-1], ys[-1]), xytext=(8, 0), textcoords="offset points", va="center",
                        fontsize=9, color="#52514e")
    ax.set_xlabel("Items in the order (k)")
    ax.set_ylabel("Mean gap to optimal route (%)")
    ax.set_title("Route quality of the heuristic methods")
    ax.set_xticks(ks)
    ax.set_xlim(ks[0] - 1, ks[-1] + 7)
    ax.legend(loc="upper center", ncol=4, bbox_to_anchor=(0.5, -0.16))
    save(fig, "picking_gap.png")

    # 4. run time vs k (log)
    fig, ax = plt.subplots(figsize=(7.6, 3.6))
    for name in PICK_ALGOS:
        pts = [(k, r["mean_time_ms"]) for k in ks for r in pick_summary
               if r["k"] == k and r["algorithm"] == name and r["finished"] == r["runs"]]
        if not pts:
            continue
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color=PALETTE[PICK_ALGOS.index(name)], linewidth=2,
                marker="o", markersize=6, markeredgecolor="white", markeredgewidth=1.5, label=name)
    number_axis(ax, log=True)
    ax.set_xlabel("Items in the order (k)")
    ax.set_ylabel("Mean run time (ms, log scale)")
    ax.set_title("Run time: exact search grows exponentially, local search does not")
    ax.set_xticks(ks)
    ax.legend(loc="upper center", ncol=3, bbox_to_anchor=(0.5, -0.16))
    save(fig, "picking_time.png")

    # 5. convergence
    fig, ax = plt.subplots(figsize=(7.6, 3.6))
    styles = {"Simulated annealing, current route": (PALETTE[3], 1.2, 0.55),
              "Simulated annealing, best so far": (PALETTE[3], 2.4, 1.0),
              "Hill climbing (one run)": (PALETTE[1], 2.2, 1.0),
              "Random-restart HC, best so far": (PALETTE[2], 2.2, 1.0)}
    for name, pts in curves.items():
        color, lw, alpha = styles[name]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        if name.startswith("Random"):
            ax.step(xs, ys, where="post", color=color, linewidth=lw, alpha=alpha, label=name)
        else:
            ax.plot(xs, ys, color=color, linewidth=lw, alpha=alpha, label=name)
    ax.set_xscale("log")
    if conv_optimum:
        ax.axhline(conv_optimum, color="#52514e", linewidth=1)
        ax.annotate(f"optimal route proved by A*: {conv_optimum:g}", (ax.get_xlim()[0], conv_optimum),
                    xytext=(6, 5), textcoords="offset points", ha="left", fontsize=9, color="#52514e")
    ax.set_xlabel("Neighbour sequences evaluated (log scale)")
    ax.set_ylabel("Route cost")
    ax.set_title(f"Convergence on one {conv_k}-item order")
    ax.legend(loc="upper center", ncol=2, bbox_to_anchor=(0.5, -0.17))
    save(fig, "picking_convergence.png")

    # 6 + 7. CSP effort and time vs number of orders - one panel per constraint tightness
    ns = sorted({r["orders"] for r in csp_summary})
    for metric, fname, ylabel, title in (
            ("median_assignments", "csp_assignments.png", "Assignments tried (median, log scale)",
             "Search effort of the CSP solvers (backtracking capped at 50,000 assignments)"),
            ("mean_time_ms", "csp_time.png", "Mean run time (ms, log scale)", "Run time of the CSP solvers")):
        fig, axes = plt.subplots(1, 2, figsize=(7.6, 3.5), sharey=True)
        for ax, tightness in zip(axes, ("medium", "tight")):
            for j, name in enumerate(CSP_SOLVERS):
                ys = [max(0.01, next(r[metric] for r in csp_summary if r["difficulty"] == tightness
                                     and r["orders"] == n and r["algorithm"] == name)) for n in ns]
                ax.plot(ns, ys, color=PALETTE[j], linewidth=2, marker="o", markersize=5.5,
                        markeredgecolor="white", markeredgewidth=1.4, label=name)
            number_axis(ax, log=True)
            ax.set_xticks(ns)
            ax.set_xlabel("Orders in the shift")
            ax.set_title(f"{tightness.capitalize()} constraints", fontsize=10.5, pad=6)
        axes[0].set_ylabel(ylabel)
        fig.suptitle(title, x=0.06, ha="left", fontsize=12, fontweight="semibold", y=1.02)
        axes[0].legend(loc="upper center", ncol=3, bbox_to_anchor=(1.05, -0.2))
        save(fig, fname)
    return files


# ====================================================================
#  Markdown summary
# ====================================================================
def write_markdown(search_summary, pick_summary, csp_summary, quick):
    lines = ["# Benchmark summary", "", f"Generated by `python benchmark.py{' --quick' if quick else ''}`.", ""]
    lines += ["## Path planning (warehouse layouts)", "",
              "| Size | Algorithm | Optimal paths | Cost above optimal | States expanded | Peak frontier | Time (ms) |",
              "|---|---|---:|---:|---:|---:|---:|"]
    for r in search_summary:
        if r["layout"] == "warehouse":
            lines.append(f"| {r['size']} | {r['algorithm']} | {r['optimal_pct']:.0f} % | "
                         f"{r['mean_cost_over_optimal_pct']:.1f} % | {r['mean_expanded']:,.0f} | "
                         f"{r['mean_max_frontier']:,.0f} | {r['mean_time_ms']:.2f} |")
    lines += ["", "## Order picking (medium warehouse)", "",
              "| k | Method | Mean gap | Reached optimum | Time (ms) | Evaluations |", "|---:|---|---:|---:|---:|---:|"]
    for r in pick_summary:
        lines.append(f"| {r['k']} | {r['algorithm']} | {r['mean_gap_pct']:.2f} % | {r['hit_reference_pct']:.0f} % | "
                     f"{r['mean_time_ms']:.1f} | {r['mean_evaluations']:,.0f} |")
    lines += ["", "## Robot scheduling CSP", "",
              "| Difficulty | Orders | Solver | Solved | Median assignments | Mean checks | Time (ms) |",
              "|---|---:|---|---:|---:|---:|---:|"]
    for r in csp_summary:
        lines.append(f"| {r['difficulty']} | {r['orders']} | {r['algorithm']} | {r['solved_pct']:.0f} % | "
                     f"{r['median_assignments']:,.0f} | {r['mean_checks']:,.0f} | {r['mean_time_ms']:.1f} |")
    (OUT / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--quick", action="store_true", help="smaller, faster run")
    args = parser.parse_args()
    t0 = time.perf_counter()
    OUT.mkdir(exist_ok=True)
    search_summary = bench_search(args.quick)
    pick_summary, curves, conv_optimum, conv_k = bench_picking(args.quick)
    csp_summary = bench_scheduling(args.quick)
    write_markdown(search_summary, pick_summary, csp_summary, args.quick)
    files = make_charts(search_summary, pick_summary, curves, conv_optimum, conv_k, csp_summary, args.quick)
    print(f"\nDone in {time.perf_counter() - t0:.0f} s. Results are in {OUT}"
          + (f" ({len(files)} charts)" if files else ""))


if __name__ == "__main__":
    sys.exit(main())
