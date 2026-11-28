"""
warebot/cli.py - a text-only demonstration (no browser needed).

    python main.py --cli
"""
from __future__ import annotations

import random

from . import picking, scheduling, search
from .warehouse import generate_layout, random_order


def _table(headers, rows):
    widths = [max(len(str(x)) for x in col) for col in zip(headers, *rows)]
    line = "  ".join(h.ljust(w) for h, w in zip(headers, widths))
    print("  " + line)
    print("  " + "  ".join("-" * w for w in widths))
    for row in rows:
        print("  " + "  ".join(str(x).ljust(w) for x, w in zip(row, widths)))


def _ascii_map(wh, path, start, goal):
    on_path = set(path)
    for r in range(wh.rows):
        chars = []
        for c in range(wh.cols):
            cell = (r, c)
            if cell == start:
                chars.append("S")
            elif cell == goal:
                chars.append("G")
            elif cell in on_path:
                chars.append("*")
            else:
                chars.append(wh.grid[r][c])
        print("  " + "".join(chars))


def demo(size="small", seed=7):
    wh = generate_layout("warehouse", size, seed)
    rng = random.Random(seed)
    print(f"\nWareBot AI - text demonstration on {wh.name}: {wh.rows} x {wh.cols} cells")
    print("Legend: '#' rack  '~' congestion zone (move cost 3)  '.' floor (move cost 1)\n")

    # ---------------------------------------------------------------- Module 1
    start = wh.depot
    goal = max(wh.pick_cells(), key=lambda cell: abs(cell[0] - start[0]) + abs(cell[1] - start[1])
               + rng.random())
    print(f"MODULE 1 - path planning from the dock {start} to the pick location {goal}")
    rows, best = [], None
    for name in search.ALGORITHMS:
        res = search.find_path(wh, start, goal, name, max_expansions=1_500_000)
        best = res.cost if best is None else min(best, res.cost)
        rows.append([name, res.status, f"{res.cost:g}", res.steps, res.nodes_expanded,
                     res.max_frontier, f"{res.time_ms:.2f}"])
    for row in rows:
        row.append("yes" if float(row[2]) == best else "no")
    _table(["Algorithm", "Status", "Cost", "Steps", "Expanded", "Max frontier", "Time ms", "Optimal"], rows)
    astar = search.find_path(wh, start, goal, "A*")
    print("\n  A* route ('*'):")
    _ascii_map(wh, astar.path, start, goal)

    # ---------------------------------------------------------------- Module 2
    k = 10
    prob = picking.PickingProblem(wh, random_order(wh, k, rng))
    print(f"\nMODULE 2 - visiting sequence for an order of {k} items "
          f"(distance matrix: {prob.planner_calls} A* runs)")
    results = [picking.optimise_order(prob, name, seed=1) for name in picking.ALGORITHMS]
    optimum = min(r.cost for r in results if r.optimal)
    _table(["Method", "Cost", "Gap to optimum", "Time ms", "Evaluations", "Guaranteed optimal"],
           [[r.algorithm, f"{r.cost:g}", f"{100 * (r.cost / optimum - 1):.1f} %", f"{r.time_ms:.1f}",
             r.evaluations, "yes" if r.optimal else "no"] for r in results])
    best_tour = min(results, key=lambda r: r.cost)
    print("  Best sequence: D -> " + " -> ".join(str(j) for j in best_tour.order) + " -> P")

    # ---------------------------------------------------------------- Module 3
    inst = scheduling.generate_instance(14, 4, "medium", seed=seed, warehouse=wh)
    csp = scheduling.ScheduleCSP(inst)
    s = csp.stats()
    print(f"\nMODULE 3 - scheduling {s['variables']} orders on {len(inst.robots)} robots over "
          f"{inst.n_slots} time slots ({s['binary_constraints']} binary constraints)")
    rows, solution = [], None
    for name in scheduling.SOLVERS:
        res = scheduling.solve(inst, name, seed=1, max_assignments=200_000, time_limit=6)
        valid = res.solved and not scheduling.ScheduleCSP(inst).violations(res.assignment)
        rows.append([name, res.status, res.assignments, res.backtracks, res.checks,
                     f"{res.time_ms:.1f}", "yes" if valid else "-"])
        if valid and name == "MAC (AC-3)":
            solution = res.assignment
    _table(["Solver", "Status", "Assignments", "Backtracks", "Checks", "Time ms", "Valid"], rows)
    if solution:
        print("\n  Schedule found by MAC (rows = robots, columns = time slots):")
        for r, robot in enumerate(inst.robots):
            line = ["  .  "] * inst.n_slots
            for s_ in robot.charging:
                line[s_] = " chg "
            for i, (rr, t) in solution.items():
                if rr == r:
                    for x in range(t, t + inst.orders[i].duration):
                        line[x] = f"{inst.orders[i].name:^5}"
            print(f"  {robot.name} ({robot.capacity:>2} kg{' cold' if robot.cold else '     '}) |"
                  + "|".join(line) + "|")
    print("\nStart the visual dashboard with:  python main.py\n")
