"""
warebot/scheduling.py  -  MODULE 3: Robot task scheduling as a CSP
==================================================================

For one shift we must decide WHICH robot executes each customer order and
WHEN it starts, so that every operational rule of the warehouse holds.

CSP formulation
---------------
  Variables : X_i, one per order i
  Domains   : D_i = { (robot r, start slot t) }        - a time slot is ~1 minute
  Unary constraints (used to build the domains)
    U1 capacity      weight_i <= capacity_r
    U2 cold zone     cold-storage orders need a cold-certified robot
    U3 time window   release_i <= t   and   t + duration_i <= deadline_i
    U4 charging      robot r is not docked for charging during t .. t+duration_i-1
  Binary constraints (between two orders i and j)
    B1 robot clash   same robot  =>  their time intervals must not overlap
    B2 zone clash    same picking zone  =>  intervals must not overlap
                     (narrow aisles: one robot per zone at a time)
    B3 precedence    order a must finish before order b starts (replenishment first)
    B4 consolidation orders of the same customer must use the same robot

Solvers
-------
  Backtracking                - plain chronological backtracking (baseline)
  BT + MRV + LCV              - variable/value ordering heuristics, no inference
  Forward Checking (+ MRV)    - prune neighbours' domains after every assignment
  MAC (AC-3) (+ MRV + LCV)    - Maintain Arc Consistency with AC-3 after every assignment
  Min-Conflicts               - local search over complete assignments

The order durations come from Module 2: each order's pick route is optimised,
and its travel time is converted into a number of time slots.
"""
from __future__ import annotations

import math
import random
import time
from collections import deque
from dataclasses import dataclass, field

from .picking import PickingProblem, hill_climbing, nearest_neighbour
from .warehouse import ZONES, random_order

PREC_IJ, PREC_JI, SAME = 1, 2, 4
TRACE_CAP = 6000


# ====================================================================
#  Instance description
# ====================================================================
@dataclass
class Robot:
    name: str
    capacity: int                 # kg
    cold: bool = False            # certified for the cold-storage zone
    charging: list = field(default_factory=list)   # slots when the robot is docked


@dataclass
class Order:
    name: str
    weight: int                   # kg
    duration: int                 # slots
    release: int                  # earliest start slot
    deadline: int                 # must be finished by this time (t + duration <= deadline)
    zone: int                     # picking zone of the items
    cold: bool = False
    customer: str = ""
    items: list = field(default_factory=list)      # pick cells (from Module 2)
    tour_cost: float = 0.0                          # optimised travel cost (from Module 2)


@dataclass
class SchedulingInstance:
    robots: list
    orders: list
    n_slots: int
    precedences: list = field(default_factory=list)   # (a, b): a must finish before b starts
    same_robot: list = field(default_factory=list)    # (a, b): same customer -> same robot
    n_zones: int = 4
    slot_seconds: float = 45.0
    planted: dict = field(default_factory=dict)       # generator's hidden reference solution
    seed: object = None

    def to_dict(self, include_planted=False):
        data = {
            "robots": [vars(r).copy() for r in self.robots],
            "orders": [dict(vars(o), items=[list(c) for c in o.items]) for o in self.orders],
            "n_slots": self.n_slots, "precedences": [list(p) for p in self.precedences],
            "same_robot": [list(p) for p in self.same_robot], "n_zones": self.n_zones,
            "slot_seconds": self.slot_seconds, "seed": self.seed,
        }
        if include_planted:
            data["planted"] = {str(k): list(v) for k, v in self.planted.items()}
        return data

    @classmethod
    def from_dict(cls, d):
        robots = [Robot(r["name"], int(r["capacity"]), bool(r.get("cold", False)),
                        [int(s) for s in r.get("charging", [])]) for r in d["robots"]]
        orders = [Order(o["name"], int(o["weight"]), int(o["duration"]), int(o["release"]),
                        int(o["deadline"]), int(o["zone"]), bool(o.get("cold", False)),
                        o.get("customer", ""), [tuple(c) for c in o.get("items", [])],
                        float(o.get("tour_cost", 0.0))) for o in d["orders"]]
        planted = {int(k): tuple(v) for k, v in d.get("planted", {}).items()}
        return cls(robots, orders, int(d["n_slots"]), [tuple(p) for p in d.get("precedences", [])],
                   [tuple(p) for p in d.get("same_robot", [])], int(d.get("n_zones", 4)),
                   float(d.get("slot_seconds", 45.0)), planted, d.get("seed"))


# ====================================================================
#  CSP model
# ====================================================================
class ScheduleCSP:
    def __init__(self, inst):
        self.inst = inst
        self.n = len(inst.orders)
        self.variables = list(range(self.n))
        self.dur = [o.duration for o in inst.orders]
        self.zone = [o.zone for o in inst.orders]
        self.domains = [self._unary_domain(i) for i in range(self.n)]
        self.full_domain_size = self.n * len(inst.robots) * inst.n_slots
        self.checks = 0

        # pairs with an explicit precedence / consolidation constraint
        self.pair_kind = {}
        for a, b in inst.precedences:
            self.pair_kind[(a, b)] = self.pair_kind.get((a, b), 0) | PREC_IJ
            self.pair_kind[(b, a)] = self.pair_kind.get((b, a), 0) | PREC_JI
        for a, b in inst.same_robot:
            self.pair_kind[(a, b)] = self.pair_kind.get((a, b), 0) | SAME
            self.pair_kind[(b, a)] = self.pair_kind.get((b, a), 0) | SAME

        # constraint graph: only pairs that can actually interfere
        robots_of = [{r for r, _ in dom} for dom in self.domains]
        window = [(min((t for _, t in dom), default=0),
                   max((t for _, t in dom), default=-1) + self.dur[i])
                  for i, dom in enumerate(self.domains)]
        self.neighbors = [set() for _ in range(self.n)]
        self.counts = {"robot clash": 0, "zone clash": 0, "precedence": len(inst.precedences),
                       "consolidation": len(inst.same_robot)}
        for i in range(self.n):
            for j in range(i + 1, self.n):
                overlap = window[i][0] < window[j][1] and window[j][0] < window[i][1]
                robot = overlap and bool(robots_of[i] & robots_of[j])
                zone = overlap and self.zone[i] == self.zone[j]
                if robot:
                    self.counts["robot clash"] += 1
                if zone:
                    self.counts["zone clash"] += 1
                if robot or zone or (i, j) in self.pair_kind:
                    self.neighbors[i].add(j)
                    self.neighbors[j].add(i)
        self.n_constraints = sum(len(nb) for nb in self.neighbors) // 2

    # -------------------------------------------------- unary constraints
    def unary_ok(self, i, value):
        r, t = value
        o, robot = self.inst.orders[i], self.inst.robots[r]
        return (o.weight <= robot.capacity                                   # U1
                and (not o.cold or robot.cold)                               # U2
                and o.release <= t and t + o.duration <= min(o.deadline, self.inst.n_slots)  # U3
                and not any(s in robot.charging for s in range(t, t + o.duration)))  # U4

    def _unary_domain(self, i):
        o = self.inst.orders[i]
        values = []
        for t in range(o.release, self.inst.n_slots):
            for r in range(len(self.inst.robots)):
                if self.unary_ok(i, (r, t)):
                    values.append((r, t))
        return values

    # -------------------------------------------------- binary constraints
    def consistent(self, i, vi, j, vj):
        """True if X_i = vi and X_j = vj satisfy every binary constraint between i and j."""
        self.checks += 1
        ri, ti = vi
        rj, tj = vj
        di, dj = self.dur[i], self.dur[j]
        if ti < tj + dj and tj < ti + di:                      # the time intervals overlap
            if ri == rj or self.zone[i] == self.zone[j]:       # B1 robot clash / B2 zone clash
                return False
        kind = self.pair_kind.get((i, j))
        if kind:
            if kind & PREC_IJ and ti + di > tj:                # B3: i must finish before j
                return False
            if kind & PREC_JI and tj + dj > ti:                # B3: j must finish before i
                return False
            if kind & SAME and ri != rj:                       # B4 consolidation
                return False
        return True

    def explain(self, i, vi, j, vj):
        """Names of the binary constraints violated by the pair (for reports/GUI)."""
        ri, ti = vi
        rj, tj = vj
        di, dj = self.dur[i], self.dur[j]
        out = []
        overlap = ti < tj + dj and tj < ti + di
        if overlap and ri == rj:
            out.append("robot clash")
        if overlap and self.zone[i] == self.zone[j]:
            out.append("zone clash")
        kind = self.pair_kind.get((i, j), 0)
        if kind & PREC_IJ and ti + di > tj or kind & PREC_JI and tj + dj > ti:
            out.append("precedence")
        if kind & SAME and ri != rj:
            out.append("consolidation")
        return out

    def violations(self, assignment):
        """List every violated constraint of a (possibly partial) assignment."""
        names = [o.name for o in self.inst.orders]
        problems = []
        for i in range(self.n):
            if i not in assignment:
                problems.append(f"{names[i]} is not scheduled")
            elif not self.unary_ok(i, tuple(assignment[i])):
                problems.append(f"{names[i]} breaks a unary rule (capacity/cold/window/charging)")
        keys = sorted(k for k in assignment)
        for x, i in enumerate(keys):
            for j in keys[x + 1:]:
                for why in self.explain(i, tuple(assignment[i]), j, tuple(assignment[j])):
                    problems.append(f"{names[i]} & {names[j]}: {why}")
        return problems

    def conflicts(self, var, value, assignment):
        """Number of assigned neighbours that conflict with X_var = value."""
        return sum(1 for u in self.neighbors[var]
                   if u in assignment and not self.consistent(var, value, u, assignment[u]))

    def stats(self):
        return {"variables": self.n, "domain_values": sum(len(d) for d in self.domains),
                "values_before_unary": self.full_domain_size,
                "binary_constraints": self.n_constraints, **self.counts}


# ====================================================================
#  Arc consistency (AC-3)
# ====================================================================
def revise(csp, domains, xi, xj, saved):
    """Remove values of X_i that have no supporting value in X_j. True if D_i changed."""
    dj = domains[xj]
    keep = [vi for vi in domains[xi] if any(csp.consistent(xi, vi, xj, vj) for vj in dj)]
    if len(keep) < len(domains[xi]):
        saved.append((xi, domains[xi]))
        domains[xi] = keep
        return True
    return False


def ac3(csp, domains, arcs, saved, fixed=()):
    """AC-3: make every arc in the queue consistent; False if some domain becomes empty."""
    queue = deque(arcs)
    queued = set(queue)
    revisions = 0
    while queue:
        xi, xj = queue.popleft()
        queued.discard((xi, xj))
        revisions += 1
        if revise(csp, domains, xi, xj, saved):
            if not domains[xi]:
                return False, revisions
            for xk in csp.neighbors[xi]:
                if xk != xj and xk not in fixed and (xk, xi) not in queued:
                    queue.append((xk, xi))
                    queued.add((xk, xi))
    return True, revisions


# ====================================================================
#  Results
# ====================================================================
@dataclass
class CSPResult:
    algorithm: str
    status: str                       # "solved" | "unsatisfiable" | "limit reached"
    assignment: dict = field(default_factory=dict)
    assignments: int = 0              # values tried (search nodes) / repair steps
    backtracks: int = 0               # assignments that had to be undone
    checks: int = 0                   # binary-constraint checks
    pruned: int = 0                   # values removed by inference (FC / MAC)
    time_ms: float = 0.0
    trace: list = field(default_factory=list)
    extra: dict = field(default_factory=dict)

    @property
    def solved(self):
        return self.status == "solved"

    def summary(self):
        return {"algorithm": self.algorithm, "status": self.status, "assignments": self.assignments,
                "backtracks": self.backtracks, "checks": self.checks, "pruned": self.pruned,
                "time_ms": round(self.time_ms, 3), **{k: v for k, v in self.extra.items()
                                                       if isinstance(v, (int, float, str))}}


class _SearchLimit(Exception):
    pass


# ====================================================================
#  Backtracking family
# ====================================================================
def backtracking_search(csp, name="Backtracking", var_order="static", value_order="natural",
                        inference=None, max_assignments=300_000, time_limit=10.0,
                        record_trace=False):
    t0 = time.perf_counter()
    csp.checks = 0
    n = csp.n
    domains = [list(d) for d in csp.domains]
    assignment = {}
    trace = [] if record_trace else None
    counters = {"assignments": 0, "backtracks": 0, "pruned": 0}
    extra = {}

    def finish(status):
        return CSPResult(name, status, dict(assignment) if status == "solved" else {},
                         counters["assignments"], counters["backtracks"], csp.checks,
                         counters["pruned"], (time.perf_counter() - t0) * 1000.0,
                         trace or [], extra)

    if any(not d for d in domains):
        extra["reason"] = "an order has no value left after the unary constraints"
        return finish("unsatisfiable")
    if inference == "mac":                               # AC-3 pre-processing
        saved = []
        before = sum(len(d) for d in domains)
        ok, revisions = ac3(csp, domains, [(i, j) for i in range(n) for j in csp.neighbors[i]], saved)
        extra["ac3_preprocess_removed"] = before - sum(len(d) for d in domains)
        extra["ac3_revisions"] = revisions
        if not ok:
            extra["reason"] = "AC-3 emptied a domain before search"
            return finish("unsatisfiable")

    def legal_values(var):
        if inference:                                    # domains are already filtered
            return domains[var]
        return [val for val in domains[var]
                if all(csp.consistent(var, val, u, assignment[u])
                       for u in csp.neighbors[var] if u in assignment)]

    def select_variable():
        unassigned = [v for v in range(n) if v not in assignment]
        if var_order == "static":
            return unassigned[0]
        best_key, best_var = None, None                  # MRV, ties -> degree heuristic
        for v in unassigned:
            remaining = len(legal_values(v))
            degree = sum(1 for u in csp.neighbors[v] if u not in assignment)
            key = (remaining, -degree, v)
            if best_key is None or key < best_key:
                best_key, best_var = key, v
        return best_var

    def ordered_values(var):
        values = list(domains[var])
        if value_order != "lcv":
            return values
        scored = []                                      # LCV: least constraining value first
        for idx, val in enumerate(values):
            ruled_out = 0
            for u in csp.neighbors[var]:
                if u not in assignment:
                    for w in domains[u]:
                        if not csp.consistent(var, val, u, w):
                            ruled_out += 1
            scored.append((ruled_out, idx, val))
        scored.sort()
        return [val for _, _, val in scored]

    def forward_check(var, val, saved):
        for u in csp.neighbors[var]:
            if u in assignment:
                continue
            keep = [w for w in domains[u] if csp.consistent(var, val, u, w)]
            if len(keep) < len(domains[u]):
                counters["pruned"] += len(domains[u]) - len(keep)
                saved.append((u, domains[u]))
                domains[u] = keep
                if not keep:
                    return False
        return True

    def maintain_arc_consistency(var, val, saved):
        saved.append((var, domains[var]))
        domains[var] = [val]
        before = sum(len(domains[u]) for u in range(n) if u not in assignment)
        arcs = [(u, var) for u in csp.neighbors[var] if u not in assignment]
        ok, _ = ac3(csp, domains, arcs, saved, fixed=assignment)
        after = sum(len(domains[u]) for u in range(n) if u not in assignment)
        counters["pruned"] += before - after
        return ok

    def restore(saved):
        for var, old in reversed(saved):
            domains[var] = old

    def backtrack():
        if len(assignment) == n:
            return True
        var = select_variable()
        for val in ordered_values(var):
            if counters["assignments"] >= max_assignments or time.perf_counter() - t0 > time_limit:
                raise _SearchLimit
            if not inference and not all(csp.consistent(var, val, u, assignment[u])
                                         for u in csp.neighbors[var] if u in assignment):
                continue
            counters["assignments"] += 1
            assignment[var] = val
            if trace is not None and len(trace) < TRACE_CAP:
                trace.append(("a", var, val[0], val[1]))
            saved = []
            ok = True
            if inference == "fc":
                ok = forward_check(var, val, saved)
            elif inference == "mac":
                ok = maintain_arc_consistency(var, val, saved)
            if ok and backtrack():
                return True
            restore(saved)
            del assignment[var]
            counters["backtracks"] += 1
            if trace is not None and len(trace) < TRACE_CAP:
                trace.append(("u", var))
        return False

    try:
        found = backtrack()
    except _SearchLimit:
        extra["reason"] = "assignment or time limit reached"
        return finish("limit reached")
    if not found:
        extra["reason"] = "search space exhausted - no schedule satisfies all constraints"
    return finish("solved" if found else "unsatisfiable")


# ====================================================================
#  Local search: Min-Conflicts
# ====================================================================
def _least_conflicting(csp, var, assignment, rng):
    best, best_values = None, []
    for val in csp.domains[var]:
        c = csp.conflicts(var, val, assignment)
        if best is None or c < best:
            best, best_values = c, [val]
        elif c == best:
            best_values.append(val)
    return rng.choice(best_values)


def min_conflicts(csp, rng=None, max_steps=3000, restarts=4, time_limit=10.0, record_trace=False):
    """Start from a complete (greedy) assignment and repeatedly move a randomly chosen
    conflicted variable to the value with the fewest conflicts."""
    t0 = time.perf_counter()
    rng = rng or random.Random()
    csp.checks = 0
    n = csp.n
    trace = [] if record_trace else None
    if any(not d for d in csp.domains):
        return CSPResult("Min-Conflicts", "unsatisfiable", time_ms=(time.perf_counter() - t0) * 1000,
                         extra={"reason": "an order has no value left after the unary constraints"})
    steps_total = 0
    best_total, best_assignment = math.inf, {}
    run_steps = max(1, max_steps // max(1, restarts))
    total = math.inf
    for run in range(max(1, restarts)):
        assignment = {}
        for var in rng.sample(range(n), n):              # greedy initial complete assignment
            assignment[var] = _least_conflicting(csp, var, assignment, rng)
            if trace is not None and len(trace) < TRACE_CAP:
                trace.append(("a", var, *assignment[var]))
        conf = [csp.conflicts(v, assignment[v], assignment) for v in range(n)]
        total = sum(conf) // 2
        if total < best_total:
            best_total, best_assignment = total, dict(assignment)
        for _ in range(run_steps):
            if total == 0 or time.perf_counter() - t0 > time_limit:
                break
            conflicted = [v for v in range(n) if conf[v] > 0]
            var = rng.choice(conflicted)
            old = assignment[var]
            new = _least_conflicting(csp, var, assignment, rng)   # neighbours never include var itself
            steps_total += 1
            if new != old:
                for u in csp.neighbors[var]:
                    was = not csp.consistent(var, old, u, assignment[u])
                    now = not csp.consistent(var, new, u, assignment[u])
                    if was != now:
                        d = 1 if now else -1
                        conf[u] += d
                        conf[var] += d
                        total += d
                assignment[var] = new
                if trace is not None and len(trace) < TRACE_CAP:
                    trace.append(("a", var, *new))
            if total < best_total:
                best_total, best_assignment = total, dict(assignment)
        if total == 0:
            break
    status = "solved" if best_total == 0 else "limit reached"
    extra = {"restarts_used": run + 1, "remaining_conflicts": best_total}
    if status != "solved":
        extra["reason"] = f"stopped with {best_total} violated constraints"
    return CSPResult("Min-Conflicts", status, best_assignment if status == "solved" else {},
                     steps_total, 0, csp.checks, 0, (time.perf_counter() - t0) * 1000.0,
                     trace or [], extra)


# ====================================================================
#  Registry
# ====================================================================
SOLVERS = {
    "Backtracking": dict(var_order="static", value_order="natural", inference=None),
    "BT + MRV + LCV": dict(var_order="mrv", value_order="lcv", inference=None),
    "Forward Checking": dict(var_order="mrv", value_order="natural", inference="fc"),
    "MAC (AC-3)": dict(var_order="mrv", value_order="lcv", inference="mac"),
    "Min-Conflicts": None,
}
SOLVER_INFO = {
    "Backtracking": "Chronological backtracking, fixed variable order, no inference",
    "BT + MRV + LCV": "Backtracking + Minimum-Remaining-Values / degree + Least-Constraining-Value",
    "Forward Checking": "Backtracking + MRV + forward checking of neighbour domains",
    "MAC (AC-3)": "Backtracking + MRV + LCV + AC-3 arc consistency after every assignment",
    "Min-Conflicts": "Local search: repair a complete assignment one conflicted variable at a time",
}


def solve(instance, algorithm="MAC (AC-3)", seed=None, record_trace=False,
          max_assignments=300_000, time_limit=10.0, max_steps=3000):
    csp = instance if isinstance(instance, ScheduleCSP) else ScheduleCSP(instance)
    if algorithm not in SOLVERS:
        raise ValueError(f"unknown solver {algorithm!r}; choose from {list(SOLVERS)}")
    if algorithm == "Min-Conflicts":
        return min_conflicts(csp, random.Random(seed), max_steps=max_steps,
                             time_limit=time_limit, record_trace=record_trace)
    return backtracking_search(csp, algorithm, max_assignments=max_assignments,
                               time_limit=time_limit, record_trace=record_trace,
                               **SOLVERS[algorithm])


# ====================================================================
#  Instance generator (planted solution -> always satisfiable)
# ====================================================================
# Constraint tightness: how busy the robots are and how much slack the time windows have.
# Tighter shifts have smaller domains - more constrained, but not always harder to search.
DIFFICULTY = {
    "loose": {"utilisation": 0.55, "slack": 3, "prec": 0.10, "same": 0.06},
    "medium": {"utilisation": 0.70, "slack": 2, "prec": 0.15, "same": 0.10},
    "tight": {"utilisation": 0.85, "slack": 1, "prec": 0.20, "same": 0.12},
}
ROBOT_FLEET = [("R1", 50, True), ("R2", 30, False), ("R3", 40, True),
               ("R4", 25, False), ("R5", 35, False), ("R6", 45, True)]
SLOT_SECONDS = {"small": 50.0, "medium": 72.0, "large": 108.0}   # length of one time slot
PICK_SECONDS = 8.0                                                 # handling time per item


def _plant(durations, zones, n_robots, n_slots, rng):
    """Build one valid schedule (respecting robot and zone exclusivity)."""
    robot_busy = [[False] * n_slots for _ in range(n_robots)]
    zone_busy = {}
    order = list(range(len(durations)))
    rng.shuffle(order)
    order.sort(key=lambda i: -durations[i])          # long orders first, random among ties
    plan = {}
    for i in order:
        d, z = durations[i], zones[i]
        zb = zone_busy.setdefault(z, [False] * n_slots)
        options = [(r, t) for t in range(n_slots - d + 1) for r in range(n_robots)
                   if not any(robot_busy[r][t:t + d]) and not any(zb[t:t + d])]
        if not options:
            return None, None
        earliest = min(t for _, t in options)
        r, t = rng.choice([o for o in options if o[1] <= earliest + 2])
        for s in range(t, t + d):
            robot_busy[r][s] = True
            zb[s] = True
        plan[i] = (r, t)
    return plan, robot_busy


def generate_instance(n_orders=14, n_robots=4, difficulty="medium", seed=None, warehouse=None,
                      n_zones=None, slot_seconds=None):
    """Create a scheduling instance. With a warehouse, every order gets real pick
    locations, its route is optimised (Module 2) and the travel time decides
    the duration. A hidden schedule is planted first, so a solution always exists."""
    rng = random.Random(seed)
    cfg = DIFFICULTY[difficulty]
    n_robots = max(1, min(n_robots, len(ROBOT_FLEET)))
    robots = [Robot(name, cap, cold) for name, cap, cold in ROBOT_FLEET[:n_robots]]
    n_zones = n_zones or (ZONES.get(warehouse.size, 4) if warehouse is not None else 4)

    zones, durations, items, costs = [], [], [], []
    if warehouse is not None:
        slot = slot_seconds or SLOT_SECONDS.get(warehouse.size, 45.0)
        for _ in range(n_orders):
            zone = rng.randrange(n_zones)
            picks = random_order(warehouse, rng.randint(2, 5), rng, zone=zone, n_zones=n_zones)
            prob = PickingProblem(warehouse, picks)
            tour = hill_climbing(prob, initial=nearest_neighbour(prob).order)   # NN + 2-opt
            zones.append(warehouse.zone_of(picks[0], n_zones))
            items.append(picks)
            costs.append(round(tour.cost, 1))
            work = tour.cost + PICK_SECONDS * len(picks)          # travel + handling time
            durations.append(min(3, max(1, int(work / slot + 0.5))))
    else:
        slot = slot_seconds or 45.0
        for _ in range(n_orders):
            zones.append(rng.randrange(n_zones))
            items.append([])
            costs.append(0.0)
            durations.append(rng.choice((1, 1, 2, 2, 2, 3)))

    n_slots = max(max(durations) + 1, math.ceil(sum(durations) / (n_robots * cfg["utilisation"])))
    plan = busy = None
    for attempt in range(80):
        plan, busy = _plant(durations, zones, n_robots, n_slots, rng)
        if plan is not None:
            break
        if attempt % 4 == 3:
            n_slots += 1
    if plan is None:
        raise RuntimeError("could not build a feasible schedule - try fewer orders")

    for r, robot in enumerate(robots):                   # one charging break in an idle slot
        idle = [s for s in range(n_slots) if not busy[r][s]]
        if idle and rng.random() < 0.85:
            robot.charging = [rng.choice(idle)]

    orders = []
    slack = cfg["slack"]
    for i in range(n_orders):
        r, t = plan[i]
        robot = robots[r]
        cold = robot.cold and rng.random() < 0.3
        weight = rng.randint(4, robot.capacity)
        release = max(0, t - rng.randint(0, slack))
        deadline = min(n_slots, t + durations[i] + rng.randint(0, slack))
        orders.append(Order(f"O{i + 1}", weight, durations[i], release, deadline, zones[i], cold,
                            f"C{i + 1:02d}", items[i], costs[i]))

    prec_candidates = [(a, b) for a in range(n_orders) for b in range(n_orders)
                       if a != b and plan[a][1] + durations[a] <= plan[b][1]]
    rng.shuffle(prec_candidates)
    precedences, used = [], set()
    for a, b in prec_candidates:
        if len(precedences) >= round(cfg["prec"] * n_orders):
            break
        if (a, b) not in used and (b, a) not in used:
            precedences.append((a, b))
            used.add((a, b))
    same_candidates = [(a, b) for a in range(n_orders) for b in range(a + 1, n_orders)
                       if plan[a][0] == plan[b][0] and (a, b) not in used and (b, a) not in used]
    rng.shuffle(same_candidates)
    same_robot = same_candidates[:round(cfg["same"] * n_orders)]
    for a, b in same_robot:
        orders[b].customer = orders[a].customer

    inst = SchedulingInstance(robots, orders, n_slots, precedences, same_robot, n_zones, slot,
                              planted=dict(plan), seed=seed)
    problems = ScheduleCSP(inst).violations(plan)
    if problems:                                         # should never happen
        raise RuntimeError("generator produced an inconsistent instance: " + "; ".join(problems))
    return inst
