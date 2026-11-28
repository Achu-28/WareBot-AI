"""
warebot/picking.py  -  MODULE 2: Order-picking route optimisation
=================================================================

A customer order contains k items stored at k different rack locations.
The robot starts at its dock D, must visit every pick location exactly
once (in any order) and finish at the packing station P.  We want the
visiting sequence with the minimum total travel cost.  This is a
Travelling-Salesman-Path problem: NP-hard, with k! possible sequences.

Two formulations are used
-------------------------
1) Complete-state formulation  ->  local search (Hill Climbing, Simulated Annealing)
     State      : a complete visiting sequence, e.g. [3, 1, 4, 2]
     Neighbours : 2-opt moves - reverse any contiguous block of the sequence
     Objective  : cost(seq) = d(D, s1) + d(s1, s2) + ... + d(sk, P)   (minimise)

2) Incremental (state-space) formulation  ->  exact search (UCS and A*)
     State      : (current location, set of picks already visited)
     Initial    : (D, {})                Goal : (P, all k picks visited)
     Actions    : travel to an unvisited pick; when all are picked, go to P
     Step cost  : d(a, b) = shortest-path travel cost between the two locations
     Heuristic  : nearest unvisited pick from here + MST(unvisited picks)
                  + cheapest link from an unvisited pick to P
                  (admissible and consistent -> A* returns the optimal sequence)

All pairwise distances d(a, b) are computed with the A* path planner of
Module 1, so the modules are layered on top of each other.
"""
from __future__ import annotations

import itertools
import math
import random
import time
from dataclasses import dataclass, field

from .search import GridPathProblem, SearchProblem, astar_search, uniform_cost_search


# ====================================================================
#  Problem instance
# ====================================================================
class PickingProblem:
    """Points are indexed 0 = dock D, 1..k = pick locations, k+1 = packing station P."""

    def __init__(self, warehouse, picks, start=None, end=None):
        self.wh = warehouse
        self.picks = [tuple(p) for p in picks]
        self.start = tuple(start) if start is not None else warehouse.depot
        self.end = tuple(end) if end is not None else warehouse.packing
        self.points = [self.start] + self.picks + [self.end]
        self.k = len(self.picks)
        self.END = self.k + 1
        n = len(self.points)
        self.D = [[0.0] * n for _ in range(n)]
        self._paths = {}
        self.planner_calls = 0
        self.planner_expansions = 0
        t0 = time.perf_counter()
        for i in range(n):
            for j in range(i + 1, n):
                result = astar_search(GridPathProblem(warehouse, self.points[i], self.points[j]))
                if not result.found:
                    raise ValueError(f"location {self.points[j]} cannot be reached from {self.points[i]}")
                self.D[i][j] = self.D[j][i] = result.cost
                self._paths[(i, j)] = result.path
                self.planner_calls += 1
                self.planner_expansions += result.nodes_expanded
        self.matrix_ms = (time.perf_counter() - t0) * 1000.0

    def sequence_cost(self, order):
        """Total travel cost of visiting the picks in `order` (list of indices 1..k)."""
        D = self.D
        total, prev = 0.0, 0
        for j in order:
            total += D[prev][j]
            prev = j
        return total + D[prev][self.END]

    def route(self, order):
        """Full cell-by-cell route D -> picks (in order) -> P."""
        idx = [0] + list(order) + [self.END]
        cells = [self.start]
        for a, b in zip(idx, idx[1:]):
            if a == b:
                continue
            segment = self._paths[(a, b)] if a < b else self._paths[(b, a)][::-1]
            cells.extend(segment[1:])
        return cells

    def is_valid_order(self, order):
        return sorted(order) == list(range(1, self.k + 1))


# ====================================================================
#  Result object
# ====================================================================
@dataclass
class TourResult:
    algorithm: str
    order: list
    cost: float
    time_ms: float
    evaluations: int = 0          # candidate sequences / neighbours / search nodes evaluated
    iterations: int = 0           # HC: improving steps, SA: moves tried, RRHC: restarts
    states_expanded: int = 0      # exact search only
    optimal: bool = False         # True when the method GUARANTEES optimality
    status: str = "ok"
    history: list = field(default_factory=list)     # convergence: (iteration, current, best)
    snapshots: list = field(default_factory=list)   # (iteration, sequence) for animation
    extra: dict = field(default_factory=dict)

    def summary(self):
        return {"algorithm": self.algorithm, "status": self.status,
                "cost": round(self.cost, 3) if math.isfinite(self.cost) else None,
                "time_ms": round(self.time_ms, 3), "evaluations": self.evaluations,
                "iterations": self.iterations, "states_expanded": self.states_expanded,
                "optimal": self.optimal}


def _elapsed(t0):
    return (time.perf_counter() - t0) * 1000.0


def _random_order(prob, rng):
    order = list(range(1, prob.k + 1))
    rng.shuffle(order)
    return order


def _two_opt_delta(D, seq, i, j):
    """Cost change if the block seq[i..j] is reversed (seq includes D at 0 and P at the end).
    Only the two edges at the ends of the block change because distances are symmetric."""
    a, b = seq[i - 1], seq[i]
    c, d = seq[j], seq[j + 1]
    return D[a][c] + D[b][d] - D[a][b] - D[c][d]


def _trivial(name, prob, t0):
    order = list(range(1, prob.k + 1))
    return TourResult(name, order, prob.sequence_cost(order), _elapsed(t0), evaluations=1,
                      optimal=True, history=[(0, prob.sequence_cost(order), prob.sequence_cost(order))],
                      snapshots=[(0, order)])


# ====================================================================
#  Baseline: Nearest-Neighbour construction (greedy)
# ====================================================================
def nearest_neighbour(prob, **_):
    """Always walk to the closest unvisited pick. Fast, but often 10-25 % above optimal."""
    t0 = time.perf_counter()
    D = prob.D
    unvisited = set(range(1, prob.k + 1))
    current, order, evaluations = 0, [], 0
    snapshots = [(0, [])]
    while unvisited:
        evaluations += len(unvisited)
        nxt = min(unvisited, key=lambda j: (D[current][j], j))
        order.append(nxt)
        unvisited.remove(nxt)
        current = nxt
        snapshots.append((len(order), order[:]))
    cost = prob.sequence_cost(order)
    return TourResult("Nearest Neighbour", order, cost, _elapsed(t0), evaluations=evaluations,
                      iterations=prob.k, history=[(0, cost, cost)], snapshots=snapshots)


# ====================================================================
#  Local search 1: steepest-descent Hill Climbing with 2-opt moves
# ====================================================================
def hill_climbing(prob, rng=None, initial=None, max_steps=10_000, **_):
    """Start from a random sequence; repeatedly apply the BEST improving 2-opt move;
    stop at a local minimum (no neighbour is better)."""
    t0 = time.perf_counter()
    rng = rng or random.Random()
    k = prob.k
    if k < 2:
        return _trivial("Hill Climbing", prob, t0)
    D = prob.D
    order = list(initial) if initial else _random_order(prob, rng)
    seq = [0] + order + [prob.END]
    cost = prob.sequence_cost(order)
    start_cost = cost
    evaluations, steps = 1, 0
    history = [(0, cost, cost)]
    snapshots = [(0, seq[1:-1])]
    while steps < max_steps:
        best_delta, best_move = 0.0, None
        for i in range(1, k):
            for j in range(i + 1, k + 1):
                delta = _two_opt_delta(D, seq, i, j)
                evaluations += 1
                if delta < best_delta - 1e-9:
                    best_delta, best_move = delta, (i, j)
        if best_move is None:
            break                                   # local minimum reached
        i, j = best_move
        seq[i:j + 1] = seq[i:j + 1][::-1]
        cost += best_delta
        steps += 1
        history.append((steps, cost, cost))
        snapshots.append((steps, seq[1:-1]))
    order = seq[1:-1]
    return TourResult("Hill Climbing", order, prob.sequence_cost(order), _elapsed(t0),
                      evaluations=evaluations, iterations=steps, history=history,
                      snapshots=snapshots, extra={"start_cost": start_cost})


def random_restart_hill_climbing(prob, rng=None, restarts=20, **_):
    """Run Hill Climbing from many random starting sequences and keep the best local minimum."""
    t0 = time.perf_counter()
    rng = rng or random.Random()
    best, evaluations, local_optima = None, 0, []
    history, snapshots = [], []
    for r in range(1, restarts + 1):
        res = hill_climbing(prob, rng=rng)
        evaluations += res.evaluations
        local_optima.append(res.cost)
        if best is None or res.cost < best.cost - 1e-9:
            best = res
        history.append((r, res.cost, best.cost))
        snapshots.append((r, best.order[:]))
    distinct = len({round(c, 6) for c in local_optima})
    return TourResult("Random-Restart HC", best.order, best.cost, _elapsed(t0),
                      evaluations=evaluations, iterations=restarts, history=history,
                      snapshots=snapshots,
                      extra={"local_optima": local_optima, "distinct_local_optima": distinct})


# ====================================================================
#  Local search 2: Simulated Annealing
# ====================================================================
def simulated_annealing(prob, rng=None, iterations=None, initial_temp=None, cooling=None,
                        initial=None, **_):
    """Pick a RANDOM 2-opt neighbour. Always accept improvements; accept a worse
    sequence with probability exp(-delta / T). The temperature T is lowered
    geometrically (T <- alpha * T), so the search slowly turns into hill climbing."""
    t0 = time.perf_counter()
    rng = rng or random.Random()
    k = prob.k
    if k < 2:
        return _trivial("Simulated Annealing", prob, t0)
    D = prob.D
    n_iter = int(iterations) if iterations else max(5000, 2000 * k)
    order = list(initial) if initial else _random_order(prob, rng)
    seq = [0] + order + [prob.END]
    cost = prob.sequence_cost(order)
    best_cost, best_seq = cost, seq[:]

    estimation_moves = 0
    if initial_temp:
        T0 = float(initial_temp)
    else:
        # choose T0 so that an average uphill move is accepted with probability ~0.8
        uphill = []
        for _ in range(200):
            i, j = sorted(rng.sample(range(1, k + 1), 2))
            d = _two_opt_delta(D, seq, i, j)
            estimation_moves += 1
            if d > 1e-9:
                uphill.append(d)
        T0 = (-(sum(uphill) / len(uphill)) / math.log(0.8)) if uphill else 1.0
    alpha = float(cooling) if cooling else (1e-3) ** (1.0 / n_iter)   # T ends at 0.1 % of T0
    T = T0
    accepted = uphill_accepted = 0
    sample_every = max(1, n_iter // 300)
    snap_every = max(1, n_iter // 60)
    history = [(0, cost, best_cost, T)]
    snapshots = [(0, seq[1:-1])]
    for it in range(1, n_iter + 1):
        i, j = sorted(rng.sample(range(1, k + 1), 2))
        delta = _two_opt_delta(D, seq, i, j)
        if delta <= 0 or rng.random() < math.exp(-delta / T):
            seq[i:j + 1] = seq[i:j + 1][::-1]
            cost += delta
            accepted += 1
            if delta > 1e-9:
                uphill_accepted += 1
            if cost < best_cost - 1e-9:
                best_cost, best_seq = cost, seq[:]
        T = max(T * alpha, 1e-12)
        if it % sample_every == 0:
            history.append((it, cost, best_cost, T))
        if it % snap_every == 0:
            snapshots.append((it, seq[1:-1]))
    order = best_seq[1:-1]
    snapshots.append((n_iter, order[:]))
    return TourResult("Simulated Annealing", order, prob.sequence_cost(order), _elapsed(t0),
                      evaluations=n_iter + estimation_moves, iterations=n_iter, history=history,
                      snapshots=snapshots,
                      extra={"T0": T0, "alpha": alpha, "final_T": T, "accepted": accepted,
                             "uphill_accepted": uphill_accepted})


# ====================================================================
#  Exact search on the incremental state space (reuses Module 1's A*/UCS)
# ====================================================================
class PickSequenceProblem(SearchProblem):
    """State = (current point index, bitmask of visited picks)."""

    def __init__(self, prob, use_heuristic=True):
        self.p = prob
        self.k = prob.k
        self.END = prob.END
        self.full = (1 << prob.k) - 1
        self.initial = (0, 0)
        self.use_heuristic = use_heuristic
        self._mst_cache = {}

    def is_goal(self, state):
        return state == (self.END, self.full)

    def successors(self, state):
        u, mask = state
        D = self.p.D
        if mask == self.full:
            return [("go to packing", (self.END, mask), D[u][self.END])] if u != self.END else []
        result = []
        for j in range(1, self.k + 1):
            bit = 1 << (j - 1)
            if not mask & bit:
                result.append((f"pick {j}", (j, mask | bit), D[u][j]))
        return result

    def h(self, state):
        if not self.use_heuristic:
            return 0
        u, mask = state
        D = self.p.D
        if mask == self.full:
            return 0 if u == self.END else D[u][self.END]
        unvisited = [j for j in range(1, self.k + 1) if not mask & (1 << (j - 1))]
        return (min(D[u][j] for j in unvisited) + self._mst(mask, unvisited)
                + min(D[j][self.END] for j in unvisited))

    def _mst(self, mask, nodes):
        """Weight of a minimum spanning tree over the unvisited picks (Prim)."""
        if mask in self._mst_cache:
            return self._mst_cache[mask]
        D = self.p.D
        best = {v: D[nodes[0]][v] for v in nodes[1:]}
        total = 0.0
        while best:
            v = min(best, key=best.get)
            total += best.pop(v)
            for w in best:
                if D[v][w] < best[w]:
                    best[w] = D[v][w]
        self._mst_cache[mask] = total
        return total


def _exact(prob, name, use_heuristic, max_expansions, time_limit):
    t0 = time.perf_counter()
    problem = PickSequenceProblem(prob, use_heuristic)
    reachable = prob.k * 2 ** max(prob.k - 1, 0) + 2      # (current pick, visited set) states + start + goal
    search = astar_search if use_heuristic else uniform_cost_search
    res = search(problem, max_expansions=max_expansions, time_limit=time_limit)
    if not res.found:
        return TourResult(name, [], math.inf, _elapsed(t0), evaluations=res.nodes_generated,
                          iterations=res.nodes_expanded, states_expanded=res.nodes_expanded,
                          status="limit reached", extra={"state_space": reachable})
    order = [state[0] for state in res.path[1:-1]]
    cost = prob.sequence_cost(order)
    return TourResult(name, order, cost, _elapsed(t0), evaluations=res.nodes_generated,
                      iterations=res.nodes_expanded, states_expanded=res.nodes_expanded,
                      optimal=True, history=[(0, cost, cost)], snapshots=[(0, order)],
                      extra={"state_space": reachable, "max_frontier": res.max_frontier})


def optimal_astar(prob, max_expansions=400_000, time_limit=20.0, **_):
    """Exact: A* over (location, visited-set) states with the MST heuristic."""
    return _exact(prob, "A* (optimal)", True, max_expansions, time_limit)


def optimal_ucs(prob, max_expansions=400_000, time_limit=20.0, **_):
    """Exact: Uniform-Cost Search over the same state space (no heuristic)."""
    return _exact(prob, "UCS (optimal)", False, max_expansions, time_limit)


def brute_force(prob):
    """Try all k! sequences (only for testing with small k)."""
    best = min(itertools.permutations(range(1, prob.k + 1)), key=prob.sequence_cost)
    return list(best), prob.sequence_cost(best)


# ====================================================================
#  Registry
# ====================================================================
ALGORITHMS = {
    "Nearest Neighbour": nearest_neighbour,
    "Hill Climbing": hill_climbing,
    "Random-Restart HC": random_restart_hill_climbing,
    "Simulated Annealing": simulated_annealing,
    "UCS (optimal)": optimal_ucs,
    "A* (optimal)": optimal_astar,
}
EXACT = ("UCS (optimal)", "A* (optimal)")
EXACT_MAX_K = {"UCS (optimal)": 12, "A* (optimal)": 20}


def optimise_order(prob, algorithm="Simulated Annealing", seed=None, **params):
    if algorithm not in ALGORITHMS:
        raise ValueError(f"unknown algorithm {algorithm!r}; choose from {list(ALGORITHMS)}")
    rng = random.Random(seed)
    return ALGORITHMS[algorithm](prob, rng=rng, **params)
