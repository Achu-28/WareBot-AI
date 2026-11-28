"""
warebot/search.py  -  MODULE 1: Path planning for a warehouse robot
===================================================================

Problem formulation (GridPathProblem)
-------------------------------------
  State          : the robot's position (row, col)
  Initial state  : the start cell (robot dock, or the robot's current cell)
  Goal state     : the target cell (a pick location or the packing station)
  Actions        : Up, Right, Down, Left - only into cells that are not racks
  Transition     : the robot moves one cell in the chosen direction
  Step cost      : 1 on normal floor, 3 if either cell is in a congestion zone
  Path cost      : sum of step costs (= travel time)
  Heuristic h(n) : Manhattan distance |r - r_goal| + |c - c_goal|
                   - admissible : every move changes r or c by 1 and costs >= 1
                   - consistent : h changes by at most 1 per move, cost >= 1

Algorithms (all GRAPH searches: a set of visited states avoids loops)
---------------------------------------------------------------------
  Uninformed : Breadth-First, Depth-First, Iterative Deepening, Uniform-Cost
  Informed   : Greedy Best-First (f = h),  A* (f = g + h)

Every algorithm only talks to the generic SearchProblem interface
(initial / is_goal / successors / h).  Because of that, the *same* A* and
UCS functions are reused in Module 2 on a completely different state space.
"""
from __future__ import annotations

import heapq
import itertools
import math
import time
from collections import deque
from dataclasses import dataclass, field


# ====================================================================
#  Problem interface
# ====================================================================
class SearchProblem:
    """Abstract search problem (state-space formulation)."""
    initial = None

    def is_goal(self, state):
        raise NotImplementedError

    def successors(self, state):
        """Return a list of (action, next_state, step_cost)."""
        raise NotImplementedError

    def h(self, state):
        """Heuristic estimate of the cost from state to the nearest goal."""
        return 0


HEURISTICS = ("manhattan", "euclidean", "zero")


class GridPathProblem(SearchProblem):
    """Move a robot from start to goal on the warehouse grid."""

    def __init__(self, warehouse, start, goal, heuristic="manhattan"):
        if heuristic not in HEURISTICS:
            raise ValueError(f"heuristic must be one of {HEURISTICS}")
        self.wh = warehouse
        self.initial = tuple(start)
        self.goal = tuple(goal)
        self.heuristic = heuristic
        for label, cell in (("start", self.initial), ("goal", self.goal)):
            if not warehouse.passable(cell):
                raise ValueError(f"{label} cell {cell} is blocked or outside the map")

    def is_goal(self, state):
        return state == self.goal

    def successors(self, state):
        return self.wh.neighbors(state)

    def h(self, state):
        dr = abs(state[0] - self.goal[0])
        dc = abs(state[1] - self.goal[1])
        if self.heuristic == "manhattan":
            return dr + dc
        if self.heuristic == "euclidean":
            return math.hypot(dr, dc)
        return 0


# ====================================================================
#  Search tree node and frontiers
# ====================================================================
class Node:
    """A node of the search tree: a state plus how we got there."""
    __slots__ = ("state", "parent", "action", "g", "depth")

    def __init__(self, state, parent=None, action=None, g=0.0, depth=0):
        self.state = state
        self.parent = parent
        self.action = action
        self.g = g            # path cost from the initial state
        self.depth = depth    # number of actions from the initial state

    def solution(self):
        """Follow parent links back to the root -> (list of states, list of actions)."""
        states, actions = [], []
        node = self
        while node is not None:
            states.append(node.state)
            if node.action is not None:
                actions.append(node.action)
            node = node.parent
        return states[::-1], actions[::-1]


class StackFrontier:
    """LIFO frontier (last in, first out) - used by DFS."""

    def __init__(self):
        self.nodes = []
        self.states = set()

    def add(self, node):
        self.nodes.append(node)
        self.states.add(node.state)

    def contains_state(self, state):
        return state in self.states

    def empty(self):
        return not self.nodes

    def remove(self):
        node = self.nodes.pop()
        self.states.discard(node.state)
        return node

    def __len__(self):
        return len(self.nodes)


class QueueFrontier(StackFrontier):
    """FIFO frontier (first in, first out) - used by BFS."""

    def __init__(self):
        self.nodes = deque()
        self.states = set()

    def remove(self):
        node = self.nodes.popleft()
        self.states.discard(node.state)
        return node


class PriorityFrontier:
    """Min-priority queue - used by UCS, Greedy Best-First and A*.
    Entries are (priority, tie_breaker, insertion_counter, node)."""

    def __init__(self):
        self.heap = []
        self.counter = itertools.count()

    def add(self, node, priority, tie=0):
        heapq.heappush(self.heap, (priority, tie, next(self.counter), node))

    def remove(self):
        return heapq.heappop(self.heap)[-1]

    def empty(self):
        return not self.heap

    def __len__(self):
        return len(self.heap)


# ====================================================================
#  Result object
# ====================================================================
@dataclass
class SearchResult:
    algorithm: str
    status: str                                    # "solved" | "no path" | "limit reached"
    path: list = field(default_factory=list)       # states from start to goal
    actions: list = field(default_factory=list)
    cost: float = math.inf
    nodes_expanded: int = 0                        # states taken off the frontier and expanded
    nodes_generated: int = 0                       # nodes added to the frontier
    max_frontier: int = 0                          # peak frontier size (memory use)
    time_ms: float = 0.0
    iterations: int = 0                            # IDS only: depth limits tried
    trace: list = field(default_factory=list)      # expansion order (for the GUI animation)

    @property
    def found(self):
        return self.status == "solved"

    @property
    def steps(self):
        return max(0, len(self.path) - 1)

    def summary(self):
        return {"algorithm": self.algorithm, "status": self.status,
                "cost": round(self.cost, 3) if self.found else None,
                "steps": self.steps if self.found else None,
                "nodes_expanded": self.nodes_expanded, "nodes_generated": self.nodes_generated,
                "max_frontier": self.max_frontier, "time_ms": round(self.time_ms, 3),
                "iterations": self.iterations}


class _Stats:
    __slots__ = ("expanded", "generated", "max_frontier", "iterations")

    def __init__(self):
        self.expanded = 0
        self.generated = 0
        self.max_frontier = 1
        self.iterations = 0


def _finish(name, status, stats, t0, trace, node=None):
    result = SearchResult(name, status, nodes_expanded=stats.expanded,
                          nodes_generated=stats.generated, max_frontier=stats.max_frontier,
                          iterations=stats.iterations, trace=trace if trace is not None else [])
    if node is not None:
        result.path, result.actions = node.solution()
        result.cost = node.g
    result.time_ms = (time.perf_counter() - t0) * 1000.0
    return result


# ====================================================================
#  Uninformed search
# ====================================================================
def breadth_first_search(problem, record_trace=False, max_expansions=None, time_limit=None):
    """BFS: expand the shallowest node first (FIFO queue).
    Complete; optimal in number of steps, NOT in cost when step costs differ."""
    return _bfs_or_dfs(problem, QueueFrontier(), "BFS", record_trace, max_expansions, time_limit)


def depth_first_search(problem, record_trace=False, max_expansions=None, time_limit=None):
    """DFS: expand the deepest node first (LIFO stack).
    Complete on finite graphs (graph search) but NOT optimal."""
    return _bfs_or_dfs(problem, StackFrontier(), "DFS", record_trace, max_expansions, time_limit)


def _over_limit(stats, t0, max_expansions, time_limit):
    """True when the expansion budget or the time budget (seconds) is used up."""
    if max_expansions and stats.expanded >= max_expansions:
        return True
    return bool(time_limit) and stats.expanded % 256 == 0 and time.perf_counter() - t0 > time_limit


def _bfs_or_dfs(problem, frontier, name, record_trace, max_expansions, time_limit):
    t0 = time.perf_counter()
    stats = _Stats()
    trace = [] if record_trace else None
    frontier.add(Node(problem.initial))
    stats.generated = 1
    explored = set()
    lifo = isinstance(frontier, StackFrontier) and not isinstance(frontier, QueueFrontier)

    while not frontier.empty():
        node = frontier.remove()
        if problem.is_goal(node.state):                       # goal test when removed
            return _finish(name, "solved", stats, t0, trace, node)
        explored.add(node.state)
        stats.expanded += 1
        if _over_limit(stats, t0, max_expansions, time_limit):
            return _finish(name, "limit reached", stats, t0, trace)
        successors = problem.successors(node.state)
        if lifo:            # push in reverse so the first listed action is tried first
            successors = list(reversed(successors))
        added = []
        for action, child, cost in successors:
            if child not in explored and not frontier.contains_state(child):
                frontier.add(Node(child, node, action, node.g + cost, node.depth + 1))
                stats.generated += 1
                added.append(child)
        stats.max_frontier = max(stats.max_frontier, len(frontier))
        if trace is not None:
            trace.append((node.state, added))
    return _finish(name, "no path", stats, t0, trace)


def iterative_deepening_search(problem, record_trace=False, max_expansions=None, time_limit=None,
                               max_depth=1_000_000):
    """IDS: run depth-limited DFS with limit 0, 1, 2, ... until the goal is found.
    Complete and step-optimal like BFS, but needs only DFS-like memory.
    Each iteration keeps a table best_depth[state] so a state is re-expanded
    only when it is reached by a SHORTER path (graph-search version of IDS)."""
    t0 = time.perf_counter()
    stats = _Stats()
    trace = [] if record_trace else None
    for limit in range(max_depth + 1):
        stats.iterations += 1
        if trace is not None:
            trace.append(("reset", limit))
        outcome, node = _depth_limited(problem, limit, stats, trace, max_expansions, time_limit, t0)
        if outcome == "found":
            return _finish("IDS", "solved", stats, t0, trace, node)
        if outcome == "limit":
            return _finish("IDS", "limit reached", stats, t0, trace)
        if outcome == "exhausted":          # whole space searched without hitting the limit
            return _finish("IDS", "no path", stats, t0, trace)
    return _finish("IDS", "limit reached", stats, t0, trace)


def _depth_limited(problem, limit, stats, trace, max_expansions, time_limit, t0):
    root = Node(problem.initial)
    stack = [root]
    best_depth = {root.state: 0}
    stats.generated += 1
    cutoff = False
    while stack:
        node = stack.pop()
        if node.depth > best_depth[node.state]:
            continue                        # out-of-date: state was later reached more shallowly
        if problem.is_goal(node.state):
            return "found", node
        if node.depth == limit:
            cutoff = True                   # cannot go deeper in this iteration
            continue
        stats.expanded += 1
        if _over_limit(stats, t0, max_expansions, time_limit):
            return "limit", None
        added = []
        for action, child, cost in reversed(problem.successors(node.state)):
            depth = node.depth + 1
            if best_depth.get(child, math.inf) <= depth:
                continue
            best_depth[child] = depth
            stack.append(Node(child, node, action, node.g + cost, depth))
            stats.generated += 1
            added.append(child)
        stats.max_frontier = max(stats.max_frontier, len(stack))
        if trace is not None:
            trace.append((node.state, added))
    return ("cutoff" if cutoff else "exhausted"), None


# ====================================================================
#  Best-first family: UCS, Greedy Best-First, A*
# ====================================================================
def uniform_cost_search(problem, record_trace=False, max_expansions=None, time_limit=None):
    """UCS: expand the node with the lowest path cost g(n). Complete and optimal."""
    return _best_first(problem, "UCS", "ucs", record_trace, max_expansions, time_limit)


def greedy_best_first_search(problem, record_trace=False, max_expansions=None, time_limit=None):
    """Greedy Best-First: expand the node that looks closest to the goal, f(n) = h(n).
    Usually very fast, but NOT optimal."""
    return _best_first(problem, "Greedy Best-First", "greedy", record_trace, max_expansions, time_limit)


def astar_search(problem, record_trace=False, max_expansions=None, time_limit=None):
    """A*: expand the node with the lowest f(n) = g(n) + h(n).
    Optimal when h is admissible (and, for graph search, consistent)."""
    return _best_first(problem, "A*", "astar", record_trace, max_expansions, time_limit)


def _priority(mode, g, h):
    if mode == "ucs":
        return g, 0
    if mode == "greedy":
        return h, 0
    return g + h, h        # A*: on equal f prefer the node closer to the goal


def _best_first(problem, name, mode, record_trace, max_expansions, time_limit):
    t0 = time.perf_counter()
    stats = _Stats()
    trace = [] if record_trace else None
    start = Node(problem.initial)
    frontier = PriorityFrontier()
    h0 = 0 if mode == "ucs" else problem.h(start.state)
    frontier.add(start, *_priority(mode, 0, h0))
    stats.generated = 1
    best_g = {start.state: 0}
    expanded = set()

    while not frontier.empty():
        node = frontier.remove()
        if node.state in expanded or node.g > best_g[node.state]:
            continue                        # stale queue entry: a cheaper path was found later
        if problem.is_goal(node.state):     # goal test on expansion -> guarantees optimality
            return _finish(name, "solved", stats, t0, trace, node)
        expanded.add(node.state)
        stats.expanded += 1
        if _over_limit(stats, t0, max_expansions, time_limit):
            return _finish(name, "limit reached", stats, t0, trace)
        added = []
        for action, child, cost in problem.successors(node.state):
            if child in expanded:
                continue
            g = node.g + cost
            if g < best_g.get(child, math.inf):
                best_g[child] = g
                h = 0 if mode == "ucs" else problem.h(child)
                frontier.add(Node(child, node, action, g, node.depth + 1), *_priority(mode, g, h))
                stats.generated += 1
                added.append(child)
        stats.max_frontier = max(stats.max_frontier, len(frontier))
        if trace is not None:
            trace.append((node.state, added))
    return _finish(name, "no path", stats, t0, trace)


# ====================================================================
#  Registry + convenience wrapper
# ====================================================================
ALGORITHMS = {
    "BFS": breadth_first_search,
    "DFS": depth_first_search,
    "IDS": iterative_deepening_search,
    "UCS": uniform_cost_search,
    "Greedy Best-First": greedy_best_first_search,
    "A*": astar_search,
}

ALGORITHM_INFO = {
    "BFS": {"family": "Uninformed", "frontier": "FIFO queue", "complete": "Yes",
            "optimal": "Steps only", "f": "-"},
    "DFS": {"family": "Uninformed", "frontier": "LIFO stack", "complete": "Yes (finite graph)",
            "optimal": "No", "f": "-"},
    "IDS": {"family": "Uninformed", "frontier": "Stack, depth limit", "complete": "Yes",
            "optimal": "Steps only", "f": "-"},
    "UCS": {"family": "Uninformed", "frontier": "Priority queue", "complete": "Yes",
            "optimal": "Yes", "f": "g(n)"},
    "Greedy Best-First": {"family": "Informed", "frontier": "Priority queue", "complete": "Yes (graph)",
                          "optimal": "No", "f": "h(n)"},
    "A*": {"family": "Informed", "frontier": "Priority queue", "complete": "Yes",
           "optimal": "Yes (admissible h)", "f": "g(n) + h(n)"},
}


def find_path(warehouse, start, goal, algorithm="A*", heuristic="manhattan", **options):
    """Plan a route on the warehouse grid with the chosen algorithm."""
    if algorithm not in ALGORITHMS:
        raise ValueError(f"unknown algorithm {algorithm!r}; choose from {list(ALGORITHMS)}")
    problem = GridPathProblem(warehouse, start, goal, heuristic)
    return ALGORITHMS[algorithm](problem, **options)
