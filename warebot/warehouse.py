"""
warebot/warehouse.py
====================
The warehouse "world model" that all three AI modules share.

The warehouse floor is a 2-D grid of cells:

    '.'  FREE   normal floor              a move costs 1 time unit
    '~'  SLOW   congestion zone            a move costs 3 time units
                (human pickers, packing area)
    '#'  SHELF  storage rack / pallet      the robot cannot enter

A robot moves one cell Up, Right, Down or Left.  The cost of a move between
two neighbouring cells is max(cost(a), cost(b)), so travelling a -> b costs
exactly the same as b -> a (distances are symmetric).

Besides the Warehouse class this file contains layout generators
(realistic rack layout, maze, open floor) and an order generator.
"""
from __future__ import annotations

import random
from collections import deque

FREE, SHELF, SLOW = ".", "#", "~"
CELL_COST = {FREE: 1, SLOW: 3}
MOVES = (("Up", -1, 0), ("Right", 0, 1), ("Down", 1, 0), ("Left", 0, -1))

#  size name : (rack blocks, rack height, number of double racks)
SIZES = {
    "small": (3, 5, 10),    # 20 x 32 grid
    "medium": (5, 6, 17),   # 37 x 53 grid
    "large": (7, 7, 26),    # 58 x 80 grid
}
ZONES = {"small": 4, "medium": 6, "large": 8}   # picking zones used by Module 3
LAYOUT_KINDS = ("warehouse", "maze", "open")


class Warehouse:
    """A grid warehouse with a robot dock (depot) and a packing station."""

    def __init__(self, grid, depot, packing, name="Warehouse", size="small", kind="warehouse"):
        self.grid = [list(row) for row in grid]
        self.rows = len(self.grid)
        self.cols = len(self.grid[0]) if self.rows else 0
        self.depot = tuple(depot)
        self.packing = tuple(packing)
        self.name = name
        self.size = size
        self.kind = kind
        self._adjacency = None
        for label, cell in (("depot", self.depot), ("packing station", self.packing)):
            if not self.passable(cell):
                raise ValueError(f"The {label} {cell} must be on a free cell")

    # ------------------------------------------------------------ queries
    def in_bounds(self, cell):
        r, c = cell
        return 0 <= r < self.rows and 0 <= c < self.cols

    def passable(self, cell):
        return self.in_bounds(cell) and self.grid[cell[0]][cell[1]] != SHELF

    def cell_type(self, cell):
        return self.grid[cell[0]][cell[1]]

    def cell_cost(self, cell):
        return CELL_COST[self.grid[cell[0]][cell[1]]]

    def move_cost(self, a, b):
        """Cost of one move between neighbouring cells a and b (symmetric)."""
        return max(self.cell_cost(a), self.cell_cost(b))

    def neighbors(self, cell):
        """Successor function: list of (action, next_cell, step_cost)."""
        if self._adjacency is None:
            self._build_adjacency()
        return self._adjacency.get(tuple(cell), [])

    def _build_adjacency(self):
        adjacency = {}
        for r in range(self.rows):
            for c in range(self.cols):
                if self.grid[r][c] == SHELF:
                    continue
                here = (r, c)
                options = []
                for action, dr, dc in MOVES:
                    nxt = (r + dr, c + dc)
                    if self.passable(nxt):
                        options.append((action, nxt, self.move_cost(here, nxt)))
                adjacency[here] = options
        self._adjacency = adjacency

    def free_cells(self):
        return [(r, c) for r in range(self.rows) for c in range(self.cols)
                if self.grid[r][c] != SHELF]

    def pick_cells(self):
        """Aisle cells next to a rack: the places where items are picked from."""
        cells = []
        special = {self.depot, self.packing}
        for cell in self.free_cells():
            if cell in special:
                continue
            r, c = cell
            for _, dr, dc in MOVES:
                nb = (r + dr, c + dc)
                if self.in_bounds(nb) and self.grid[nb[0]][nb[1]] == SHELF:
                    cells.append(cell)
                    break
        return cells

    def zone_of(self, cell, n_zones=None):
        """Picking zone of a cell: the floor is split into vertical bands."""
        n_zones = n_zones or ZONES.get(self.size, 4)
        return min(n_zones - 1, cell[1] * n_zones // self.cols)

    def reachable_from(self, start):
        """All free cells that can be reached from start (BFS flood fill)."""
        start = tuple(start)
        if not self.passable(start):
            return set()
        seen = {start}
        queue = deque([start])
        while queue:
            cell = queue.popleft()
            for _, nxt, _ in self.neighbors(cell):
                if nxt not in seen:
                    seen.add(nxt)
                    queue.append(nxt)
        return seen

    def path_cost(self, path):
        return sum(self.move_cost(a, b) for a, b in zip(path, path[1:]))

    def is_valid_path(self, path, start, goal):
        """True if path is a contiguous walk over free cells from start to goal."""
        if not path or tuple(path[0]) != tuple(start) or tuple(path[-1]) != tuple(goal):
            return False
        for a, b in zip(path, path[1:]):
            if not self.passable(b) or abs(a[0] - b[0]) + abs(a[1] - b[1]) != 1:
                return False
        return self.passable(path[0])

    # ------------------------------------------------------------ editing
    def set_cell(self, cell, kind):
        if kind not in (FREE, SHELF, SLOW):
            raise ValueError("unknown cell type")
        if tuple(cell) in (self.depot, self.packing) and kind == SHELF:
            raise ValueError("cannot place a shelf on the depot or packing station")
        self.grid[cell[0]][cell[1]] = kind
        self._adjacency = None

    # ------------------------------------------------------------ conversion
    def to_strings(self):
        return ["".join(row) for row in self.grid]

    def to_dict(self):
        return {"name": self.name, "size": self.size, "kind": self.kind,
                "rows": self.rows, "cols": self.cols, "grid": self.to_strings(),
                "depot": list(self.depot), "packing": list(self.packing),
                "zones": ZONES.get(self.size, 4)}

    @classmethod
    def from_dict(cls, data):
        grid = data["grid"]
        rows = len(grid)
        if rows == 0 or any(len(row) != len(grid[0]) for row in grid):
            raise ValueError("grid rows must all have the same length")
        if any(ch not in (FREE, SHELF, SLOW) for row in grid for ch in row):
            raise ValueError("grid may only contain '.', '#' and '~'")
        return cls(grid, data["depot"], data["packing"], data.get("name", "Warehouse"),
                   data.get("size", "small"), data.get("kind", "warehouse"))

    @classmethod
    def from_strings(cls, lines, name="Custom map"):
        """Parse an ASCII map. 'D' = depot, 'P' = packing station (both free floor)."""
        grid, depot, packing = [], None, None
        for r, line in enumerate(lines):
            row = []
            for c, ch in enumerate(line):
                if ch == "D":
                    depot, ch = (r, c), FREE
                elif ch == "P":
                    packing, ch = (r, c), FREE
                row.append(ch)
            grid.append(row)
        if depot is None:
            raise ValueError("map needs a 'D' (depot)")
        return cls(grid, depot, packing or depot, name, kind="custom")

    def copy(self):
        return Warehouse(self.to_strings(), self.depot, self.packing, self.name, self.size, self.kind)

    def __repr__(self):
        return f"<Warehouse {self.name} {self.rows}x{self.cols}>"


# ====================================================================
#  Layout generators
# ====================================================================
def _fill_unreachable(grid, start):
    """Turn every free cell that cannot be reached from start into a shelf."""
    rows, cols = len(grid), len(grid[0])
    seen = {start}
    queue = deque([start])
    while queue:
        r, c = queue.popleft()
        for _, dr, dc in MOVES:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] != SHELF and (nr, nc) not in seen:
                seen.add((nr, nc))
                queue.append((nr, nc))
    for r in range(rows):
        for c in range(cols):
            if grid[r][c] != SHELF and (r, c) not in seen:
                grid[r][c] = SHELF


def _connected(grid, start, n_free):
    rows, cols = len(grid), len(grid[0])
    seen = {start}
    queue = deque([start])
    while queue:
        r, c = queue.popleft()
        for _, dr, dc in MOVES:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] != SHELF and (nr, nc) not in seen:
                seen.add((nr, nc))
                queue.append((nr, nc))
    return len(seen) == n_free


def generate_warehouse(size="small", seed=None, clutter=0.03):
    """Realistic layout: double racks, picking aisles, cross-aisles,
    a congested packing area, human-picker zones and a few stray pallets."""
    rng = random.Random(seed)
    blocks, block_h, racks = SIZES[size]
    rows = 2 + blocks * (block_h + 1)
    cols = 3 * racks + 2
    grid = [[FREE] * cols for _ in range(rows)]

    def is_rack_row(r):
        return r >= 2 and (r - 2) % (block_h + 1) != block_h

    for r in range(rows):
        if not is_rack_row(r):
            continue
        for c in range(1, cols - 1):
            if (c - 1) % 3 in (0, 1):
                grid[r][c] = SHELF

    # occasional gaps through a double rack (short-cuts between aisles)
    for b in range(blocks):
        top = 2 + b * (block_h + 1)
        for i in range(racks):
            if rng.random() < 0.18:
                r = top + rng.randrange(1, block_h - 1)
                c = 1 + 3 * i
                grid[r][c] = grid[r][c + 1] = FREE

    depot = (0, 1)
    packing = (0, cols - 2)
    # packing area: human packers -> congestion zone
    for r in range(2):
        for c in range(cols - 7, cols):
            grid[r][c] = SLOW
    # human picker / replenishment zones in a few picking aisles
    n_slow = {"small": 3, "medium": 6, "large": 10}[size]
    for _ in range(n_slow):
        b = rng.randrange(blocks)
        i = rng.randrange(racks)
        aisle_c = 3 + 3 * i
        top = 2 + b * (block_h + 1)
        for r in range(top, top + block_h):
            if grid[r][aisle_c] == FREE:
                grid[r][aisle_c] = SLOW
    # stray pallets in aisles (never disconnect the floor)
    candidates = [(r, c) for r in range(3, rows - 1) for c in range(1, cols - 1)
                  if grid[r][c] == FREE]
    rng.shuffle(candidates)
    n_free = sum(row.count(FREE) + row.count(SLOW) for row in grid)
    target = int(len(candidates) * clutter)
    placed = 0
    for (r, c) in candidates:
        if placed >= target:
            break
        grid[r][c] = SHELF
        if _connected(grid, depot, n_free - 1):
            n_free -= 1
            placed += 1
        else:
            grid[r][c] = FREE
    _fill_unreachable(grid, depot)
    return Warehouse(grid, depot, packing, f"Warehouse ({size}, seed {seed})", size, "warehouse")


def generate_maze(size="small", seed=None, loop_factor=0.10, slow_prob=0.06):
    """A maze of narrow corridors (recursive back-tracker) with some loops,
    so that several routes exist and uninformed/informed search differ."""
    rng = random.Random(seed)
    target_rows = 2 + SIZES[size][0] * (SIZES[size][1] + 1)
    target_cols = 3 * SIZES[size][2] + 2
    h, w = (target_rows - 1) // 2, (target_cols - 1) // 2
    rows, cols = 2 * h + 1, 2 * w + 1
    grid = [[SHELF] * cols for _ in range(rows)]
    start = (1, 1)
    grid[1][1] = FREE
    stack = [start]
    while stack:
        r, c = stack[-1]
        options = [(r + dr, c + dc, r + dr // 2, c + dc // 2)
                   for dr, dc in ((-2, 0), (0, 2), (2, 0), (0, -2))
                   if 0 < r + dr < rows - 1 and 0 < c + dc < cols - 1 and grid[r + dr][c + dc] == SHELF]
        if not options:
            stack.pop()
            continue
        nr, nc, wr, wc = rng.choice(options)
        grid[wr][wc] = FREE
        grid[nr][nc] = FREE
        stack.append((nr, nc))
    # knock out extra walls to create loops (multiple routes)
    for r in range(1, rows - 1):
        for c in range(1, cols - 1):
            if grid[r][c] == SHELF and (r % 2) != (c % 2) and rng.random() < loop_factor:
                grid[r][c] = FREE
    for r in range(rows):
        for c in range(cols):
            if grid[r][c] == FREE and rng.random() < slow_prob:
                grid[r][c] = SLOW
    depot, packing = (1, 1), (rows - 2, cols - 2)
    grid[1][1] = FREE
    grid[rows - 2][cols - 2] = FREE
    return Warehouse(grid, depot, packing, f"Maze ({size}, seed {seed})", size, "maze")


def generate_open(size="small", seed=None, density=0.22):
    """Open floor with randomly scattered obstacles and congestion patches."""
    rng = random.Random(seed)
    rows = 2 + SIZES[size][0] * (SIZES[size][1] + 1)
    cols = 3 * SIZES[size][2] + 2
    grid = [[SHELF if rng.random() < density else FREE for _ in range(cols)] for _ in range(rows)]
    for _ in range(max(2, rows * cols // 160)):
        h, w = rng.randint(2, 4), rng.randint(2, 6)
        r0, c0 = rng.randrange(rows - h), rng.randrange(cols - w)
        for r in range(r0, r0 + h):
            for c in range(c0, c0 + w):
                if grid[r][c] == FREE:
                    grid[r][c] = SLOW
    depot, packing = (0, 0), (rows - 1, cols - 1)
    for (r, c) in (depot, packing, (0, 1), (1, 0), (rows - 1, cols - 2), (rows - 2, cols - 1)):
        grid[r][c] = FREE
    _fill_unreachable(grid, depot)
    if grid[packing[0]][packing[1]] == SHELF:          # extremely unlikely
        return generate_open(size, (seed or 0) + 1, density)
    return Warehouse(grid, depot, packing, f"Open floor ({size}, seed {seed})", size, "open")


def generate_layout(kind="warehouse", size="small", seed=None):
    if kind == "warehouse":
        return generate_warehouse(size, seed)
    if kind == "maze":
        return generate_maze(size, seed)
    if kind == "open":
        return generate_open(size, seed)
    raise ValueError(f"unknown layout kind {kind!r}")


def random_order(warehouse, k, rng=None, zone=None, n_zones=None):
    """Sample k distinct pick locations (optionally all inside one picking zone)."""
    rng = rng or random.Random()
    cells = warehouse.pick_cells()
    if zone is not None:
        in_zone = [cell for cell in cells if warehouse.zone_of(cell, n_zones) == zone]
        if len(in_zone) >= k:
            cells = in_zone
    if k > len(cells):
        raise ValueError(f"only {len(cells)} pick locations available")
    return rng.sample(cells, k)
