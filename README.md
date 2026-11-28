# WareBot AI – intelligent planning for warehouse robots

A Python application that plans the work of order-picking robots in an e-commerce
warehouse. It uses AI algorithms from the *AI with Python* course on three
connected decisions:

| Module | Decision | Problem type | Algorithms implemented |
|---|---|---|---|
| 1. Path planning | How should a robot drive between two cells of the floor? | State-space search | BFS, DFS, Iterative Deepening, Uniform-Cost, Greedy Best-First, A* |
| 2. Order picking | In which order should it visit the shelves of one order? | Optimisation (TSP path) | Nearest Neighbour, Hill Climbing (2-opt), Random-Restart HC, Simulated Annealing, exact UCS and A* (MST heuristic) |
| 3. Robot scheduling | Which robot does which order, and when? | Constraint satisfaction | Backtracking, Backtracking + MRV + LCV, Forward Checking, MAC with AC-3, Min-Conflicts |

The layers feed each other: Module 2 uses A* from Module 1 to measure travel
distances, and Module 3 turns the optimised routes of Module 2 into order durations.

## Requirements

* Python 3.8 or newer – nothing else. The core program uses only the standard library.
* Optional: `pip install matplotlib` if you want `benchmark.py` to draw charts.

## Run it

```bash
python main.py              # starts the dashboard and opens it in your browser
python main.py --cli        # text-only demonstration in the terminal
python -m unittest discover -s tests -v    # 22 correctness tests
python benchmark.py         # full performance comparison -> results/
python benchmark.py --quick # the same in about 10 seconds
```

On Windows, use `py` instead of `python` if `python` is not recognised.

`main.py` starts a small web server on `http://127.0.0.1:8765/` (or the next free
port) and opens the page. All algorithms run in Python; the browser only draws the
results it receives. Press **Ctrl+C** in the terminal to stop the server.

## Using the dashboard

* **Generate floor** – choose a warehouse rack layout, a maze or an open floor,
  in three sizes. The seed makes every layout reproducible.
* **Path planning** – left-click sets the start, right-click (or Shift-click) sets
  the goal. *Animate search* shows the expanded states (blue) and the frontier
  (green) step by step; *Compare all six* runs every algorithm on the same task.
  The radio buttons turn clicks into an editor for racks and congestion zones.
* **Order picking** – create an order of *k* items and optimise the visiting
  sequence. The chart shows the current and best route cost while the method runs.
  Click a row of the results table to draw that method's route.
* **Robot scheduling** – create a shift of orders and solve it with any CSP solver.
  *Animate search* replays every assignment and backtrack on the Gantt chart, and
  the server re-checks every constraint of the final plan.
* **How it works** – the problem formulations, in short.

## Project structure

```
WareBot-AI/
├── main.py                 start here (dashboard or --cli)
├── benchmark.py            experiments for the report (CSV + charts in results/)
├── warebot/
│   ├── warehouse.py        grid world model, layout and order generators
│   ├── search.py           Module 1 – BFS, DFS, IDS, UCS, Greedy, A* (generic SearchProblem)
│   ├── picking.py          Module 2 – NN, hill climbing, random restarts, SA, exact UCS/A*
│   ├── scheduling.py       Module 3 – CSP model, AC-3, backtracking variants, min-conflicts
│   ├── server.py           standard-library HTTP server with a JSON API
│   └── cli.py              text demonstration
├── web/                    dashboard page (HTML, CSS, JavaScript – drawing only)
├── tests/test_warebot.py   unit tests
└── results/                benchmark output
```

## Problem formulations in brief

**Path planning.** State: the robot's cell. Actions: move up, right, down or left
into a non-rack cell. Step cost: 1, or 3 if the move touches a congestion zone.
Goal: the target cell. Heuristic: Manhattan distance (admissible and consistent).

**Order picking.** Local search works on complete visiting sequences with 2-opt
neighbours and minimises the total travel cost from the dock D through every pick
to the packing station P. Exact search works on states (current location, set of
visited picks) with the heuristic *nearest unvisited pick + MST of the unvisited
picks + cheapest link to P*.

**Robot scheduling.** Variables: orders. Domains: (robot, start slot). Unary
constraints: capacity, cold-store certification, time window, charging breaks.
Binary constraints: no robot does two orders at once, one robot per picking zone at
a time, precedence between replenishment and picking orders, same-customer orders
on the same robot.

## Results at a glance

See `results/summary.md` after running `python benchmark.py`, and the project
report for the full discussion. Main findings of the included run:

* A* always returned the optimal route and expanded 76–91 % fewer states than UCS
  on rack and open floors (33 % fewer in mazes). BFS and IDS return the fewest
  *moves* but ignore congestion costs; DFS routes cost 4.7–10.8 times the optimum on rack floors.
* On orders of 30 items, one hill climb stops about 4.6 % above the optimum,
  simulated annealing about 1.4 % and random-restart hill climbing about 0.2 %.
  Exact A* proves optimality for typical orders, but its run time still grows
  exponentially with the number of items.
* Plain backtracking solved only 1 of 24 shifts with 24 or more orders within
  50,000 assignments. MAC (AC-3) solved all 72 benchmark shifts without a
  single backtrack.

## Team

| Member | Roll number | Main responsibility |
|---|---|---|
| K V ACHUTHANANDA KUMAR | EC25B1092 | Module 1 – search algorithms, warehouse model |
| YUGAN JEEVA K E | EC25B1096 | Module 2 – local search and exact sequencing |
| V M R VIJAY RUPAG | EC25B1118 | Module 3 – CSP model and solvers |
| MUKESH NAIK | ME25B2006 | Dashboard, benchmarks, testing and report |

## Credits

Fonts in `web/fonts/` (Fira Sans and Anton) are used under the SIL Open Font
License; the licence texts are included next to the font files.
