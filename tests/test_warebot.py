"""
Correctness tests for WareBot AI.

Run from the project folder:   python -m unittest discover -s tests -v
"""
import itertools
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from warebot.warehouse import (LAYOUT_KINDS, Warehouse, generate_layout, random_order)  # noqa: E402
from warebot.search import (ALGORITHMS, GridPathProblem, find_path, uniform_cost_search)  # noqa: E402
from warebot.picking import (ALGORITHMS as PICKERS, PickSequenceProblem, PickingProblem,  # noqa: E402
                             brute_force, optimise_order, _two_opt_delta)
from warebot.scheduling import (SOLVERS, Order, Robot, ScheduleCSP, SchedulingInstance,  # noqa: E402
                                ac3, generate_instance, solve)


class TestWarehouse(unittest.TestCase):
    def test_every_layout_is_connected(self):
        for kind in LAYOUT_KINDS:
            for size in ("small", "medium"):
                wh = generate_layout(kind, size, seed=3)
                reach = wh.reachable_from(wh.depot)
                self.assertEqual(len(reach), len(wh.free_cells()), f"{kind}/{size} has unreachable cells")
                self.assertIn(wh.packing, reach)

    def test_move_costs_are_symmetric(self):
        wh = generate_layout("warehouse", "small", seed=1)
        for cell in wh.free_cells():
            for _, nxt, cost in wh.neighbors(cell):
                self.assertEqual(cost, wh.move_cost(nxt, cell))
                self.assertIn(cost, (1, 3))

    def test_round_trip(self):
        wh = generate_layout("maze", "small", seed=5)
        again = Warehouse.from_dict(wh.to_dict())
        self.assertEqual(again.to_strings(), wh.to_strings())
        self.assertEqual((again.depot, again.packing), (wh.depot, wh.packing))

    def test_ascii_map(self):
        wh = Warehouse.from_strings(["D..#", ".#..", "...P"])
        self.assertEqual(wh.depot, (0, 0))
        self.assertEqual(wh.packing, (2, 3))
        self.assertFalse(wh.passable((0, 3)))


class TestSearch(unittest.TestCase):
    def setUp(self):
        self.maps = [generate_layout(kind, "small", seed=11) for kind in LAYOUT_KINDS]

    def _pairs(self, wh, n=12, seed=0):
        rng = random.Random(seed)
        cells = wh.free_cells()
        return [tuple(rng.sample(cells, 2)) for _ in range(n)]

    def test_paths_are_valid_and_costs_correct(self):
        for wh in self.maps:
            for start, goal in self._pairs(wh):
                for name in ALGORITHMS:
                    res = find_path(wh, start, goal, name, max_expansions=2_000_000)
                    self.assertTrue(res.found, f"{name} failed on {wh.name}")
                    self.assertTrue(wh.is_valid_path(res.path, start, goal), name)
                    self.assertAlmostEqual(res.cost, wh.path_cost(res.path))
                    self.assertEqual(len(res.actions), res.steps)

    def test_optimal_algorithms_agree(self):
        for wh in self.maps:
            for start, goal in self._pairs(wh, seed=1):
                ucs = find_path(wh, start, goal, "UCS").cost
                for heuristic in ("manhattan", "euclidean", "zero"):
                    self.assertAlmostEqual(find_path(wh, start, goal, "A*", heuristic).cost, ucs)
                for name in ("BFS", "DFS", "IDS", "Greedy Best-First"):
                    self.assertGreaterEqual(find_path(wh, start, goal, name).cost, ucs - 1e-9)

    def test_bfs_and_ids_find_fewest_steps(self):
        for wh in self.maps:
            for start, goal in self._pairs(wh, n=6, seed=2):
                bfs = find_path(wh, start, goal, "BFS")
                ids = find_path(wh, start, goal, "IDS")
                self.assertEqual(bfs.steps, ids.steps)
                for name in ALGORITHMS:
                    self.assertGreaterEqual(find_path(wh, start, goal, name).steps, bfs.steps)

    def test_manhattan_is_admissible(self):
        wh = self.maps[0]
        for start, goal in self._pairs(wh, n=20, seed=4):
            problem = GridPathProblem(wh, start, goal)
            self.assertLessEqual(problem.h(start), uniform_cost_search(problem).cost)

    def test_astar_expands_fewer_states_than_ucs(self):
        wh = generate_layout("warehouse", "medium", seed=2)
        total = {"A*": 0, "UCS": 0}
        for start, goal in self._pairs(wh, n=15, seed=5):
            for name in total:
                total[name] += find_path(wh, start, goal, name).nodes_expanded
        self.assertLess(total["A*"], total["UCS"])

    def test_unreachable_goal(self):
        wh = Warehouse.from_strings(["D.#.", "..#.", "###P"])
        for name in ALGORITHMS:
            res = find_path(wh, wh.depot, wh.packing, name)
            self.assertEqual(res.status, "no path", name)

    def test_start_equals_goal(self):
        wh = self.maps[0]
        for name in ALGORITHMS:
            res = find_path(wh, wh.depot, wh.depot, name)
            self.assertTrue(res.found)
            self.assertEqual(res.cost, 0)


class TestPicking(unittest.TestCase):
    def setUp(self):
        self.wh = generate_layout("warehouse", "small", seed=7)

    def _problem(self, k, seed):
        return PickingProblem(self.wh, random_order(self.wh, k, random.Random(seed)))

    def test_exact_search_matches_brute_force(self):
        for seed in range(6):
            prob = self._problem(6, seed)
            _, best = brute_force(prob)
            for name in ("A* (optimal)", "UCS (optimal)"):
                res = optimise_order(prob, name)
                self.assertTrue(res.optimal)
                self.assertAlmostEqual(res.cost, best, msg=name)

    def test_every_method_returns_a_valid_sequence(self):
        prob = self._problem(9, 1)
        optimum = optimise_order(prob, "A* (optimal)").cost
        for name in PICKERS:
            res = optimise_order(prob, name, seed=3)
            self.assertTrue(prob.is_valid_order(res.order), name)
            self.assertAlmostEqual(res.cost, prob.sequence_cost(res.order))
            self.assertGreaterEqual(res.cost, optimum - 1e-9, name)
            route = prob.route(res.order)
            self.assertTrue(self.wh.is_valid_path(route, self.wh.depot, self.wh.packing))
            self.assertAlmostEqual(self.wh.path_cost(route), res.cost)
            for pick in prob.picks:
                self.assertIn(pick, route)

    def test_hill_climbing_stops_at_a_local_minimum(self):
        prob = self._problem(10, 2)
        res = optimise_order(prob, "Hill Climbing", seed=4)
        seq = [0] + res.order + [prob.END]
        for i, j in itertools.combinations(range(1, prob.k + 1), 2):
            self.assertGreaterEqual(_two_opt_delta(prob.D, seq, i, j), -1e-9)

    def test_annealing_improves_on_its_start(self):
        prob = self._problem(14, 3)
        res = optimise_order(prob, "Simulated Annealing", seed=5)
        self.assertLessEqual(res.cost, res.history[0][1])

    def test_mst_heuristic_is_admissible(self):
        prob = self._problem(7, 9)
        problem = PickSequenceProblem(prob)
        self.assertLessEqual(problem.h(problem.initial), brute_force(prob)[1] + 1e-9)

    def test_tiny_orders(self):
        for k in (1, 2):
            prob = self._problem(k, 0)
            for name in PICKERS:
                res = optimise_order(prob, name, seed=1)
                self.assertTrue(prob.is_valid_order(res.order))


class TestScheduling(unittest.TestCase):
    def test_generator_plants_a_valid_schedule(self):
        for difficulty in ("loose", "medium", "tight"):
            for seed in range(5):
                inst = generate_instance(16, 4, difficulty, seed=seed)
                self.assertEqual(ScheduleCSP(inst).violations(inst.planted), [])

    def test_all_solvers_return_valid_schedules(self):
        wh = generate_layout("warehouse", "small", seed=7)
        inst = generate_instance(12, 4, "medium", seed=2, warehouse=wh)
        for name in SOLVERS:
            res = solve(inst, name, seed=1)
            self.assertEqual(res.status, "solved", name)
            self.assertEqual(ScheduleCSP(inst).violations(res.assignment), [], name)

    def test_unsatisfiable_instance_is_detected(self):
        robots = [Robot("R1", 30)]
        orders = [Order("O1", 10, 1, 0, 1, 0), Order("O2", 10, 1, 0, 1, 1)]   # both need slot 0
        inst = SchedulingInstance(robots, orders, n_slots=3)
        for name in ("Backtracking", "BT + MRV + LCV", "Forward Checking", "MAC (AC-3)"):
            self.assertEqual(solve(inst, name).status, "unsatisfiable", name)
        self.assertNotEqual(solve(inst, "Min-Conflicts", seed=1, max_steps=200).status, "solved")

    def test_ac3_never_removes_a_solution_value(self):
        for seed in range(5):
            inst = generate_instance(18, 4, "tight", seed=seed)
            csp = ScheduleCSP(inst)
            domains = [list(d) for d in csp.domains]
            ok, _ = ac3(csp, domains, [(i, j) for i in range(csp.n) for j in csp.neighbors[i]], [])
            self.assertTrue(ok)
            for i, value in inst.planted.items():
                self.assertIn(tuple(value), domains[i])

    def test_instance_round_trip(self):
        wh = generate_layout("warehouse", "small", seed=1)
        inst = generate_instance(8, 3, "loose", seed=4, warehouse=wh)
        again = SchedulingInstance.from_dict(inst.to_dict(include_planted=True))
        self.assertEqual(ScheduleCSP(again).violations(again.planted), [])
        self.assertEqual(len(again.orders), 8)


if __name__ == "__main__":
    unittest.main()
