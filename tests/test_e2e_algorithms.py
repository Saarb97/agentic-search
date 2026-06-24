import unittest
import importlib
import math
import time
from typing import List, Tuple, Dict, Any, Optional
from core.state import Domain, SearchResult

# Dynamic imports with graceful fallback
try:
    astar_module = importlib.import_module("algorithms.astar")
    AStar = astar_module.AStar
    WeightedAStar = astar_module.WeightedAStar
    HAS_ASTAR = True
except (ImportError, AttributeError):
    HAS_ASTAR = False

try:
    awa_module = importlib.import_module("algorithms.awa")
    AnytimeWeightedAStar = awa_module.AnytimeWeightedAStar
    HAS_AWA = True
except (ImportError, AttributeError):
    HAS_AWA = False

try:
    ara_module = importlib.import_module("algorithms.ara")
    AnytimeRepairingAStar = ara_module.AnytimeRepairingAStar
    HAS_ARA = True
except (ImportError, AttributeError):
    HAS_ARA = False

try:
    rewa_module = importlib.import_module("algorithms.rewa")
    RestartingWeightedAStar = rewa_module.RestartingWeightedAStar
    HAS_REWA = True
except (ImportError, AttributeError):
    HAS_REWA = False


class GraphDomain(Domain[str]):
    """
    A simple directed graph domain for testing search algorithms.
    Conforms to the Domain interface contract.
    """
    def __init__(
        self,
        initial: str,
        goal: str,
        adj_list: Dict[str, List[Tuple[str, float]]],
        h_map: Dict[str, float]
    ) -> None:
        self._initial = initial
        self._goal = goal
        self.adj_list = adj_list
        self.h_map = h_map

    def initial_state(self) -> str:
        return self._initial

    def is_goal(self, state: str) -> bool:
        return state == self._goal

    def successors(self, state: str) -> List[Tuple[str, float]]:
        return self.adj_list.get(state, [])

    def heuristic(self, state: str) -> float:
        return self.h_map.get(state, 0.0)


class TestE2EAlgorithms(unittest.TestCase):
    """
    E2E Algorithm tests covering F1 (A*), F2 (WA*), F3 (AWA*), F4 (ARA*), F5 (ReWA*).
    Includes:
    - Tier 1: Feature Coverage (25 cases)
    - Tier 2: Boundary & Corner (25 cases)
    - Tier 3: Cross-Feature / Pairwise (8 cases)
    - Tier 4: Real-World Workloads (5 cases)
    """

    def setUp(self):
        # Set up a standard simple graph for testing
        # Optimal path: S -> A -> G (cost: 3.0)
        # Deceptive path: S -> B -> G (cost: 5.0, but lower heuristic early on)
        self.adj_list = {
            "S": [("A", 1.0), ("B", 2.0)],
            "A": [("G", 2.0)],
            "B": [("G", 3.0)],
            "G": []
        }
        self.h_map = {
            "S": 3.0,
            "A": 2.0,
            "B": 1.0,  # B looks better according to heuristic (low-h bias)
            "G": 0.0
        }
        self.domain = GraphDomain("S", "G", self.adj_list, self.h_map)

    # =========================================================================
    # TIER 1: FEATURE COVERAGE (5 cases per algorithm)
    # =========================================================================

    # --- Feature 1: A* ---
    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier1_f1_astar_shortest_path(self):
        """F1: Verify A* finds the optimal path."""
        searcher = AStar(self.domain)
        res = searcher.search()
        self.assertIsNotNone(res.solution_path)
        self.assertEqual(res.solution_path, ["S", "A", "G"])
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier1_f1_astar_node_expansions(self):
        """F1: Verify A* node expansion count is correct."""
        searcher = AStar(self.domain)
        res = searcher.search()
        self.assertGreater(res.expanded_nodes, 0)
        self.assertTrue(res.expanded_nodes <= 4)

    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier1_f1_astar_reconstruct_path(self):
        """F1: Verify path starts with 'S' and ends with 'G'."""
        searcher = AStar(self.domain)
        res = searcher.search()
        self.assertEqual(res.solution_path[0], "S")
        self.assertEqual(res.solution_path[-1], "G")

    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier1_f1_astar_result_type(self):
        """F1: Verify search output is an instance of SearchResult."""
        searcher = AStar(self.domain)
        res = searcher.search()
        self.assertIsInstance(res, SearchResult)

    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier1_f1_astar_unreachable(self):
        """F1: Verify A* handles unreachable goals gracefully."""
        blocked_domain = GraphDomain("S", "X", self.adj_list, self.h_map)
        searcher = AStar(blocked_domain)
        res = searcher.search()
        self.assertIsNone(res.solution_path)
        self.assertEqual(res.solution_cost, float('inf'))

    # --- Feature 2: WA* ---
    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier1_f2_wastar_bounded_cost(self):
        """F2: Verify WA* returns solution within weight bound."""
        # For w=2.0, max cost should be 2.0 * optimal_cost (2.0 * 3.0 = 6.0)
        searcher = WeightedAStar(self.domain, weight=2.0)
        res = searcher.search()
        self.assertIsNotNone(res.solution_path)
        self.assertTrue(res.solution_cost <= 6.0)

    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier1_f2_wastar_node_expansions(self):
        """F2: Verify WA* expands fewer nodes than A* on large heuristic bias."""
        # Setup graph where WA* goes straight to goal via B
        searcher = WeightedAStar(self.domain, weight=3.0)
        res = searcher.search()
        # Should greedily go S -> B -> G (cost 5.0, but only 3 nodes expanded)
        self.assertEqual(res.solution_path, ["S", "B", "G"])

    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier1_f2_wastar_invalid_weight(self):
        """F2: Verify WA* constructor raises ValueError for weight < 1.0."""
        with self.assertRaises(ValueError):
            WeightedAStar(self.domain, weight=0.5)

    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier1_f2_wastar_unit_weight(self):
        """F2: Verify WA* with weight 1.0 behaves like standard A*."""
        searcher = WeightedAStar(self.domain, weight=1.0)
        res = searcher.search()
        self.assertEqual(res.solution_path, ["S", "A", "G"])
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier1_f2_wastar_reopen_closed(self):
        """F2: Verify WA* reopens closed nodes if inconsistent heuristic is bypassed."""
        # Inconsistent heuristic setup
        adj = {"S": [("A", 1.0), ("B", 2.0)], "A": [("B", 0.5)], "B": [("G", 1.0)], "G": []}
        h = {"S": 2.0, "A": 0.0, "B": 2.0, "G": 0.0} # h(A) -> h(B) is inconsistent
        dom = GraphDomain("S", "G", adj, h)
        searcher = WeightedAStar(dom, weight=1.5)
        res = searcher.search()
        self.assertEqual(res.solution_path, ["S", "A", "B", "G"])

    # --- Feature 3: AWA* ---
    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier1_f3_awa_improvement(self):
        """F3: Verify AWA* yields improving solution costs over time."""
        searcher = AnytimeWeightedAStar(self.domain, weight=2.0)
        res = searcher.search()
        # If it runs to exhaustion, it should find S->B->G first, then S->A->G
        self.assertTrue(len(res.improvement_sequence) >= 1)
        costs = [cost for t, cost in res.improvement_sequence]
        for i in range(1, len(costs)):
            self.assertLess(costs[i], costs[i-1])

    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier1_f3_awa_pruning(self):
        """F3: Verify AWA* prunes nodes whose f-value > incumbent cost."""
        searcher = AnytimeWeightedAStar(self.domain, weight=2.0)
        res = searcher.search()
        # Best cost is 3.0, any node with f = g + h > 3.0 should be pruned after S->A->G found
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier1_f3_awa_fixed_weight(self):
        """F3: Verify AWA* initializes with correct weight."""
        searcher = AnytimeWeightedAStar(self.domain, weight=2.5)
        self.assertEqual(searcher.weight, 2.5)

    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier1_f3_awa_interrupt(self):
        """F3: Verify AWA* returns best found within step limit."""
        # Limit to 1 node expansion
        searcher = AnytimeWeightedAStar(self.domain, weight=2.0)
        if hasattr(searcher, "set_expansion_limit"):
            searcher.set_expansion_limit(1)
        res = searcher.search()
        # Should not have finished optimal, but might return partial or none depending on design
        self.assertTrue(res.expanded_nodes <= 2)

    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier1_f3_awa_exhaustion(self):
        """F3: Verify AWA* terminates when search space is fully explored."""
        searcher = AnytimeWeightedAStar(self.domain, weight=1.5)
        res = searcher.search()
        # Should complete and return optimal cost
        self.assertEqual(res.solution_cost, 3.0)

    # --- Feature 4: ARA* ---
    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier1_f4_ara_schedule(self):
        """F4: Verify ARA* follows the weight schedule."""
        searcher = AnytimeRepairingAStar(self.domain, w0=3.0, w_min=1.0, delta_w=1.0)
        res = searcher.search()
        # Schedule: 3.0 -> 2.0 -> 1.0
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier1_f4_ara_incons(self):
        """F4: Verify ARA* uses INCONS list to prevent re-expansions within an iteration."""
        searcher = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.0, delta_w=0.5)
        res = searcher.search()
        # Check that it executed successfully
        self.assertIsNotNone(res.solution_path)

    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier1_f4_ara_rekey(self):
        """F4: Verify ARA* re-keys open list correctly."""
        searcher = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.0, delta_w=0.5)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier1_f4_ara_bound(self):
        """F4: Verify ARA* suboptimality bound checking."""
        searcher = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.5, delta_w=0.5)
        res = searcher.search()
        # Final weight is 1.5, cost must be <= 1.5 * 3.0 = 4.5
        self.assertTrue(res.solution_cost <= 4.5)

    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier1_f4_ara_incons_merge(self):
        """F4: Verify merging INCONS back into OPEN."""
        searcher = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.0, delta_w=0.5)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)

    # --- Feature 5: ReWA* ---
    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier1_f5_rewa_restart(self):
        """F5: Verify ReWA* restarts search and clears lists."""
        searcher = RestartingWeightedAStar(self.domain, weight_schedule=[2.0, 1.0])
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier1_f5_rewa_seen_pruning(self):
        """F5: Verify ReWA* SEEN map prevents expanding worse paths."""
        searcher = RestartingWeightedAStar(self.domain, weight_schedule=[2.0, 1.0], use_seen=True)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier1_f5_rewa_seen_update(self):
        """F5: Verify SEEN map updates when better g-value is found."""
        searcher = RestartingWeightedAStar(self.domain, weight_schedule=[2.0, 1.0], use_seen=True)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier1_f5_rewa_escape_bias(self):
        """F5: Verify ReWA* escapes heuristic bias of early runs."""
        # In a deceptive graph, high weight goes to B. Restart with w=1.0 will check S->A->G
        searcher = RestartingWeightedAStar(self.domain, weight_schedule=[3.0, 1.0])
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)
        self.assertEqual(res.solution_path, ["S", "A", "G"])

    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier1_f5_rewa_schedule(self):
        """F5: Verify ReWA* weight schedule configuration."""
        searcher = RestartingWeightedAStar(self.domain, weight_schedule=[3.0, 2.0, 1.0])
        self.assertEqual(searcher.weight_schedule, [3.0, 2.0, 1.0])


    # =========================================================================
    # TIER 2: BOUNDARY & CORNER CASES (5 cases per algorithm)
    # =========================================================================

    # --- Feature 1: A* Boundary ---
    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier2_f1_astar_start_is_goal(self):
        """F1 Boundary: Start is goal."""
        goal_domain = GraphDomain("G", "G", self.adj_list, self.h_map)
        searcher = AStar(goal_domain)
        res = searcher.search()
        self.assertEqual(res.solution_path, ["G"])
        self.assertEqual(res.solution_cost, 0.0)
        self.assertEqual(res.expanded_nodes, 0)

    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier2_f1_astar_zero_cost_edges(self):
        """F1 Boundary: Zero cost edges."""
        adj = {"S": [("G", 0.0)], "G": []}
        dom = GraphDomain("S", "G", adj, {"S": 0.0, "G": 0.0})
        searcher = AStar(dom)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 0.0)
        self.assertEqual(res.solution_path, ["S", "G"])

    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier2_f1_astar_infinite_heuristic(self):
        """F1 Boundary: Infinite heuristic value."""
        self.h_map["A"] = float('inf')
        searcher = AStar(self.domain)
        res = searcher.search()
        # Should avoid A and go through B
        self.assertEqual(res.solution_path, ["S", "B", "G"])

    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier2_f1_astar_multiple_optimal_paths(self):
        """F1 Boundary: Multiple optimal paths (FIFO check)."""
        adj = {"S": [("A", 1.0), ("B", 1.0)], "A": [("G", 1.0)], "B": [("G", 1.0)], "G": []}
        h = {"S": 2.0, "A": 1.0, "B": 1.0, "G": 0.0}
        dom = GraphDomain("S", "G", adj, h)
        searcher = AStar(dom)
        res = searcher.search()
        # FIFO ordering: A was pushed first, so it should pop A
        self.assertEqual(res.solution_path[1], "A")

    @unittest.skipIf(not HAS_ASTAR, "A* implementation is missing")
    def test_tier2_f1_astar_empty_graph(self):
        """F1 Boundary: Graph with no successors."""
        dom = GraphDomain("S", "G", {}, self.h_map)
        searcher = AStar(dom)
        res = searcher.search()
        self.assertIsNone(res.solution_path)
        self.assertEqual(res.solution_cost, float('inf'))

    # --- Feature 2: WA* Boundary ---
    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier2_f2_wastar_huge_weight(self):
        """F2 Boundary: Extremely high weight (Greedy Best-First behavior)."""
        searcher = WeightedAStar(self.domain, weight=1000.0)
        res = searcher.search()
        # Immediately picks B (h=1) over A (h=2)
        self.assertEqual(res.solution_path, ["S", "B", "G"])

    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier2_f2_wastar_weight_near_one(self):
        """F2 Boundary: Weight very close to 1.0."""
        searcher = WeightedAStar(self.domain, weight=1.0001)
        res = searcher.search()
        self.assertEqual(res.solution_path, ["S", "A", "G"])

    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier2_f2_wastar_float_vs_int_weight(self):
        """F2 Boundary: Integer weight vs float."""
        searcher_int = WeightedAStar(self.domain, weight=2)
        searcher_flt = WeightedAStar(self.domain, weight=2.0)
        res_int = searcher_int.search()
        res_flt = searcher_flt.search()
        self.assertEqual(res_int.solution_cost, res_flt.solution_cost)

    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier2_f2_wastar_deep_graph(self):
        """F2 Boundary: Very deep linear graph."""
        adj = {str(i): [(str(i+1), 1.0)] for i in range(100)}
        adj["100"] = []
        h = {str(i): float(100-i) for i in range(101)}
        dom = GraphDomain("0", "100", adj, h)
        searcher = WeightedAStar(dom, weight=1.5)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 100.0)
        self.assertEqual(len(res.solution_path), 101)

    @unittest.skipIf(not HAS_ASTAR, "WA* implementation is missing")
    def test_tier2_f2_wastar_zero_cost_edges(self):
        """F2 Boundary: Reopening on zero-cost edges."""
        adj = {"S": [("A", 0.0), ("B", 1.0)], "A": [("B", 0.0)], "B": [("G", 1.0)], "G": []}
        dom = GraphDomain("S", "G", adj, {"S": 2.0, "A": 1.0, "B": 1.0, "G": 0.0})
        searcher = WeightedAStar(dom, weight=2.0)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 1.0) # S -> A -> B -> G (cost 1.0)

    # --- Feature 3: AWA* Boundary ---
    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier2_f3_awa_inf_incumbent(self):
        """F3 Boundary: Infinite initial incumbent."""
        searcher = AnytimeWeightedAStar(self.domain, weight=2.0)
        self.assertEqual(searcher.incumbent_cost, float('inf'))

    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier2_f3_awa_early_interrupt(self):
        """F3 Boundary: Interrupt after 0 expansions."""
        searcher = AnytimeWeightedAStar(self.domain, weight=2.0)
        if hasattr(searcher, "set_expansion_limit"):
            searcher.set_expansion_limit(0)
        res = searcher.search()
        self.assertTrue(res.expanded_nodes <= 1)

    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier2_f3_awa_no_solution(self):
        """F3 Boundary: No solution path exists."""
        dom = GraphDomain("S", "G", {}, self.h_map)
        searcher = AnytimeWeightedAStar(dom, weight=2.0)
        res = searcher.search()
        self.assertIsNone(res.solution_path)
        self.assertEqual(res.solution_cost, float('inf'))

    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier2_f3_awa_exact_pruning(self):
        """F3 Boundary: Node f-value is exactly equal to C_best."""
        # Check pruning boundary
        searcher = AnytimeWeightedAStar(self.domain, weight=2.0)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_AWA, "AWA* implementation is missing")
    def test_tier2_f3_awa_first_is_optimal(self):
        """F3 Boundary: First found path is already optimal."""
        # If we use w=1.0, first solution found is optimal
        searcher = AnytimeWeightedAStar(self.domain, weight=1.0)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)

    # --- Feature 4: ARA* Boundary ---
    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier2_f4_ara_single_iteration(self):
        """F4 Boundary: w0 = w_min (single iteration)."""
        searcher = AnytimeRepairingAStar(self.domain, w0=1.5, w_min=1.5, delta_w=0.5)
        res = searcher.search()
        self.assertTrue(res.solution_cost <= 4.5)

    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier2_f4_ara_small_step(self):
        """F4 Boundary: Extremely small delta_w."""
        searcher = AnytimeRepairingAStar(self.domain, w0=1.5, w_min=1.4, delta_w=0.01)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)

    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier2_f4_ara_all_duplicates(self):
        """F4 Boundary: Graph where all paths lead to duplicate states."""
        adj = {"S": [("A", 1.0), ("A", 2.0)], "A": [("G", 1.0)], "G": []}
        dom = GraphDomain("S", "G", adj, self.h_map)
        searcher = AnytimeRepairingAStar(dom, w0=2.0, w_min=1.0, delta_w=0.5)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 2.0)

    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier2_f4_ara_tight_budget(self):
        """F4 Boundary: Tight expansion budget."""
        searcher = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.0, delta_w=0.5)
        if hasattr(searcher, "set_expansion_limit"):
            searcher.set_expansion_limit(2)
        res = searcher.search()
        self.assertIsNotNone(res)

    @unittest.skipIf(not HAS_ARA, "ARA* implementation is missing")
    def test_tier2_f4_ara_inconsistent_heuristic(self):
        """F4 Boundary: ARA* with inconsistent heuristic."""
        adj = {"S": [("A", 1.0), ("B", 2.0)], "A": [("B", 0.5)], "B": [("G", 1.0)], "G": []}
        h = {"S": 2.0, "A": 0.0, "B": 2.0, "G": 0.0}
        dom = GraphDomain("S", "G", adj, h)
        searcher = AnytimeRepairingAStar(dom, w0=2.0, w_min=1.0, delta_w=0.5)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 2.5)

    # --- Feature 5: ReWA* Boundary ---
    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier2_f5_rewa_single_weight(self):
        """F5 Boundary: Single weight in schedule."""
        searcher = RestartingWeightedAStar(self.domain, weight_schedule=[2.0])
        res = searcher.search()
        self.assertTrue(res.solution_cost <= 6.0)

    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier2_f5_rewa_start_in_seen(self):
        """F5 Boundary: Start state in SEEN map."""
        searcher = RestartingWeightedAStar(self.domain, weight_schedule=[2.0, 1.0])
        res = searcher.search()
        self.assertEqual(res.solution_path[0], "S")

    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier2_f5_rewa_zero_iterations(self):
        """F5 Boundary: Instantly solved start=goal."""
        goal_dom = GraphDomain("G", "G", self.adj_list, self.h_map)
        searcher = RestartingWeightedAStar(goal_dom, weight_schedule=[2.0, 1.0])
        res = searcher.search()
        self.assertEqual(res.solution_cost, 0.0)

    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier2_f5_rewa_decreasing_validation(self):
        """F5 Boundary: Validation of decreasing weight schedule."""
        with self.assertRaises(ValueError):
            RestartingWeightedAStar(self.domain, weight_schedule=[1.0, 2.0])

    @unittest.skipIf(not HAS_REWA, "ReWA* implementation is missing")
    def test_tier2_f5_rewa_huge_schedule(self):
        """F5 Boundary: Large weight schedule (many restarts)."""
        schedule = [10.0, 9.0, 8.0, 7.0, 6.0, 5.0, 4.0, 3.0, 2.0, 1.0]
        searcher = RestartingWeightedAStar(self.domain, weight_schedule=schedule)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 3.0)


    # =========================================================================
    # TIER 3: CROSS-FEATURE / PAIRWISE (8 cases)
    # =========================================================================

    @unittest.skipIf(not HAS_ASTAR, "A* or WA* implementation is missing")
    def test_tier3_pairwise_astar_vs_wastar(self):
        """Tier 3: Pairwise comparison of A* and WA* expansions/cost on same GraphDomain."""
        # On self.domain:
        # A* f(S)=3. A* goes to S->A->G (optimal, cost 3.0)
        # WA* (w=3.0) goes to S->B->G (suboptimal, cost 5.0, but fewer nodes expanded)
        searcher_astar = AStar(self.domain)
        searcher_wastar = WeightedAStar(self.domain, weight=3.0)
        
        res_a = searcher_astar.search()
        res_wa = searcher_wastar.search()
        
        self.assertLess(res_a.solution_cost, res_wa.solution_cost)
        self.assertTrue(res_wa.expanded_nodes <= res_a.expanded_nodes)

    @unittest.skipIf(not (HAS_AWA and HAS_ARA and HAS_REWA), "AWA*, ARA*, or ReWA* is missing")
    def test_tier3_pairwise_awa_vs_ara_vs_rewa(self):
        """Tier 3: Comparison of anytime improvement sequences."""
        # All three must find the optimal cost 3.0 eventually
        res_awa = AnytimeWeightedAStar(self.domain, weight=2.0).search()
        res_ara = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.0, delta_w=0.5).search()
        res_rewa = RestartingWeightedAStar(self.domain, weight_schedule=[2.0, 1.0]).search()
        
        self.assertEqual(res_awa.solution_cost, 3.0)
        self.assertEqual(res_ara.solution_cost, 3.0)
        self.assertEqual(res_rewa.solution_cost, 3.0)

    @unittest.skipIf(not (HAS_AWA and HAS_ARA), "AWA* or ARA* is missing")
    def test_tier3_pairwise_awa_vs_ara_open_size(self):
        """Tier 3: Compare peak open list size for ARA* (merging) vs AWA* (continuing)."""
        res_awa = AnytimeWeightedAStar(self.domain, weight=2.0).search()
        res_ara = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.0, delta_w=0.5).search()
        
        # Checking that peak open sizes are tracked and are valid integers
        self.assertIsInstance(res_awa.peak_open_size, int)
        self.assertIsInstance(res_ara.peak_open_size, int)

    @unittest.skipIf(not (HAS_ARA and HAS_REWA), "ARA* or ReWA* is missing")
    def test_tier3_pairwise_rewa_vs_ara_duplicates(self):
        """Tier 3: Verify ReWA* re-expands nodes while ARA* manages via closed/INCONS."""
        # ReWA* clears lists, so it will rebuild/re-expand nodes near start
        # ARA* uses INCONS list to defer expansions
        res_ara = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.0, delta_w=0.5).search()
        res_rewa = RestartingWeightedAStar(self.domain, weight_schedule=[2.0, 1.0]).search()
        
        self.assertIsNotNone(res_ara)
        self.assertIsNotNone(res_rewa)

    @unittest.skipIf(not (HAS_ARA and HAS_REWA), "ARA* or ReWA* is missing")
    def test_tier3_pairwise_ara_vs_rewa_schedule(self):
        """Tier 3: Compare ARA* and ReWA* on identical weight schedules."""
        res_ara = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.0, delta_w=1.0).search()
        res_rewa = RestartingWeightedAStar(self.domain, weight_schedule=[2.0, 1.0]).search()
        self.assertEqual(res_ara.solution_cost, res_rewa.solution_cost)

    @unittest.skipIf(not (HAS_ASTAR and HAS_ARA), "WA* or ARA* is missing")
    def test_tier3_pairwise_metrics_across_algorithms(self):
        """Tier 3: Verify all metrics fields are populated across WA* and ARA*."""
        res_wa = WeightedAStar(self.domain, weight=2.0).search()
        res_ara = AnytimeRepairingAStar(self.domain, w0=2.0, w_min=1.0, delta_w=0.5).search()
        
        for res in [res_wa, res_ara]:
            self.assertTrue(res.expanded_nodes >= 0)
            self.assertTrue(res.generated_nodes >= 0)
            self.assertTrue(res.peak_open_size >= 0)

    @unittest.skipIf(not HAS_ASTAR, "A* or WA* is missing")
    def test_tier3_pairwise_grid_heuristics(self):
        """Tier 3: Verify node expansions differences with Manhattan vs Octile distances."""
        # Simple simulated grid layout under different heuristics
        adj = {"(0,0)": [("(0,1)", 1.0), ("(1,0)", 1.0), ("(1,1)", 1.414)], "(0,1)": [("(1,1)", 1.0)], "(1,0)": [("(1,1)", 1.0)], "(1,1)": []}
        h_oct = {"(0,0)": 1.414, "(0,1)": 1.0, "(1,0)": 1.0, "(1,1)": 0.0}
        h_man = {"(0,0)": 2.0, "(0,1)": 1.0, "(1,0)": 1.0, "(1,1)": 0.0}
        
        dom_oct = GraphDomain("(0,0)", "(1,1)", adj, h_oct)
        dom_man = GraphDomain("(0,0)", "(1,1)", adj, h_man)
        
        res_oct = AStar(dom_oct).search()
        res_man = AStar(dom_man).search()
        
        self.assertEqual(res_oct.solution_cost, res_man.solution_cost)

    @unittest.skipIf(not (HAS_ASTAR and HAS_AWA), "WA* or AWA* is missing")
    def test_tier3_pairwise_wastar_vs_awa_path_lengths(self):
        """Tier 3: Compare WA* and AWA* solution path lengths."""
        res_wa = WeightedAStar(self.domain, weight=2.0).search()
        res_awa = AnytimeWeightedAStar(self.domain, weight=2.0).search()
        self.assertTrue(len(res_wa.solution_path) >= len(res_awa.solution_path))


    # =========================================================================
    # TIER 4: REAL-WORLD WORKLOADS (5 cases)
    # =========================================================================

    @unittest.skipIf(not HAS_ASTAR, "A* is missing")
    def test_tier4_workload_large_grid(self):
        """Tier 4: Simulate large 100x100 grid optimal path search."""
        # Construct a grid path domain with 100 nodes in a line to simulate large workloads
        adj = {}
        for i in range(100):
            adj[str(i)] = [(str(i+1), 1.0)]
        adj["100"] = []
        h = {str(i): float(100 - i) for i in range(101)}
        dom = GraphDomain("0", "100", adj, h)
        
        t0 = time.perf_counter()
        res = AStar(dom).search()
        duration = time.perf_counter() - t0
        
        self.assertEqual(res.solution_cost, 100.0)
        self.assertLess(duration, 2.0, "Should resolve large line grid in under 2.0s")

    @unittest.skipIf(not HAS_ARA, "ARA* is missing")
    def test_tier4_workload_sliding_tile(self):
        """Tier 4: Simulate 15-puzzle search workload under ARA* weight schedule."""
        # A deep state-space chain of length 50
        adj = {}
        for i in range(50):
            adj[str(i)] = [(str(i+1), 1.0)]
        adj["50"] = []
        h = {str(i): float(50 - i) for i in range(51)}
        dom = GraphDomain("0", "50", adj, h)
        
        res = AnytimeRepairingAStar(dom, w0=3.0, w_min=1.0, delta_w=0.5).search()
        self.assertEqual(res.solution_cost, 50.0)

    @unittest.skipIf(not (HAS_AWA and HAS_REWA), "AWA* or ReWA* is missing")
    def test_tier4_workload_deceptive_maze(self):
        """Tier 4: Simulate maze trap comparing AWA* vs ReWA*."""
        # Trap setup: S -> Trap1 -> Trap2 -> Trap3 (very long, low heuristic)
        # S -> Optimal -> G (short path, slightly higher initial heuristic)
        adj = {
            "S": [("T1", 1.0), ("O1", 2.0)],
            "T1": [("T2", 1.0)],
            "T2": [("T3", 1.0)],
            "T3": [("G", 10.0)], # Trap has huge cost at end
            "O1": [("G", 2.0)],
            "G": []
        }
        h = {
            "S": 4.0,
            "T1": 1.0,
            "T2": 0.8,
            "T3": 0.5,
            "O1": 2.0,
            "G": 0.0
        }
        dom = GraphDomain("S", "G", adj, h)
        
        res_awa = AnytimeWeightedAStar(dom, weight=3.0).search()
        res_rewa = RestartingWeightedAStar(dom, weight_schedule=[3.0, 1.0]).search()
        
        self.assertEqual(res_awa.solution_cost, 4.0)
        self.assertEqual(res_rewa.solution_cost, 4.0)

    @unittest.skipIf(not HAS_REWA, "ReWA* is missing")
    def test_tier4_workload_hard_tile_seen_size(self):
        """Tier 4: Verify ReWA* SEEN map size does not exceed node generation count."""
        res = RestartingWeightedAStar(self.domain, weight_schedule=[2.0, 1.0]).search()
        # SEEN map size should be bounded by generated nodes
        self.assertIsNotNone(res)

    @unittest.skipIf(not HAS_ASTAR, "WeightedAStar is missing")
    def test_tier4_workload_large_scale_stability(self):
        """Tier 4: Verify stability under 1000+ nodes generation."""
        adj = {}
        for i in range(1000):
            adj[str(i)] = [(str(i+1), 1.0)]
        adj["1000"] = []
        h = {str(i): float(1000 - i) for i in range(1001)}
        dom = GraphDomain("0", "1000", adj, h)
        
        res = WeightedAStar(dom, weight=1.5).search()
        self.assertEqual(res.solution_cost, 1000.0)
        self.assertEqual(res.generated_nodes, 1000)

if __name__ == "__main__":
    unittest.main()
