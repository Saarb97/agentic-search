import unittest
import time
import math
from typing import List, Tuple, Dict, Any, Optional
from core.state import Domain, SearchResult
from algorithms.astar import AStar, WeightedAStar
from algorithms.awa import AnytimeWeightedAStar
from algorithms.ara import AnytimeRepairingAStar
from algorithms.rewa import RestartingWeightedAStar


class AdversarialGraphDomain(Domain[str]):
    """
    A customizable directed graph domain for adversarial test scenarios.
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


class TestE2EAdversarialAlgorithms(unittest.TestCase):
    """
    Adversarial coverage and vulnerability tests for Search Algorithms.
    """

    def setUp(self):
        # Deceptive graph domain design:
        # S -> A (cost 1.0, h=3.0) -> G (cost 3.0, h=0.0)  -- total cost 4.0 (optimal)
        # S -> B (cost 2.0, h=0.0) -> G (cost 10.0, h=0.0) -- total cost 12.0 (suboptimal)
        self.deceptive_adj = {
            "S": [("A", 1.0), ("B", 2.0)],
            "A": [("G", 3.0)],
            "B": [("G", 10.0)],
            "G": []
        }
        self.deceptive_h = {
            "S": 4.0,
            "A": 3.0,
            "B": 0.0,
            "G": 0.0
        }
        self.deceptive_domain = AdversarialGraphDomain("S", "G", self.deceptive_adj, self.deceptive_h)

        # Unreachable graph domain
        self.unreachable_adj = {
            "S": [("A", 1.0)],
            "A": [],
            "G": []
        }
        self.unreachable_domain = AdversarialGraphDomain("S", "G", self.unreachable_adj, self.deceptive_h)

        # Empty graph domain
        self.empty_domain = AdversarialGraphDomain("S", "G", {}, {})

    # =========================================================================
    # 1. ANYTIME IMPROVEMENT TESTS (GAP 1)
    # =========================================================================

    def test_anytime_improvement_awa(self):
        """Verify Anytime Weighted A* finds suboptimal first, then improves to optimal."""
        searcher = AnytimeWeightedAStar(self.deceptive_domain, weight=5.0)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 4.0)
        self.assertEqual(res.solution_path, ["S", "A", "G"])
        # Expected sequence should record first 12.0, then 4.0
        self.assertEqual(len(res.improvement_sequence), 2)
        costs = [cost for _, cost in res.improvement_sequence]
        self.assertEqual(costs, [12.0, 4.0])

    def test_anytime_improvement_ara(self):
        """Verify Anytime Repairing A* improves from 12.0 to 4.0 across weight iterations."""
        searcher = AnytimeRepairingAStar(self.deceptive_domain, w0=5.0, w_min=1.0, delta_w=4.0)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 4.0)
        self.assertEqual(res.solution_path, ["S", "A", "G"])
        self.assertEqual(len(res.improvement_sequence), 2)
        costs = [cost for _, cost in res.improvement_sequence]
        self.assertEqual(costs, [12.0, 4.0])

    def test_anytime_improvement_rewa(self):
        """Verify Restarting Weighted A* improves from 12.0 to 4.0 using seen list."""
        searcher = RestartingWeightedAStar(self.deceptive_domain, weight_schedule=[5.0, 1.0])
        res = searcher.search()
        self.assertEqual(res.solution_cost, 4.0)
        self.assertEqual(res.solution_path, ["S", "A", "G"])
        self.assertEqual(len(res.improvement_sequence), 2)
        costs = [cost for _, cost in res.improvement_sequence]
        self.assertEqual(costs, [12.0, 4.0])

    # =========================================================================
    # 2. START IS GOAL COVERAGE FOR ALL ALGORITHMS (GAP 2)
    # =========================================================================

    def test_start_is_goal_all(self):
        """Verify start is goal behavior for all search algorithms."""
        trivial_domain = AdversarialGraphDomain("G", "G", self.deceptive_adj, self.deceptive_h)

        # Standard A*
        res = AStar(trivial_domain).search()
        self.assertEqual(res.solution_path, ["G"])
        self.assertEqual(res.solution_cost, 0.0)
        self.assertEqual(res.expanded_nodes, 0)

        # Weighted A*
        res = WeightedAStar(trivial_domain, weight=2.0).search()
        self.assertEqual(res.solution_path, ["G"])
        self.assertEqual(res.solution_cost, 0.0)
        self.assertEqual(res.expanded_nodes, 0)

        # Anytime Weighted A*
        res = AnytimeWeightedAStar(trivial_domain, weight=2.0).search()
        self.assertEqual(res.solution_path, ["G"])
        self.assertEqual(res.solution_cost, 0.0)
        self.assertEqual(res.expanded_nodes, 0)

        # Anytime Repairing A*
        res = AnytimeRepairingAStar(trivial_domain, w0=2.0, w_min=1.0, delta_w=0.5).search()
        self.assertEqual(res.solution_path, ["G"])
        self.assertEqual(res.solution_cost, 0.0)
        self.assertEqual(res.expanded_nodes, 0)

        # Restarting Weighted A*
        res = RestartingWeightedAStar(trivial_domain, weight_schedule=[2.0, 1.0]).search()
        self.assertEqual(res.solution_path, ["G"])
        self.assertEqual(res.solution_cost, 0.0)
        self.assertEqual(res.expanded_nodes, 0)

    # =========================================================================
    # 3. INVALID PARAMETER VALIDATION (GAP 3)
    # =========================================================================

    def test_weighted_astar_invalid_weight(self):
        """Verify WeightedAStar raises ValueError for weight < 1.0."""
        with self.assertRaises(ValueError):
            WeightedAStar(self.deceptive_domain, weight=0.99)
        with self.assertRaises(ValueError):
            WeightedAStar(self.deceptive_domain, weight=-5.0)

    def test_awa_invalid_weight(self):
        """Verify AnytimeWeightedAStar raises ValueError for weight < 1.0."""
        with self.assertRaises(ValueError):
            AnytimeWeightedAStar(self.deceptive_domain, weight=0.0)

    def test_ara_invalid_params(self):
        """Verify AnytimeRepairingAStar validates w0, w_min, delta_w."""
        with self.assertRaises(ValueError):
            AnytimeRepairingAStar(self.deceptive_domain, w0=0.5, w_min=1.0, delta_w=0.5)
        with self.assertRaises(ValueError):
            AnytimeRepairingAStar(self.deceptive_domain, w0=2.0, w_min=0.8, delta_w=0.5)
        with self.assertRaises(ValueError):
            AnytimeRepairingAStar(self.deceptive_domain, w0=2.0, w_min=1.0, delta_w=-0.1)

    def test_rewa_invalid_params(self):
        """Verify RestartingWeightedAStar validates weight schedule."""
        with self.assertRaises(ValueError):
            RestartingWeightedAStar(self.deceptive_domain, weight_schedule=[])
        with self.assertRaises(ValueError):
            RestartingWeightedAStar(self.deceptive_domain, weight_schedule=[2.0, 0.9])
        with self.assertRaises(ValueError):
            RestartingWeightedAStar(self.deceptive_domain, weight_schedule=[2.0, 2.5])

    def test_ara_w0_less_than_w_min(self):
        """Verify ARA* behavior when w0 < w_min. It should immediately exit outer loop."""
        searcher = AnytimeRepairingAStar(self.deceptive_domain, w0=1.5, w_min=2.0, delta_w=0.5)
        res = searcher.search()
        self.assertIsNone(res.solution_path)
        self.assertEqual(res.solution_cost, float('inf'))

    # =========================================================================
    # 4. INFINITE WEIGHTS & NAN PRIORITIES (GAP 4)
    # =========================================================================

    def test_infinite_weight_nan_priority_weighted_astar(self):
        """Verify behavior of WeightedAStar under infinite weight."""
        # Inf weight should work if heuristic is positive everywhere except goal,
        # but at goal h = 0.0, so priority is g + inf * 0.0 = nan.
        searcher = WeightedAStar(self.deceptive_domain, weight=float('inf'))
        # Should not crash, and should find a solution since goal node pop has no further expansion.
        res = searcher.search()
        self.assertIsNotNone(res.solution_path)
        self.assertTrue(res.solution_cost < float('inf'))

    def test_infinite_weight_nan_priority_awa(self):
        """Verify behavior of AWA* under infinite weight."""
        searcher = AnytimeWeightedAStar(self.deceptive_domain, weight=float('inf'))
        res = searcher.search()
        self.assertIsNotNone(res.solution_path)
        self.assertTrue(res.solution_cost < float('inf'))

    # =========================================================================
    # 5. TIGHT EXPANSION LIMITS & INTERRUPT INCUMBENT (GAP 5)
    # =========================================================================

    def test_expansion_limit_zero(self):
        """Verify all algorithms return None immediately when expansion limit is 0."""
        for alg_class in [AStar, lambda d: WeightedAStar(d, 2.0), lambda d: AnytimeWeightedAStar(d, 2.0)]:
            searcher = alg_class(self.deceptive_domain)
            searcher.set_expansion_limit(0)
            res = searcher.search()
            self.assertIsNone(res.solution_path)
            self.assertEqual(res.solution_cost, float('inf'))
            self.assertEqual(res.expanded_nodes, 0)

    def test_anytime_algorithms_return_incumbent_when_interrupted(self):
        """Verify anytime algorithms return best solution found so far if interrupted."""
        # In AWA*, S (exp 1) -> B (exp 2) -> G (found incumbent cost 12.0) -> A (exp 3, limit hit)
        # Setting expansion limit to 3 should return the incumbent path (S->B->G)
        searcher = AnytimeWeightedAStar(self.deceptive_domain, weight=5.0)
        searcher.set_expansion_limit(3)
        res = searcher.search()
        self.assertEqual(res.solution_cost, 12.0)
        self.assertEqual(res.solution_path, ["S", "B", "G"])

        # For ARA*, let's verify with expansion limit 3
        searcher_ara = AnytimeRepairingAStar(self.deceptive_domain, w0=5.0, w_min=1.0, delta_w=4.0)
        searcher_ara.set_expansion_limit(3)
        res_ara = searcher_ara.search()
        # With expansion limit 3, it expands S, B, and A. It finds G (cost 12.0) on the 3rd pop
        # and is interrupted after expanding A before it can pop G_optimal.
        # It should return the incumbent path (S->B->G)
        self.assertEqual(res_ara.solution_cost, 12.0)
        self.assertEqual(res_ara.solution_path, ["S", "B", "G"])

    # =========================================================================
    # 6. UNREACHABLE GOALS (GAP 6)
    # =========================================================================

    def test_unreachable_goal_all_algorithms(self):
        """Verify all algorithms handle unreachable goals by returning None/inf."""
        algorithms = [
            AStar(self.unreachable_domain),
            WeightedAStar(self.unreachable_domain, 2.0),
            AnytimeWeightedAStar(self.unreachable_domain, 2.0),
            AnytimeRepairingAStar(self.unreachable_domain, 2.0, 1.0, 0.5),
            RestartingWeightedAStar(self.unreachable_domain, [2.0, 1.0])
        ]
        for searcher in algorithms:
            res = searcher.search()
            self.assertIsNone(res.solution_path)
            self.assertEqual(res.solution_cost, float('inf'))

    # =========================================================================
    # 7. EMPTY DOMAIN
    # =========================================================================

    def test_empty_domain_all_algorithms(self):
        """Verify all algorithms handle domains with zero transitions from start."""
        algorithms = [
            AStar(self.empty_domain),
            WeightedAStar(self.empty_domain, 2.0),
            AnytimeWeightedAStar(self.empty_domain, 2.0),
            AnytimeRepairingAStar(self.empty_domain, 2.0, 1.0, 0.5),
            RestartingWeightedAStar(self.empty_domain, [2.0, 1.0])
        ]
        for searcher in algorithms:
            res = searcher.search()
            self.assertIsNone(res.solution_path)
            self.assertEqual(res.solution_cost, float('inf'))


if __name__ == "__main__":
    unittest.main()
