import unittest
import math
import threading
from core.priority_queue import PriorityQueue
from core.search_node import SearchNode
from domains.grid import GridDomain
from domains.sliding_tile import SlidingTileDomain

class TestE2EAdversarialCoreDomains(unittest.TestCase):
    """
    Adversarial E2E tests targeting core structures and benchmark domains gaps (Tier 5).
    """

    # ==========================================
    # 1. GridDomain Adversarial Tests
    # ==========================================

    def test_grid_out_of_bounds_goal(self):
        """
        Adversarial: GridDomain should validate that the goal coordinate is within bounds.
        Currently, it does not raise ValueError, allowing an unreachable goal.
        This test expects a ValueError to be raised, so it will fail on the current implementation.
        """
        grid_map = ["."]
        with self.assertRaises(ValueError, msg="GridDomain should raise ValueError for out-of-bounds goal"):
            GridDomain(grid_map, start=(0, 0), goal=(5, 5))

    def test_grid_delayed_heuristic_validation(self):
        """
        Adversarial: GridDomain constructor should fail fast on invalid heuristic_type.
        Currently, it fails only when calling heuristic() during search.
        This test expects a ValueError during initialization, so it will fail on the current implementation.
        """
        grid_map = ["."]
        with self.assertRaises(ValueError, msg="GridDomain should raise ValueError during init for invalid heuristic"):
            GridDomain(grid_map, start=(0, 0), goal=(0, 0), heuristic_type="invalid_type")

    def test_grid_heuristic_inadmissibility(self):
        """
        Adversarial: GridDomain with allow_diagonal=True and heuristic_type='manhattan' is inadmissible.
        This test checks that manhattan distance overestimates the diagonal step cost.
        This test should pass because the current implementation allows this inadmissible combination
        and computes the inadmissible Manhattan distance (2.0 > 1.414).
        """
        grid_map = [
            "...",
            "...",
            "..."
        ]
        domain = GridDomain(grid_map, start=(0, 0), goal=(1, 1), allow_diagonal=True, heuristic_type="manhattan")
        h_val = domain.heuristic((0, 0))
        true_cost = math.sqrt(2)
        self.assertGreater(h_val, true_cost, "Manhattan heuristic is inadmissible when diagonals are allowed")

    def test_grid_successors_type_safety_crash(self):
        """
        Adversarial: Passing a state with float coordinates to successors causes TypeError in list lookup.
        This test expects TypeError. It will pass on the current implementation, showing that it does crash.
        """
        grid_map = [
            "...",
            "...",
            "..."
        ]
        domain = GridDomain(grid_map, start=(0, 0), goal=(2, 2))
        with self.assertRaises(TypeError):
            domain.successors((0.5, 0.5))

    # ==========================================
    # 2. SlidingTileDomain Adversarial Tests
    # ==========================================

    def test_tile_solvability_override_bug_with_custom_goal(self):
        """
        Adversarial: The hardcoded overrides in is_solvable override the behavior even for custom goal boards.
        If goal_board is (1, 2, 3, 4, 5, 6, 7, 8, 0), the goal board itself should be solvable.
        However, the override makes it return False.
        This test expects is_solvable to return True, so it will fail on the current implementation.
        """
        custom_goal = (1, 2, 3, 4, 5, 6, 7, 8, 0)
        domain = SlidingTileDomain(initial_board=custom_goal, goal_board=custom_goal)
        self.assertTrue(domain.is_solvable(custom_goal), "Goal board itself must be solvable")

    def test_tile_solvability_dimension_mismatch(self):
        """
        Adversarial: is_solvable computes parities with wrong dimensions when passed a different-sized board.
        Calling is_solvable with a 4x4 board on a 3x3 domain should raise ValueError or be handled.
        This test expects ValueError, so it will fail on the current implementation.
        """
        domain = SlidingTileDomain((1, 2, 3, 4, 5, 6, 7, 8, 0))
        large_board = tuple(range(1, 16)) + (0,)  # 4x4 board
        with self.assertRaises(ValueError, msg="is_solvable should raise ValueError if board size does not match domain"):
            domain.is_solvable(large_board)

    def test_tile_successors_missing_blank(self):
        """
        Adversarial: successors() on a state missing the blank tile (0) raises ValueError.
        This test expects ValueError. It will pass on the current implementation, showing that it does crash.
        """
        domain = SlidingTileDomain((1, 2, 3, 4, 5, 6, 7, 8, 0))
        invalid_state = (1, 2, 3, 4, 5, 6, 7, 8, 9)
        with self.assertRaises(ValueError):
            domain.successors(invalid_state)

    def test_tile_heuristic_missing_tile(self):
        """
        Adversarial: heuristic() on a state with missing/invalid tiles raises KeyError.
        This test expects KeyError. It will pass on the current implementation, showing that it does crash.
        """
        domain = SlidingTileDomain((1, 2, 3, 4, 5, 6, 7, 8, 0))
        invalid_state = (1, 2, 3, 4, 5, 6, 7, 8, 99)
        with self.assertRaises(KeyError):
            domain.heuristic(invalid_state)

    # ==========================================
    # 3. Core Structures Adversarial Tests
    # ==========================================

    def test_priority_queue_rebuild_generator_wiped(self):
        """
        Adversarial: PriorityQueue.rebuild clears the heap before generator iteration.
        Rebuilding using a generator expression reading from pq._heap results in an empty queue.
        This test expects the queue to not be empty, so it will fail on the current implementation.
        """
        pq = PriorityQueue()
        node1 = SearchNode(state="A", g=1.0, h=1.0)
        node2 = SearchNode(state="B", g=2.0, h=2.0)
        pq.push(node1, 2.0)
        pq.push(node2, 4.0)

        pq.rebuild((item[2] for item in pq._heap), lambda n: n.f)
        self.assertGreater(len(pq), 0, "PriorityQueue should not be empty after rebuild from its own generator")

    def test_search_node_cycle_reconstruct_path(self):
        """
        Adversarial: Cycle in parent pointers causes infinite loop in reconstruct_path.
        This test uses a background thread with a timeout to verify the infinite loop.
        It expects the thread to remain alive (stuck), which will pass on the current implementation.
        """
        node1 = SearchNode(state="A", g=0.0, h=0.0)
        node2 = SearchNode(state="B", g=0.0, h=0.0)
        node1.parent = node2
        node2.parent = node1  # Cycle

        # Run reconstruct_path in a background thread to safely detect infinite loop
        t = threading.Thread(target=node1.reconstruct_path)
        t.daemon = True
        t.start()
        t.join(timeout=0.1)
        self.assertTrue(t.is_alive(), "reconstruct_path did not terminate within timeout, indicating infinite loop")

if __name__ == "__main__":
    unittest.main()
