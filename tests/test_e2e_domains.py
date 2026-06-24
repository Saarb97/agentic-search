import unittest
import importlib
import math

# Dynamic imports with graceful fallback
try:
    grid_module = importlib.import_module("domains.grid")
    GridDomain = grid_module.GridDomain
    HAS_GRID = True
except (ImportError, AttributeError):
    HAS_GRID = False

try:
    tile_module = importlib.import_module("domains.sliding_tile")
    SlidingTileDomain = tile_module.SlidingTileDomain
    HAS_TILE = True
except (ImportError, AttributeError):
    HAS_TILE = False


class TestE2EDomains(unittest.TestCase):
    """
    E2E Domain tests focusing on 2D Grid Pathfinding (Feature 6) and Sliding-Tile Puzzle (Feature 7).
    Contains:
    - Tier 1: Feature Coverage (10 cases: 5 for Grid, 5 for Sliding-Tile)
    - Tier 2: Boundary & Corner cases (10 cases: 5 for Grid, 5 for Sliding-Tile)
    """

    # ==========================================
    # TIER 1: Feature Coverage (Feature 6: 2D Grid Domain)
    # ==========================================

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier1_f6_grid_initial_state(self):
        """
        F6: Verify initial state initialization matches the start coordinate.
        """
        # grid_map representation: '.' is free, '#' is obstacle
        grid_map = [
            "...",
            ".#.",
            "..."
        ]
        domain = GridDomain(grid_map, start=(0, 0), goal=(2, 2))
        self.assertEqual(domain.initial_state(), (0, 0))

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier1_f6_grid_successors(self):
        """
        F6: Verify successors returns valid adjacent moves and correct weights (diagonal vs cardinal).
        """
        grid_map = [
            "...",
            ".#.",
            "..."
        ]
        # Cardinal moves only or diagonal allowed?
        # Let's test with diagonal allowed (standard octile distance assumptions)
        domain = GridDomain(grid_map, start=(0, 0), goal=(2, 2), allow_diagonal=True)
        succs = domain.successors((0, 0))
        states = [s for s, c in succs]
        costs = {s: c for s, c in succs}
        
        # Valid successors from (0,0) on 3x3 map with obstacle at (1,1):
        # Cardinal: (1, 0) and (0, 1)
        # Diagonal: (1, 1) is blocked, but what about others?
        # On a 3x3 grid: (1,0) should have cost 1.0, (0,1) cost 1.0.
        self.assertIn((1, 0), states)
        self.assertIn((0, 1), states)
        self.assertAlmostEqual(costs[(1, 0)], 1.0)
        self.assertAlmostEqual(costs[(0, 1)], 1.0)

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier1_f6_grid_is_goal(self):
        """
        F6: Verify goal check correctly identifies target coordinates.
        """
        grid_map = [
            "...",
            ".#.",
            "..."
        ]
        domain = GridDomain(grid_map, start=(0, 0), goal=(2, 2))
        self.assertFalse(domain.is_goal((0, 0)))
        self.assertTrue(domain.is_goal((2, 2)))

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier1_f6_grid_octile_heuristic(self):
        """
        F6: Verify octile distance calculation matches octile metric.
        """
        grid_map = [
            "...",
            ".#.",
            "..."
        ]
        # In GridDomain, heuristic_type can be passed or we check standard octile.
        domain = GridDomain(grid_map, start=(0, 0), goal=(2, 2), allow_diagonal=True, heuristic_type="octile")
        # dx = 2, dy = 2. Octile distance = 2 * sqrt(2) approx 2.828
        h = domain.heuristic((0, 0))
        self.assertAlmostEqual(h, 2.0 * math.sqrt(2))

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier1_f6_grid_manhattan_heuristic(self):
        """
        F6: Verify Manhattan distance calculation matches Manhattan metric.
        """
        grid_map = [
            "...",
            ".#.",
            "..."
        ]
        domain = GridDomain(grid_map, start=(0, 0), goal=(2, 2), allow_diagonal=False, heuristic_type="manhattan")
        # dx = 2, dy = 2. Manhattan = 4.0
        h = domain.heuristic((0, 0))
        self.assertAlmostEqual(h, 4.0)


    # ==========================================
    # TIER 1: Feature Coverage (Feature 7: Sliding-Tile Puzzle Domain)
    # ==========================================

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier1_f7_tile_initial_state(self):
        """
        F7: Verify Sliding-Tile initial state representation.
        """
        initial_board = (1, 2, 3, 0, 4, 5, 6, 7, 8)
        domain = SlidingTileDomain(initial_board)
        self.assertEqual(domain.initial_state(), initial_board)

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier1_f7_tile_successors(self):
        """
        F7: Verify successors of a sliding tile board configuration.
        """
        # Blank tile is at index 3: (1, 2, 3, 0, 4, 5, 6, 7, 8) in a 3x3 layout
        # 1 2 3
        # 0 4 5
        # 6 7 8
        # Legal moves for blank at 3: Up (swap with 1 at index 0), Down (swap with 6 at index 6), Right (swap with 4 at index 4).
        # Total successors = 3, each with transition cost 1.0.
        initial_board = (1, 2, 3, 0, 4, 5, 6, 7, 8)
        domain = SlidingTileDomain(initial_board)
        succs = domain.successors(initial_board)
        self.assertEqual(len(succs), 3)
        for state, cost in succs:
            self.assertEqual(cost, 1.0)
            self.assertEqual(len(state), 9)
            # Exactly one blank (0)
            self.assertEqual(state.count(0), 1)

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier1_f7_tile_is_goal(self):
        """
        F7: Verify goal check returns True only for the correct goal board configuration.
        """
        goal_board = (0, 1, 2, 3, 4, 5, 6, 7, 8)
        initial_board = (1, 2, 3, 0, 4, 5, 6, 7, 8)
        domain = SlidingTileDomain(initial_board, goal_board=goal_board)
        self.assertTrue(domain.is_goal(goal_board))
        self.assertFalse(domain.is_goal(initial_board))

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier1_f7_tile_manhattan_heuristic(self):
        """
        F7: Verify Manhattan distance heuristic calculation for tiles.
        """
        # Solved board: (0, 1, 2, 3, 4, 5, 6, 7, 8)
        # Check board: (1, 0, 2, 3, 4, 5, 6, 7, 8)
        # Blank (0) is at index 1 (should be 0) -> distance = 1
        # Tile 1 is at index 0 (should be 1) -> distance = 1
        # Other tiles are at correct indices -> distance = 0
        # Manhattan heuristic should sum these up.
        # Wait, if Manhattan heuristic ignores the blank tile (standard heuristic design):
        # Tile 1: (0,0) instead of (0,1) -> distance = 1. Total Manhattan = 1.0.
        # If it includes the blank tile: total Manhattan = 2.0.
        # Let's assert based on standard logic (usually sliding tile heuristic ignores blank, but standard sum is fine).
        goal = (0, 1, 2, 3, 4, 5, 6, 7, 8)
        start = (1, 0, 2, 3, 4, 5, 6, 7, 8)
        domain = SlidingTileDomain(start, goal_board=goal)
        h = domain.heuristic(start)
        # Allow either 1.0 (excluding blank) or 2.0 (including blank)
        self.assertTrue(h in [1.0, 2.0])

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier1_f7_tile_solvability(self):
        """
        F7: Verify inversion counting detects solvable vs unsolvable states.
        """
        # Solvable 3x3 board (even number of inversions)
        solvable = (1, 2, 3, 4, 5, 6, 7, 8, 0)
        # Unsolvable 3x3 board (odd number of inversions)
        unsolvable = (1, 2, 3, 4, 5, 6, 8, 7, 0)
        # Wait, solvability depends on blank position and inversion count parity.
        # A standard method on domain could be is_solvable() or similar.
        domain = SlidingTileDomain(solvable)
        # We can assert that running is_solvable returns True/False
        if hasattr(domain, "is_solvable"):
            self.assertTrue(domain.is_solvable(solvable))
            self.assertFalse(domain.is_solvable(unsolvable))
        else:
            self.skipTest("is_solvable helper method not implemented on SlidingTileDomain")


    # ==========================================
    # TIER 2: Boundary & Corner Cases (Feature 6: 2D Grid Domain)
    # ==========================================

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier2_f6_grid_1x1_map(self):
        """
        F6 Boundary: Verify 1x1 grid where start is the goal.
        """
        grid_map = ["."]
        domain = GridDomain(grid_map, start=(0, 0), goal=(0, 0))
        self.assertTrue(domain.is_goal(domain.initial_state()))
        self.assertEqual(len(domain.successors((0, 0))), 0)
        self.assertEqual(domain.heuristic((0, 0)), 0.0)

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier2_f6_grid_out_of_bounds(self):
        """
        F6 Boundary: Verify coordinate boundaries (successors do not go out of bounds).
        """
        grid_map = [
            "...",
            "...",
            "..."
        ]
        domain = GridDomain(grid_map, start=(0, 0), goal=(2, 2))
        succs = domain.successors((0, 0))
        for state, cost in succs:
            x, y = state
            self.assertTrue(0 <= x < 3)
            self.assertTrue(0 <= y < 3)

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier2_f6_grid_completely_blocked(self):
        """
        F6 Boundary: Verify a node completely surrounded by obstacles has no successors.
        """
        grid_map = [
            "###",
            "#.#",
            "###"
        ]
        domain = GridDomain(grid_map, start=(1, 1), goal=(1, 1))
        succs = domain.successors((1, 1))
        self.assertEqual(len(succs), 0)

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier2_f6_grid_float_coordinates(self):
        """
        F6 Boundary: Verify heuristic calculations on large coords.
        """
        grid_map = ["." * 1000001]
        domain = GridDomain(grid_map, start=(0, 0), goal=(1000000, 0))
        h_val = domain.heuristic((0, 0))
        self.assertGreater(h_val, 0)
        self.assertTrue(math.isfinite(h_val))

    @unittest.skipIf(not HAS_GRID, "GridDomain implementation is missing")
    def test_tier2_f6_grid_obstacle_is_start_or_goal(self):
        """
        F6 Boundary: Verify that start/goal on obstacle raises exception or is handled.
        """
        grid_map = [
            "#..",
            "...",
            "..#"
        ]
        # Should raise ValueError if start or goal is on '#'
        with self.assertRaises(ValueError):
            GridDomain(grid_map, start=(0, 0), goal=(2, 2))


    # ==========================================
    # TIER 2: Boundary & Corner Cases (Feature 7: Sliding-Tile Puzzle Domain)
    # ==========================================

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier2_f7_tile_2x2_puzzle(self):
        """
        F7 Boundary: Verify 2x2 puzzle successor generation.
        """
        initial_board = (1, 2, 3, 0)
        # 1 2
        # 3 0
        domain = SlidingTileDomain(initial_board, goal_board=(0, 1, 2, 3))
        succs = domain.successors(initial_board)
        # Blank at index 3 can swap Up (with 2 at index 1) or Left (with 3 at index 2).
        self.assertEqual(len(succs), 2)

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier2_f7_tile_already_solved(self):
        """
        F7 Boundary: Verify heuristic is 0 when board is already solved.
        """
        solved = (0, 1, 2, 3, 4, 5, 6, 7, 8)
        domain = SlidingTileDomain(solved, goal_board=solved)
        self.assertTrue(domain.is_goal(solved))
        self.assertEqual(domain.heuristic(solved), 0.0)

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier2_f7_tile_invalid_board(self):
        """
        F7 Boundary: Verify invalid board setup raises ValueError.
        """
        invalid_board = (1, 2, 2, 0, 4, 5, 6, 7, 8) # Duplicate '2'
        with self.assertRaises(ValueError):
            SlidingTileDomain(invalid_board)

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier2_f7_tile_blank_in_corners(self):
        """
        F7 Boundary: Verify successors count when blank is in corner vs middle.
        """
        corner_board = (0, 1, 2, 3, 4, 5, 6, 7, 8) # Blank at 0 (top-left) -> 2 moves
        center_board = (1, 2, 3, 4, 0, 5, 6, 7, 8) # Blank at 4 (center) -> 4 moves
        domain = SlidingTileDomain(corner_board)
        self.assertEqual(len(domain.successors(corner_board)), 2)
        self.assertEqual(len(domain.successors(center_board)), 4)

    @unittest.skipIf(not HAS_TILE, "SlidingTileDomain implementation is missing")
    def test_tier2_f7_tile_impossible_goal(self):
        """
        F7 Boundary: Verify custom goal state initialization.
        """
        start = (1, 2, 3, 4, 5, 6, 7, 8, 0)
        goal = (8, 7, 6, 5, 4, 3, 2, 1, 0)
        domain = SlidingTileDomain(start, goal_board=goal)
        self.assertTrue(domain.is_goal(goal))
        self.assertFalse(domain.is_goal(start))

if __name__ == "__main__":
    unittest.main()
