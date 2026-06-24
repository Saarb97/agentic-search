# E2E Test Suite and Infrastructure Documentation

This document describes the test architecture, features, execution instructions, and the progressive testing/skipping mechanisms for the Anytime Heuristic Search project.

---

## 1. Test Architecture

The E2E test suite resides in the `tests/` directory at the project root. This ensures complete isolation from the main package directories (`core/`, `domains/`, `algorithms/`, `experiments/`).

### Framework Selection
The test suite utilizes Python's standard library **`unittest`** framework. This choice aligns with the codebase philosophy of minimizing external dependencies and avoiding boilerplate packages.

### File Layout
- **`tests/run_e2e.py`**: The central test execution script. It programmatically sets up `sys.path`, discovers all test files matching `test_e2e_*.py`, executes them, and returns an exit code of `0` on success (even if tests are skipped).
- **`tests/test_e2e_core.py`**: Tests for core data structures (`SearchNode`, `PriorityQueue`) and feature-level validation for metrics tracking (Feature 8).
- **`tests/test_e2e_domains.py`**: Tests for the benchmark domains: 2D Grid Pathfinding (Feature 6) and Sliding-Tile Puzzles (Feature 7).
- **`tests/test_e2e_algorithms.py`**: Tests for the five main search algorithms (A*, WA*, AWA*, ARA*, ReWA*), including cross-feature interactions and real-world simulated workloads.

---

## 2. Tested Features

The E2E suite covers 8 distinct features across the codebase:
1. **A\*** (Feature 1): Optimal baseline search algorithm.
2. **Weighted A\* (WA\*)** (Feature 2): Bounded-suboptimal search variant.
3. **Anytime Weighted A\* (AWA\*)** (Feature 3): Continuing search variant.
4. **Anytime Repairing A\* (ARA\***) (Feature 4): Repairing search using INCONS lists.
5. **Restarting Weighted A\* (ReWA\*)** (Feature 5): Restarting search using SEEN maps.
6. **2D Grid Pathfinding** (Feature 6): Grid state space representation, successor generator, and octile/Manhattan distance heuristics.
7. **Sliding-Tile Puzzle** (Feature 7): Puzzle board states, legal tile movements, solvability parity checks, and Manhattan distance heuristic.
8. **Metrics Tracking** (Feature 8): Correct counting and recording of expanded nodes, generated nodes, peak open list size, solution paths, costs, and anytime improvement sequences.

---

## 3. Progressive Testing & Graceful Skipping

To support TDD (Test-Driven Development) and testing on partially completed codebases, the tests use a **progressive testing approach**:

1. **Dynamic Module Loading**: All domain and algorithm modules are imported dynamically at runtime using `importlib.import_module` inside `try-except` blocks.
2. **Feature Flags**: On import failure, module-specific boolean flags (e.g., `HAS_GRID`, `HAS_ASTAR`) are set to `False`.
3. **Conditional Skipping**: Individual test cases are decorated with `@unittest.skipIf(not HAS_..., "Reason")` or invoke `self.skipTest()`.

This ensures that running the E2E suite on a greenfield codebase results in all tests being discovered and skipped cleanly (resulting in a successful green suite run with a `0` exit status) rather than throwing `ImportError` or crashing.

---

## 4. Test Case Distribution Matrix

The test suite comprises **93 test cases** structured across 4 quality tiers:

| Feature | Tier 1 (Feature Coverage) | Tier 2 (Boundary & Corner) | Tier 3 (Cross-Feature / Pairwise) | Tier 4 (Workloads) |
|---|---|---|---|---|
| **A\*** | 5 cases | 5 cases | \- | \- |
| **WA\*** | 5 cases | 5 cases | \- | \- |
| **AWA\*** | 5 cases | 5 cases | \- | \- |
| **ARA\*** | 5 cases | 5 cases | \- | \- |
| **ReWA\*** | 5 cases | 5 cases | \- | \- |
| **2D Grid** | 5 cases | 5 cases | \- | \- |
| **Sliding-Tile** | 5 cases | 5 cases | \- | \- |
| **Metrics** | 5 cases | 5 cases | \- | \- |
| **Combined / Cross** | \- | \- | 8 cases | 5 cases |
| **Subtotals** | **40 cases** | **40 cases** | **8 cases** | **5 cases** |
| **Total Cases** | | | | **93 cases** |

---

## 5. Execution Instructions

### Running the Test Runner (Recommended)
To run the E2E suite using the custom test runner, run the following command from the project root:
```bash
python3 tests/run_e2e.py
```

### Running with Standard Unittest CLI
Alternatively, you can run test discovery using the native Python CLI:
```bash
python3 -m unittest discover -s tests -p "test_e2e_*.py"
```
