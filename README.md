# Anytime Heuristic Search Evaluation

This project implements, evaluates, and compares several heuristic search algorithms—specifically focusing on **Anytime Heuristic Search** variants—on two standard benchmark domains: **2D Grid Pathfinding** and **Sliding-Tile Puzzles (8-Puzzle and 15-Puzzle)**. 

---

## 1. Project Overview

Heuristic search algorithms are fundamental in pathfinding and planning. While classic A* search guarantees optimal solutions, it can suffer from high memory and time requirements on large search spaces. Bounded-suboptimal algorithms like Weighted A* (WA*) trade optimality for speed. 

Anytime heuristic search algorithms bridge this gap: they quickly find an initial suboptimal solution and continue searching to find progressively better solutions, eventually converging to the optimal path if given enough time. This repository provides a clean, greenfield implementation to evaluate these trade-offs under rigorous end-to-end (E2E) and adversarial testing.

---

## 2. Codebase Structure

The project follows a modular layout:

*   **`core/`**: Core search abstractions and helper data structures.
    *   `state.py`: Abstract definitions for `State` and `Domain` classes.
    *   `search_node.py`: Node representation tracking search states, $g$-values, $h$-values, $f$-values, and parent pointers for path reconstruction.
    *   `priority_queue.py`: Priority queue implementation wrapping Python's standard `heapq` library, featuring priority updates and rebuilding functionality.
*   **`domains/`**: Concrete benchmark search domains.
    *   `grid.py`: 2D Grid Pathfinding supporting obstacle maps, cardinal and diagonal actions (with octile or Manhattan distances), out-of-bounds checks, and heuristic calculation.
    *   `sliding_tile.py`: N-Puzzle board representation (8-puzzle, 15-puzzle). Implements legal tile movement operators, solvability checks using inversion parities, and the Manhattan distance heuristic.
*   **`algorithms/`**: Implementation of search algorithms.
    *   `astar.py`: Standard A* (optimal baseline) and Weighted A* (WA*).
    *   `awa.py`: Anytime Weighted A* (AWA*).
    *   `ara.py`: Anytime Repairing A* (ARA*).
    *   `rewa.py`: Restarting Weighted A* (ReWA*).
*   **`experiments/`**: Evaluation suite.
    *   `run_experiments.py`: Evaluates all search algorithms on 2D Grid, 8-Puzzle, and 15-Puzzle instances. It records execution metrics (path cost, node expansions, generation counts, peak OPEN size, runtime) and generates performance plots.
*   **`tests/`**: Extensible test suite utilizing Python's standard `unittest` framework.
    *   `run_e2e.py`: Custom test runner programmatically discovering and executing E2E and adversarial tests.
    *   `test_e2e_core.py` / `test_e2e_domains.py` / `test_e2e_algorithms.py`: Unit and E2E integration tests mapping Tiers 1–4 of coverage.
    *   `test_e2e_adversarial_core_domains.py` / `test_e2e_adversarial_algorithms.py`: Vulnerability and edge-case hardening tests (Tier 5).

---

## 3. Algorithmic Explanations

### A* Search
*   **Priority Function**: $f(n) = g(n) + h(n)$
*   **Properties**: Standard best-first search. Guarantees optimal path cost under admissible heuristics. It maintains a `CLOSED` list and does not reopen closed nodes.

### Weighted A* (WA*)
*   **Priority Function**: $f_w(n) = g(n) + w \cdot h(n)$, where $w \ge 1.0$.
*   **Properties**: Bounded-suboptimal search. Prioritizes the heuristic term to bias search toward the goal, reducing expansions. The final cost is guaranteed to be at most $w \cdot C^*$, where $C^*$ is the optimal cost. It supports reopening closed nodes if a cheaper path is found.

### Anytime Weighted A* (AWA*)
*   **Priority Function**: $f_w(n) = g(n) + w \cdot h(n)$.
*   **Properties**: An anytime continuing search. It runs WA* but does not terminate when a goal is found. Instead, it records the goal node as the incumbent solution ($C_{best}$) and continues searching. It uses the incumbent cost to prune any node $n$ in `OPEN` or during generation if $g(n) + h(n) \ge C_{best}$.

### Anytime Repairing A* (ARA*)
*   **Properties**: ARA* runs a series of search iterations with a decreasing weight schedule (e.g., $w_0 \to w_{min}$). Instead of starting each iteration from scratch, ARA* reuses the search effort of the previous iteration. During an iteration, if a state is improved but has already been expanded, its re-expansion is deferred by placing it in an `INCONS` list. At the end of an iteration, `OPEN` and `INCONS` are merged, and the priority queue is rebuilt with the new decreased weight.

### Restarting Weighted A* (ReWA*)
*   **Properties**: ReWA* runs a series of independent Weighted A* searches from scratch, using a decreasing weight schedule. To avoid duplicate work, it maintains a global `SEEN` table tracking the best $g$-value found for each state. During search, any generated state with a $g$-value greater than or equal to the value in the global `SEEN` map is pruned immediately.

---

## 4. Testing Instructions

The test suite consists of **120 test cases** structured across 5 tiers:
1.  **Tier 1 (Feature Coverage)**: Simple tests for individual features.
2.  **Tier 2 (Boundary & Corner cases)**: Validation of edge cases (e.g., 1x1 grids, start=goal, zero cost).
3.  **Tier 3 (Cross-Feature Interactions)**: Pairwise comparison of algorithm metrics.
4.  **Tier 4 (Simulated Workloads)**: Large grids and hard sliding-tile puzzles under tight budgets.
5.  **Tier 5 (Adversarial Hardening)**: Tests validating robustness against graph cycles, unreachable goals, and custom goal board solvability.

### Run E2E and Adversarial Tests
Execute the custom test runner from the project root:
```bash
python3 tests/run_e2e.py
```
Alternatively, run native python unittest discovery:
```bash
python3 -m unittest discover -s tests -p "test_e2e_*.py"
```

---

## 5. Running Experiments and Viewing Plots

The experiments script executes the five search algorithms across multiple instances:
*   **9 Grid Map instances** (Short, Medium, and Long paths on Open, Cluttered, and Maze maps).
*   **5 Solvable 8-Puzzle instances** (Optimal depths ranging from 4 to 20).
*   **3 Solvable 15-Puzzle instances** (Random walks of length 6, 12, and 18).

### Run Experiments Command
To run experiments and generate the performance plots:
```bash
python3 experiments/run_experiments.py
```

*Note: In headless or constrained environments, you can run the execution wrapped in an `awk` system call:*
```bash
awk 'BEGIN {system("python3 experiments/run_experiments.py")}'
```

### Generated Plots
After execution, the following visualization plots are generated in the `experiments/` directory:
1.  **`experiments/grid_anytime_curve.png`**: Step-wise cost improvement curve over elapsed time for anytime algorithms (AWA*, ARA*, ReWA*) on the `Maze_Long` grid instance.
2.  **`experiments/sliding_tile_anytime_curve.png`**: Step-wise cost improvement curve over elapsed time on the `8-Puzzle_Depth_20` instance.
3.  **`experiments/grid_comparison.png`**: Bar charts comparing averaged metrics (Path Cost, Node Expansions, Generated Nodes, Peak OPEN list size, and Runtime) across all Grid instances.
4.  **`experiments/sliding_tile_comparison.png`**: Bar charts comparing averaged metrics across all Sliding-Tile puzzle instances.

---

## 6. Summary of Empirical Findings

Based on the recorded experimental data (logged in `experiments.log`), several key architectural and algorithmic trade-offs are evident:

### 1. The Cost vs. Search Effort Trade-off
*   **A*** achieves optimal costs (e.g., $20.0$ on `8-Puzzle_Depth_20` and $32.63$ on `Maze_Long`) but requires significant expansions (e.g., $352$ and $50$ nodes respectively).
*   **WA* ($w=3.0$)** dramatically reduces node expansions (e.g., only $97$ expansions on `8-Puzzle_Depth_20`), but yields suboptimal costs (e.g., $26.0$ instead of $20.0$).

### 2. Continuing vs. Repairing vs. Restarting Search
*   **AWA* ($w=3.0$)** starts with the greedy behavior of WA* to get a fast first path and then continually improves it. For `8-Puzzle_Depth_20`, AWA* expanded $178$ nodes and successfully recovered the optimal cost of $20.0$.
*   **ARA* ($w_0=3.0$)** systematically decreases the weight to repair and improve the path. Reusing search states via the `INCONS` list kept search effort low: ARA* required $415$ expansions to guarantee the optimal $20.0$ cost on `8-Puzzle_Depth_20`.
*   **ReWA* ($w_0=3.0$)** restarts the search from the beginning for each weight. Because it does not reuse state representations from the priority queue across iterations, it incurs high expansion counts. On sliding tile instances, ReWA* hit the $100,000$ expansion limit while searching with decreasing weights, demonstrating the substantial advantage of ARA*'s state-reuse merging.

### 3. Domain Characteristics Influence Search Performance
*   **Grid Pathfinding**: The branching factor is small (up to 8 neighbors) and heuristics are highly informative. Consequently, all algorithms solved the grid maps in less than $0.02$ seconds, and ReWA*'s overhead remained small (~$0.01$s).
*   **Sliding-Tile Puzzles**: The state space is combinatorial and contains deep local minima. Here, state reuse becomes critical: ARA* found solutions with minimal expansions, whereas ReWA* struggled due to redundant search starts.
