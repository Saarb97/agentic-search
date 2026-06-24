# Project: Anytime Heuristic Search Evaluation

## Architecture
This project is a greenfield Python codebase to implement and evaluate Anytime Heuristic Search algorithms on two benchmark domains (2D Grid Pathfinding and Sliding-Tile Puzzles).
It is structured into four main components:
1. **Core**: State, Domain, SearchNode, and PriorityQueue interfaces and helper structures.
2. **Algorithms**: Implementations of A*, WA*, AWA*, ARA*, and ReWA*.
3. **Domains**: Concrete implementations of 2D Grid Pathfinding and Sliding-Tile Puzzles.
4. **Experiments & Verification**: Test suite and execution scripts to collect data and generate cost vs. time/expansions visualizations.

## Code Layout
- `core/`
  - `state.py`: Abstract definitions of State and Domain.
  - `search_node.py`: Node representation tracking state, g, h, parent.
  - `priority_queue.py`: Priority queue wrapping standard library `heapq`.
- `algorithms/`
  - `astar.py`: Standard A* and Weighted A* (WA*).
  - `awa.py`: Anytime Weighted A* (AWA*).
  - `ara.py`: Anytime Repairing A* (ARA*).
  - `rewa.py`: Restarting Weighted A* (ReWA*).
- `domains/`
  - `grid.py`: 2D Grid Pathfinding state, successors, action costs, and heuristics.
  - `sliding_tile.py`: Sliding-Tile puzzle state, successors, action costs, and heuristics.
- `experiments/`
  - `run_experiments.py`: Run algorithms on instances, record metrics, and plot performance curves.
  - `test_algorithms.py`: Basic test verification suite.

## Milestones
| # | Name | Scope | Dependencies | Status |
|---|------|-------|-------------|--------|
| 1 | Test Suite & Infrastructure (E2E Track) | Design test cases (Tiers 1-4) and verify framework. | None | DONE (384e55dc-5c5a-43c9-a4e0-f9b57e001e0d) |
| 2 | Core & Domains Implementation | Implement state/domain interfaces, 2D Grid, and Sliding-Tile Puzzle domains. | None | DONE (8b417b23-ee5f-4b56-a1c7-e8b030855cc9) |
| 3 | Core Search Algorithms | Implement A*, WA*, AWA*, ARA*, and ReWA*. | M2 | DONE (8b417b23-ee5f-4b56-a1c7-e8b030855cc9) |
| 4 | E2E Testing & Integration | Integrate algorithms with domains, pass 100% of Tiers 1-4 tests. | M1, M3 | DONE (8b417b23-ee5f-4b56-a1c7-e8b030855cc9) |
| 5 | Evaluation & Plotting | Implement `run_experiments.py` to collect data and generate comparison plots. | M4 | DONE (d5744e0c-99b3-4f00-ba18-535643208b70) |
| 6 | Adversarial Hardening (Tier 5) | Conduct white-box coverage hardening (Challenger and Reviewer). | M4 | DONE (d5744e0c-99b3-4f00-ba18-535643208b70) |

## Interface Contracts

### Domain Interface
A Domain subclass must implement:
- `initial_state()` -> State
- `is_goal(state: State)` -> bool
- `successors(state: State)` -> List[Tuple[State, float]]
- `heuristic(state: State)` -> float

### Search Results Contract
Every search algorithm must return a `SearchResult` object containing:
- `solution_path`: List of states (or None if no solution found).
- `solution_cost`: float (cost of the path, or infinity if not found).
- `expanded_nodes`: int (total nodes expanded).
- `generated_nodes`: int (total nodes generated).
- `peak_open_size`: int (maximum size of the OPEN list).
- `improvement_sequence`: List[Tuple[float, float]] (list of (time_in_seconds, solution_cost) representing when cost improvements were found).
