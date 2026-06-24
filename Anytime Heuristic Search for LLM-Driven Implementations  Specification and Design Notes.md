# Anytime Heuristic Search for LLM-Driven Implementations: Specification and Design Notes

## Overview

This document refactors and augments an existing essay on anytime heuristic search into an implementation‑oriented specification suitable for consumption by an LLM that will generate a research code repository. It focuses primarily on Iterative / restarting and Anytime Weighted A* algorithms (including AWA*, ARA*, and Restarting WA* / ReWA*), and on their memory–expansion trade‑offs across domains with varying heuristic accuracy. Additional algorithms such as ANA*, RaWA*, AEES, Rectangle Search, and AD*/ATD* are included as optional extensions and baselines rather than primary experimental targets. Where the original text used narrative and metaphor, this document emphasizes precise definitions, algorithmic contracts, and naming conventions to reduce ambiguity during automated code generation.[^1][^2][^3][^4]

## Notation and Assumptions

### State space and costs

- State space: directed graph \(G = (V, E)\), with states \(n \in V\) and directed edges \((n, n') \in E\).[^3]
- Edge costs: non‑negative action costs \(c(n, n') \ge 0\); unit‑cost graphs are a special case \(c \equiv 1\).[^3]
- Start state: \(s \in V\).
- Goal test: predicate \(goal(n)\) identifying goal states; often a single goal state \(t\).[^3]
- Path cost: \(g(n)\) is the cost from \(s\) to \(n\) along the current best‑known path.
- Heuristic: \(h(n)\) is an estimate of the cost from \(n\) to a goal.[^5][^3]
  - Admissible: \(h(n) \le h^*(n)\) for all \(n\), where \(h^*(n)\) is the true cost to the goal.[^3]
  - Consistent (monotone): \(h(n) \le c(n, n') + h(n')\) for all edges \((n, n')\), and \(h(goal) = 0\).[^5]

### Evaluation functions

- Standard A* uses \(f(n) = g(n) + h(n)\).[^3]
- Weighted A* (WA*) uses \(f_w(n) = g(n) + w \cdot h(n)\) with weight \(w \ge 1\).[^5][^3]

When \(h\) is admissible and edge costs are non‑negative, WA* returns a solution of cost at most \(w \cdot C^*\), where \(C^*\) is the optimal solution cost.[^3]

### Anytime, bounded‑suboptimal, and contract vs interruptible

- Bounded‑suboptimal search: guarantees a solution cost \(C\) such that \(C \le w \cdot C^*\) for user‑chosen \(w \ge 1\).[^5][^3]
- Anytime algorithms: produce a first solution quickly and then continue to search, returning improved solutions until interrupted (interruptible) or until a resource limit (contract) is reached.[^3]
- This document focuses on:
  - A*, WA*.
  - AWA* (Anytime Weighted A* / continuing search).
  - ARA* (Anytime Repairing A* / repairing search).[^6]
  - Restarting WA* (Joy‑of‑Forgetting style).[^7]
  - Randomized WA* variants.[^8]
  - Parameter‑free and modern alternatives (ANA*, AEES, Rectangle Search).[^2][^4][^9]
  - Dynamic-graph anytime methods (AD*, ATD*).[^10][^11]

## Core Algorithms and Contracts

This section gives implementation‑oriented specifications for the main algorithms, emphasizing data structures, invariants, and guarantees. It is written to be directly mappable to code.

### Common data structures

For all A*‑family algorithms, assume these core structures:[^5][^3]

- OPEN: priority queue keyed by \(f\) or variant; stores frontier nodes not yet expanded.
- CLOSED: set or map of states that have been expanded at least once (often keyed by a hash of the state representation).
- PARENT or predecessor map: used to reconstruct the path when a goal is found.
- State key: an immutable, hashable representation of a state (e.g., tile arrangement, grid coordinates plus orientation, symbolic planning state identifier).

All algorithms assume a consistent notion of equality and hashing for states so that duplicates can be detected across OPEN, CLOSED, and auxiliary structures.[^5]

### A*: baseline

**Inputs**[^3]

- Graph accessors: \(successors(n)\) and \(c(n, n')\).
- Heuristic function: \(h(n)\), assumed admissible; consistency is recommended.
- Start state \(s\); goal predicate \(goal(n)\).

**Invariants**

- For any state \(n\) in OPEN or CLOSED, maintain the best‑known \(g(n)\).
- OPEN is keyed by \(f(n) = g(n) + h(n)\).

**Termination and guarantees**

- A* terminates when a goal is removed from OPEN; the corresponding path is optimal if \(h\) is admissible and costs are non‑negative.[^3]

### Weighted A* (WA*): bounded‑suboptimal

WA* is identical to A* except the priority function uses a weight \(w\).[^5][^3]

**Priority**

- Maintain \(f_w(n) = g(n) + w \cdot h(n)\).

**Guarantee**

- With \(h\) admissible and \(w \ge 1\), the first goal removed from OPEN has cost \(C \le w \cdot C^*\).[^5][^3]

WA* may reopen CLOSED nodes when a cheaper path is discovered, especially when \(h\) is inconsistent; naive implementations can incur many re‑expansions, potentially quadratic in the number of nodes in pathological cases.[^5]

### Anytime Weighted A* (AWA*): continuing search

AWA* converts WA* into an interruptible anytime algorithm by continuing the search after the first solution while using the incumbent solution cost as an upper bound.[^12][^3]

**Additional state**

- Incumbent solution cost \(C_{best}\), initialized to \(+\infty\).
- Incumbent goal node \(n_{best}\).

**Behavior**

1. Run WA* with fixed weight \(w\).
2. Whenever a goal node \(n\) is generated or removed from OPEN:
   - If \(g(n) < C_{best}\), update \(C_{best}\) and \(n_{best}\).
3. Prune any newly generated or OPEN nodes with standard unweighted \(f(n) = g(n) + h(n) > C_{best}\) (upper‑bound pruning).[^12][^3]
4. Continue until a termination condition is met (time, expansions, or user interrupt), returning the best solution found.

**Notes for implementation**

- AWA* is simple to implement but relies heavily on the quality of \(h\) for effective pruning; poor heuristics lead to long “dead tails” where the algorithm continues exploring after the bound is tight but improvement is unlikely.[^12][^3]

### Anytime Repairing A* (ARA*): repairing search

ARA* improves on AWA* by explicitly managing weight schedules and reusing work across iterations via special lists.[^13][^6]

**Additional parameters**

- Initial weight: \(w_0 > 1\).
- Final weight: \(w_{min} \ge 1\).
- Decrease step: \(\Delta w > 0\) (for example \(\Delta w = 0.5\)).

**Additional data structures**[^6][^13]

- INCONS: set/list of states whose \(g\) value improved after they were moved to CLOSED during the current iteration.

**Invariants**

- During a single iteration at weight \(w\), each state is expanded at most once; improved paths discovered after expansion are stored in INCONS rather than re‑expanding immediately.[^6]
- At the end of an iteration, INCONS is merged into OPEN, and OPEN is re‑keyed using the updated weight.[^13][^6]

**High‑level iteration structure**

1. Initialize \(w \leftarrow w_0\), \(C_{best} \leftarrow +\infty\), OPEN, CLOSED, INCONS.
2. While \(w \ge w_{min}\) and resources remain:
   - Perform a weighted A* search using \(f_w(n) = g(n) + w \cdot h(n)\).
   - When a better goal is found, update \(C_{best}\).
   - When a better \(g\) is found for a CLOSED node, place it in INCONS instead of OPEN.
   - Terminate the iteration when either OPEN is empty or \(C_{best} \le \min_{n \in OPEN} g(n) + h(n)\), which bounds suboptimality.[^13][^6]
   - Decrease \(w \leftarrow \max(w - \Delta w, w_{min})\).
   - Reinitialize OPEN as the union of current OPEN and INCONS, with priorities recomputed using the new \(w\); clear INCONS.[^6][^13]

**Guarantees**

- ARA* maintains and tightens an explicit bound on suboptimality as \(w\) decreases, converging to optimality as \(w \to 1\) given sufficient time and a consistent base heuristic.[^13][^6]

**Implementation pitfalls**

- Correct handling of INCONS is crucial: a state’s best \(g\) must be tracked even if it appears multiple times in OPEN or INCONS; use a map from state key to a node record with fields \(g, h,\) and predecessor.[^6][^13]
- Re‑keying OPEN at each iteration can be expensive; priority queue implementations should support bulk rebuilds or rebuilding from scratch.

### Restarting Weighted A* (Restarting WA* / Joy‑of‑Forgetting style)

To avoid long‑term bias from early mistakes, this family of algorithms restarts WA* from the start state each time the weight is reduced, discarding OPEN and CLOSED but preserving certain global information.[^7]

To avoid name collisions in the literature, this document uses **ReWA*** (Restarting WA*) for this algorithm, reserving **RaWA*** for randomized‑weight variants described later.[^8]

**Parameters**[^7]

- Weight schedule: \(w_0 > w_1 > \dots > w_k \ge 1\).

**Additional data structures**

- SEEN: global hash map from state key to a record containing at least:
  - Best \(g\) encountered so far across all iterations.
  - Optionally cached \(h\) values or other heuristic features when expensive.[^7]

**Iteration structure**[^7]

For each weight \(w_i\) in the schedule:

1. Initialize OPEN with the start state \(s\); reset CLOSED.
2. When generating a successor \(n'\) from \(n\):
   - Compute \(g_{cand} = g(n) + c(n, n')\).
   - If \(n'\) exists in SEEN with \(g_{seen} \le g_{cand}\), discard \(n'\) (SEEN already has an equal or better path).
   - Otherwise, update SEEN for \(n'\) with \(g_{cand}\) and any cached heuristic data; insert \(n'\) into OPEN with priority \(f_{w_i}(n') = g_{cand} + w_i h(n')\).
3. Proceed like WA* at weight \(w_i\) until a solution is found or the search exhausts OPEN or a resource limit.
4. Optionally use the best solution found so far as an upper bound for pruning (as in AWA*/ARA*).[^12][^7]

**Key intuition and behavior**

- By clearing OPEN and CLOSED between iterations, ReWA* can escape regions of the search space with systematically low heuristic estimates (“low‑h bias”) that dominated earlier high‑weight searches.[^14][^7]
- Redundant re‑expansion of nodes near the root is accepted as a trade‑off for avoiding prolonged search in misleading subtrees.

**Distinction from LAMA**

- The LAMA planner for STRIPS planning uses a series of weighted A* searches with decreasing weights, restarting the search for each weight from the initial state.[^15][^16]
- LAMA’s published description does not include a SEEN structure as in ReWA*, although conceptually it shares the idea of restarting searches with updated parameters.[^16][^17][^15]

### Randomized Weighted A* (RaWA*): randomized weights

Several recent works propose sampling the weight \(w\) dynamically during search instead of using a fixed schedule, to avoid hand‑tuning and to reduce vulnerability to single‑weight heuristic biases.[^18][^8]

To avoid confusion with Restarting WA*, this document abbreviates these methods as **RaWA*** (Randomized WA*).

**Core idea**[^18][^8]

- At each node expansion or for each new node insertion, sample a weight \(w \sim P(w)\) from a predefined distribution (e.g., uniform on \([1, w_{max}]\)).
- Use \(f_w(n) = g(n) + w \cdot h(n)\) for prioritization; optionally maintain an incumbent solution and prune using standard A* \(f\) to ensure correctness.

**Reported behavior**

- Randomized weighting has been shown to outperform carefully tuned static weights on a significant fraction of benchmark problems, especially where heuristic landscapes have irregular local minima.[^8][^18]

**Implementation guidance**

- Expose the distribution over weights as a configuration parameter.
- For reproducibility, allow seeding of the random number generator.
- Log the sequence of weights used during search for later analysis.

### ANA* (Anytime Non‑Parametric A*) / Potential Search

ANA* replaces weight schedules with a potential function that directly measures the potential improvement of expanding a node relative to the best solution known, eliminating explicit weight parameters.[^4][^2]

**Potential function**

- Define potential
  \[
  p(n) = \frac{C_{best} - g(n)}{h(n)}
  \]
  when \(h(n) > 0\), where \(C_{best}\) is the cost of the best solution found so far.[^2][^4]
- Nodes with higher potential are more promising for improving the current solution.

**Priority**

- OPEN is keyed by decreasing \(p(n)\); ties can be broken by smaller \(g(n)\) or \(h(n)\).[^4][^2]

**Behavior**

- ANA* starts without a known solution and behaves similarly to a greedy best‑first search until a first solution is found.[^2][^4]
- As better solutions are discovered, \(C_{best}\) decreases, and potentials are recomputed; nodes whose potential falls below a threshold are effectively deprioritized.

**Advantages**

- Eliminates explicit weight parameters, reducing manual tuning.[^4][^2]
- Empirically demonstrates smooth improvement of solution quality with time, often competitive with or superior to ARA* and other anytime methods on benchmark suites.[^2][^4]

### AEES and Rectangle Search: modern alternatives

Anytime Explicit Estimation Search (AEES) and Rectangle Search propose alternative ways to decouple distance and cost estimation and to mitigate deep local minima, respectively.[^9][^19]

**AEES**

- Maintains a separate estimate of remaining distance \(d(n)\) alongside cost estimate \(h(n)\), aiming to favor nodes that are likely to lead to faster improvements in solution quality.[^19][^9]
- The exact evaluation function varies by variant but typically considers both expected solution cost and distance‑to‑improvement.

**Rectangle Search**

- Uses a beam‑search‑like mechanism across multiple depths simultaneously, forming a “rectangle” in the depth–cost space.[^9][^19]
- Designed to escape deep local minima more effectively than best‑first methods without aggressive restarts.
- Has shown strong empirical performance compared to ARA*, ANA*, and other anytime algorithms on several domains.[^19][^9][^4]

Implementation of AEES and Rectangle Search requires more domain‑specific choices for cost and distance estimates; they are included here as potential extensions for a more advanced codebase.

### Anytime in dynamic graphs: AD* and ATD*

Dynamic variants integrate anytime search with incremental replanning as the graph changes, e.g., when obstacles appear or move in navigation tasks.[^20][^11][^10]

**AD***

- Combines D* Lite’s incremental repair of shortest‑path trees with a decreasing weight schedule similar to ARA*.[^21][^11][^10]
- Retains search tree information across changes and updates only affected nodes, making it efficient for frequent local changes.

**ATD***

- Introduces truncation of cost propagation to limit updates to a bounded neighborhood, trading exact optimality for faster response under tight constraints.[^10][^20]

These algorithms strongly favor repairing over restarting strategies when there is high correlation between successive planning problems (e.g., a robot moving through a slowly changing map).[^11][^21][^10]

## Domain‑Specific Behavior and Hypotheses

The relative benefits of repairing (ARA*‑style), restarting (ReWA*‑style), and parameter‑free methods depend heavily on heuristic accuracy and search topology.[^22][^1]

### Representative domains

The following table summarizes qualitative expectations drawn from the literature and from the original essay, framed as hypotheses to be evaluated in a codebase.

| Domain | Heuristic characteristics | Prominent phenomena | Expected strong algorithms |
|-------|---------------------------|---------------------|----------------------------|
| 2D grid pathfinding (Moving AI maps) | Manhattan/octile distance is relatively accurate, with limited deep local minima; many overlapping paths and cycles.[^2][^23] | Large numbers of duplicates and cycles; memory and duplicate handling are critical.[^22] | ARA*, ANA*, AEES, Rectangle Search; ReWA* may offer limited additional benefit over well‑tuned repairing/parameter‑free methods.[^1][^22][^4] |
| Sliding‑tile puzzles (Korf’s 100 instances) | Manhattan and pattern database heuristics are strong and often consistent; state space has uniform depth distribution and fewer short cycles.[^24][^25] | Re‑expansions are costly but can be greatly reduced by good heuristics; memory‑intensive pattern databases are common.[^25][^26] | ARA* (with strong heuristics), ANA*, possibly RA‑style methods; ReWA* not expected to consistently outperform repairing approaches.[^1][^22] |
| STRIPS/PDDL planning (IPC benchmarks) | Heuristics (e.g., relaxed plan, landmarks) can be highly inaccurate and domain‑dependent; deep local minima and heavy tails are common.[^27][^19] | Low‑\(h\) bias, plateaus, and heavy‑tailed search effort; early greedy decisions may lead to poor regions.[^14][^19] | ReWA*‑style restarting WA*, RaWA*, ANA*, Rectangle Search; LAMA uses iterated weighted A* with restarts as a key component.[^15][^18][^16] |
| Robotic arm or high‑DOF motion planning | Heuristics based on Euclidean distance can be misleading due to kinematic constraints and obstacles.[^5][^28] | Collision checking is expensive; state spaces are large and continuous; memory footprint can be huge.[^5][^28] | Mixtures of repairing and restarting; parameter‑free methods and AEES; careful caching of expensive heuristics in SEEN‑like structures.[^1][^5] |
| Dynamic navigation (AD*/ATD* domains) | Heuristics usually grid‑based and reasonably accurate; graph changes are local and frequent.[^10][^11] | High correlation between successive problems; reusing previous search trees is crucial.[^10][^21][^11] | AD*, ATD*, ARA*‑like repairing frameworks; restarting from scratch is typically inferior when changes are local.[^10][^21] |

These domain‑specific expectations should be encoded as test hypotheses, not as hard rules; the codebase should include experimental scripts to compare algorithms across these domains.

## Naming and Disambiguation

The literature uses the abbreviation “RWA*” for two distinct ideas: Restarting Weighted A* and Randomized Weighted A*. To reduce confusion in an LLM‑driven implementation, this document enforces the following naming scheme:[^18][^8]

- **ReWA***: Restarting WA* with decreasing weights and explicit restarts between iterations, optionally with a SEEN structure.[^7]
- **RaWA***: Randomized WA* where weights are sampled from a distribution at runtime.[^8][^18]

All code, documentation, and configuration options should adopt these names consistently.

## Implementation Guidelines for an LLM‑Generated Codebase

## Experimental Scope

The primary experimental focus of this project is the trade‑off between memory overhead and redundant expansions in **Iterative / restarting vs Anytime Weighted A*** algorithms. In particular, the core algorithms that MUST be implemented and benchmarked are:[^1][^21]

- **WA*** and basic **Weighted A*** as the bounded‑suboptimal baseline.[^3]
- **AWA*** (continuing Anytime Weighted A*).[^21][^12]
- **ARA*** (Anytime Repairing A*).[^6]
- **Restarting WA*** (**ReWA***), implementing iterative weighted A* with restarts and optional SEEN structure.[^7]

These algorithms should be systematically compared on memory usage, number of (re‑)expansions, and solution quality across domains with different heuristic characteristics.[^22][^1]

The following algorithms are **optional extensions and baselines** for more advanced experiments and should be treated as Phase‑2 or “bonus” implementations:

- **RaWA*** (Randomized Weighted A*), which samples weights from a distribution at runtime.[^18][^8]
- **ANA*** / Potential Search as a parameter‑free anytime baseline.[^4][^2]
- **AEES** and **Rectangle Search** as modern anytime alternatives.[^9][^19][^4]
- **AD*** and **ATD*** for dynamic graphs and replanning scenarios.[^11][^10][^21]

When in doubt, code generation and experimentation effort should prioritize the core algorithms above; extended methods are included to contextualize results and enable future research directions rather than to redefine the project’s main objective.[^1][^21]

### Module structure

A recommended high‑level module layout:

- `core/`
  - `state.py`: abstract base class or protocol for states (hash, equality, successors, etc.).
  - `search_node.py`: node records containing state, \(g\), \(h\), \(f\), and parent pointer.
  - `priority_queue.py`: thin wrapper over a heap or specialized queue with support for re‑keying and tie‑breaking.
- `algorithms/`
  - `astar.py`: A* and WA*.
  - `awa.py`: Anytime Weighted A*.
  - `ara.py`: ARA* implementation with INCONS.
  - `rewa.py`: Restarting WA* with SEEN.
  - `rawa.py`: Randomized WA*.
  - `ana.py`: ANA*/Potential Search.
  - `aees.py`: AEES variants.
  - `rectangle_search.py`: Rectangle Search.
  - `ad_star.py`, `atd_star.py`: AD*/ATD* for dynamic graphs.
- `domains/`
  - `grids/`: Moving AI loader, grid heuristics, and scenario runners.[^23][^29][^2]
  - `sliding_tiles/`: Korf instance loader, standard heuristics (Manhattan, PDB stubs).[^24][^25]
  - `planning/`: IPC PDDL interface, LAMA‑style heuristic plugs.[^27][^15][^16]
  - `manipulation/`: Stubs or wrappers around sampling‑based planners and collision checkers.[^28][^5]
- `experiments/`
  - Scripts for running algorithm–domain combinations, collecting metrics, and plotting anytime curves.

### Interface contracts

For each algorithm, define clear interfaces:

- Input: domain object providing `initial_state()`, `is_goal(state)`, `successors(state)`, `cost(state, succ)`, and one or more heuristic functions `heuristic(state)`.[^3]
- Output: a `SearchResult` object containing:
  - `solution_path` (list of states), or `None` if not found.
  - `solution_cost`.
  - `expanded_nodes`, `generated_nodes`.
  - `peak_open_size`, `peak_memory_bytes` if measurable.
  - `improvement_sequence`: time‑stamped log of all improved solutions for anytime algorithms.

Explicitly document policies on:

- Reopening CLOSED states when better \(g\) is found.
- Duplicate detection order (check SEEN first vs OPEN/CLOSED).
- How floating‑point costs are handled in comparisons (epsilon tolerance, tie‑breaking).

### Metrics and logging

Across all algorithms, log at least:

- Number of nodes expanded and generated.
- Solution cost and length.
- Wall‑clock time until first solution and each improved solution.
- Peak OPEN size and approximate memory usage of search structures.

These metrics support evaluating the core trade‑off from the essay: memory overhead versus redundant expansions under varying heuristic accuracy and domain structure.[^22][^1]

## Glossary

To support both human readers and LLMs, the following glossary standardizes key terms:[^1][^22][^3]

- **Admissible heuristic**: heuristic that never overestimates the true cost to a goal.
- **Consistent heuristic**: heuristic that satisfies the triangle inequality with respect to edge costs.
- **Anytime algorithm**: algorithm that can be interrupted at any time to return the best solution found so far and improves solution quality with additional computation.
- **Bounded‑suboptimal search**: search that guarantees a solution cost within a known factor of optimal.
- **OPEN list**: priority queue of frontier nodes awaiting expansion.
- **CLOSED list**: set/map of states already expanded.
- **INCONS**: in ARA*, a list of states whose \(g\) improved after expansion; merged into OPEN when weight decreases.
- **SEEN**: in ReWA*, a global map tracking the best \(g\) and optionally heuristic information for all generated states across iterations.
- **Low‑\(h\) bias**: tendency of WA*/anytime search to over‑explore regions where the heuristic systematically underestimates the true cost, creating deep local minima.[^14][^7]
- **Local minimum**: region of the state space where moving away from the current node appears to increase the heuristic estimate, even if an overall better path exists.
- **Contract algorithm**: algorithm that assumes a fixed time or resource budget and aims to optimize performance under that constraint.
- **Interruptible algorithm**: algorithm that can be stopped at arbitrary times while still providing a valid solution.

This specification is intended to be used in conjunction with the original essay’s narrative explanations and the cited literature, but it is self‑contained enough for an LLM to generate consistent, comparable implementations of the discussed algorithms and benchmarks.[^22][^1][^3]

---

## References

1. [Heuristic-Search-Algorithms-Evaluation.md](https://ppl-ai-file-upload.s3.amazonaws.com/web/direct-files/attachments/157459339/bcaa40c2-23d9-4da9-8497-f49037ae1be7/Heuristic-Search-Algorithms-Evaluation.md?AWSAccessKeyId=ASIA2F3EMEYEZK5YDVRK&Signature=E4GPeyiJme2isRRkvRnj%2FpbmA2A%3D&x-amz-security-token=IQoJb3JpZ2luX2VjED4aCXVzLWVhc3QtMSJGMEQCIHMOd9mKnFolLd70j7b%2F%2Bcn6u8gOlMNaR7%2BD2W6sF%2Bb8AiB0llUu4Z2EZGouIZ%2FtzUE3FTi%2Fa7py%2Fa0h0rnTI6I5SCrzBAgHEAEaDDY5OTc1MzMwOTcwNSIMKVqegyN6sq7iOk0sKtAEVF9mtRiXapOjakHat%2BbyzhEAVpLCUvVIbqLBpTU3v8InQ2DfkD2bhRF1ntp0twwUBP2UNWn%2BiaTvM2mdJB1LWBvPG4s2mZD3QEs51eSX%2B4h8UoEAB75vodgaB3rtB55Uynyb7PurksDf3fPkxOi7BCa7MftItraotC5Y5WnamobTe0P8oGKR3Fvi5kxIHmJYTzI%2FGco%2FKuB5GpHqa8TY7TF%2FdhIK50u%2BtWjPBtwuOzZ1xXvTnBSeuNXa1TUZgn0m5qRs60lKlsaDck%2BSDWwvPTgCwJ%2F0g%2BVDZCURTbqaxWgdvh8Myv5t60eqsFVlTgchNSR94xatp3pxwiMMbiN16UMyayk5hozr7Q07SpzLvgtfihCizbUq1rvBkBLKCUh%2FPOsB2NflPobVrzlH7u5i6nK4vohGDdfzrlvyGGhY%2BKuiBC9UAKmszUME%2BVCehzNAgZKFvjyT8vG7gulTMFNuMtp%2BxkoMcbTRgTwWjU2GkfGkAxxzGvkn%2BF%2F6NnKj%2BLMI1D8srN%2FWp2adpklaWx6S55CButMfl9hO7bPbCv0yRXAevcxzGFYRi7XVeEI1BjJiXGW7yNJhLFk3WJMWmt9fLyUkIMUM496otEOxAD0TguVWNQ%2BY3lCI0NVmWVE92TEmZz1DQ3C7t4AldULQFsKBS4An01L38b6m7OzGeG75cA6QxBmPSQZMDjOos6UjjV0hs6t0r6VHI88WAdSHPJUCworfMHhsfgTLVOwnvoiEvLa1SG8KrdhV2H1NBBVRatVF5kioW7LaAilFo02ACw9QUjDi%2BeTRBjqZAV6aOaGY6ot%2BSlhblM5bOPynVmc3c8YqSGvEP2Y89iWDdHfJGEh%2BKSksWe%2Ba2YXUzTnY8MQSVP3VmiI%2FoGJ10whyamBdYvryBd%2B%2BLgM6FDIuVrimYdytWi8crv%2Fdq7Jtipe%2Fyyc6pY%2FExuuLVFoGZecGABfy6E%2F1Fm1Qs7VPMRCe8tdPbRWwDzTuCWnM8FbTw2pQaffLfV1Kow%3D%3D&Expires=1782139573) - The field of artificial intelligence has grappled from its inception with the challenge of solving s...

2. [2D Pathfinding Benchmarks - Moving AI Lab](https://movingai.com/benchmarks/grids.html) - This page is focused on benchmark maps and problems for 2D grids. There is a wide body of researcher...

3. [[PDF] Anytime heuristic search - SciSpace](https://scispace.com/pdf/anytime-heuristic-search-20u3t5sqge.pdf) - Abstract. We describe how to convert the heuristic search algorithm A* into an anytime algorithm tha...

4. [Rectangle Search: An Anytime Beam Search (Extended Version)](https://arxiv.org/html/2312.12554v1) - AEES was demonstrated to outperform other anytime algorithms including ARA*, Anytime Nonparametric A...

5. [Search-Based Planning for Manipulation with Motion ...](https://fileadmin.cs.lth.se/ai/Proceedings/ICRA2010/MainConference/data/papers/1914.pdf)

6. [HSDIP 2020](https://icaps20subpages.icaps-conference.org/wp-content/uploads/2020/10/proceedings-2.pdf)

7. [The Manhattan Pair Distance Heuristic for the 15-Puzzle](https://www.scribd.com/document/81295158/The-Manhattan-Pair-Distance-Heuristic-for-the-15-Puzzle) - The document describes a technical report on a new heuristic called the Manhattan Pair Distance (MPD...

8. [The Witness Problems - Moving AI Lab](https://www.movingai.com/w3.html)

9. [[PDF] The Joy of Forgetting: Faster Anytime Search via Restarting](https://www.cs.unh.edu/~ruml/papers/rwastar-socs-09.pdf) - The resulting algorithm, called weighted A* or WA* for short, searches more greedily the larger w is...

10. [3D Pathfinding Benchmarks](https://movingai.com/benchmarks/voxels.html)

11. [[PDF] AWA* - A Window Constrained Anytime Heuristic Search Algorithm](https://www.ijcai.org/Proceedings/07/Papers/362.pdf) - This work presents an iterative anytime heuris- tic search algorithm called Anytime Window A* (AWA*)...

12. [[PDF] Suboptimal and Anytime Heuristic Search on Multi-Core Machines](https://www.cs.unh.edu/~ruml/papers/pbnf-icaps-09.pdf)

13. [The Joy of Forgetting: Faster Anytime Search via Restarting](https://www.cs.unh.edu/~ruml/papers/rwastar-icaps10-talk.pdf)

14. [rock-planning/planning-lama: Integration package for the PDDL ...](https://github.com/rock-planning/planning-lama) - By default, the first solution is found using best-first search, later search iterations use weighte...

15. [[PDF] The LAMA Planner: Guiding Cost-Based Anytime Planning with ...](https://www.jair.org/index.php/jair/article/download/10667/25496/19843) - A weighted A∗ search is used with iteratively decreasing weights, so that the planner continues to s...

16. [Journal of Artificial Intelligence Research 39 (2010) 127–177](http://arxiv.org/pdf/1401.3839.pdf)

17. [[PDF] LAMA 2008 and 2011](https://ai.dmi.unibas.ch/papers/richter-et-al-ipc2011.pdf) - A weighted A* search is used with itera- tively decreasing weights, so that the planner continues to...

18. [[PDF] The Joy of Forgetting: Faster Anytime Search via Restarting](https://www.cs.unh.edu/~ruml/papers/rwastar-socs-09-talk.pdf)

19. [View of Anytime Heuristic Search](https://jair.org/index.php/jair/article/view/10489/25135) - Recursive Best-First Search (RBFS), which is a memory-efficient versionof A*, Ifh(n) is consistent a...

20. [[PDF] Best-First Heuristic Search for Multi-Core Machine - IJCAI](https://www.ijcai.org/Proceedings/09/Papers/082.pdf) - In this paper, we present a general approach to best-first heuristic search in a shared- memory sett...

21. [[PDF] Anytime Heuristic Search: Frameworks and Algorithms](https://www.cs.unh.edu/~ruml/papers/anytime-socs10.pdf) - Anytime search is a pragmatic approach for trading solution cost and solving time. It can also be us...

22. [[PDF] HSDIP 2012 - icaps](https://icaps12.icaps-conference.org/workshops/hsdip2012-proceedings.pdf)

23. [Pathfinding Benchmarks - Moving AI Lab](https://www.movingai.com/benchmarks/) - The goal of this page is to collect benchmark problems and maps that can be broadly used and referen...

24. [Single-Agent Search - Sliding Tile Puzzle Domain](https://www.movingai.com/SAS/STP/)

25. [[PDF] Finding Optimal Solutions to Rubik's Cube Using Pattern Databases | Semantic Scholar](https://www.semanticscholar.org/paper/Finding-Optimal-Solutions-to-Rubik's-Cube-Using-Korf/e6ab7d5d5d38a659fd2ffa53d72ab67e6abc61af) - The first optimal solutions to random instances of Rubik's Cube are found, and it is hypothesized th...

26. [Satisficing Planning and Landmark Heuristics](https://fai.cs.uni-saarland.de/katz/papers/icaps13b.pdf)

27. [[PDF] Heuristics and Search for Domain-independent Planning (HSDIP)](https://icaps16.icaps-conference.org/proceedings/hsdip16.pdf) - Heuristic search is one of the main approaches in many domain-independent planning variants, includi...

28. [Journal of Artificial Intelligence Research 62 (2018) 233-268](https://jair.org/index.php/jair/article/download/11209/26420/20775)

29. [Pathfinding Benchmarks: File Formats - Moving AI Lab](https://www.movingai.com/benchmarks/formats.html) - All maps begin with the lines: type octile height y width x map where y and x are the respective hei...

