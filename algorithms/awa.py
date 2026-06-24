import time
from typing import List, Tuple, Dict, Any, Optional
from core.state import Domain, SearchResult
from core.priority_queue import PriorityQueue
from core.search_node import SearchNode

class AnytimeWeightedAStar:
    """
    Anytime Weighted A* search algorithm.
    Priority: g(n) + w * h(n).
    Keeps searching after finding a solution to improve the path cost,
    using upper-bound pruning based on the incumbent cost.
    """
    def __init__(self, domain: Domain, weight: float) -> None:
        if weight < 1.0:
            raise ValueError("weight must be >= 1.0")
        self.domain = domain
        self.weight = weight
        self.incumbent_cost = float('inf')
        self.incumbent_node: Optional[SearchNode] = None
        self._expansion_limit: Optional[int] = None

    def set_expansion_limit(self, limit: int) -> None:
        self._expansion_limit = limit

    def search(self) -> SearchResult:
        t_start = time.perf_counter()
        self.incumbent_cost = float('inf')
        self.incumbent_node = None
        improvement_sequence: List[Tuple[float, float]] = []

        start_state = self.domain.initial_state()
        if self.domain.is_goal(start_state):
            t_curr = time.perf_counter()
            self.incumbent_cost = 0.0
            improvement_sequence.append((t_curr - t_start, 0.0))
            return SearchResult(
                solution_path=[start_state],
                solution_cost=0.0,
                expanded_nodes=0,
                generated_nodes=0,
                peak_open_size=0,
                improvement_sequence=improvement_sequence
            )

        open_pq = PriorityQueue()
        start_node = SearchNode(start_state, g=0.0, h=self.domain.heuristic(start_state))
        open_pq.push(start_node, start_node.g + self.weight * start_node.h)

        closed: Dict[Any, float] = {}  # state -> best g-value when expanded
        g_values: Dict[Any, float] = {start_state: 0.0}

        expanded_nodes = 0
        generated_nodes = 0
        peak_open_size = 1

        while len(open_pq) > 0:
            peak_open_size = max(peak_open_size, len(open_pq))

            if self._expansion_limit is not None and expanded_nodes >= self._expansion_limit:
                break

            node = open_pq.pop()
            state = node.state

            # Upper-bound pruning: discard if f(n) >= C_best
            if node.g + node.h >= self.incumbent_cost:
                continue

            if state in closed and node.g >= closed[state]:
                continue

            closed[state] = node.g

            # Goal check updates C_best, n_best, and logs the improvement
            if self.domain.is_goal(state):
                if node.g < self.incumbent_cost:
                    self.incumbent_cost = node.g
                    self.incumbent_node = node
                    improvement_sequence.append((time.perf_counter() - t_start, node.g))
                # Do not expand goal nodes; continue search
                continue

            expanded_nodes += 1

            for succ_state, step_cost in self.domain.successors(state):
                generated_nodes += 1
                g_succ = node.g + step_cost
                h_succ = self.domain.heuristic(succ_state)

                # Upper-bound pruning in generator
                if g_succ + h_succ >= self.incumbent_cost:
                    continue

                if g_succ >= g_values.get(succ_state, float('inf')):
                    continue

                g_values[succ_state] = g_succ
                
                if succ_state in closed:
                    del closed[succ_state]

                succ_node = SearchNode(succ_state, g=g_succ, h=h_succ, parent=node)
                open_pq.push(succ_node, succ_node.g + self.weight * succ_node.h)

        t_curr = time.perf_counter()
        
        if self.incumbent_node is not None:
            path = self.incumbent_node.reconstruct_path()
            cost = self.incumbent_cost
        else:
            path = None
            cost = float('inf')

        return SearchResult(
            solution_path=path,
            solution_cost=cost,
            expanded_nodes=expanded_nodes,
            generated_nodes=generated_nodes,
            peak_open_size=peak_open_size,
            improvement_sequence=improvement_sequence
        )
