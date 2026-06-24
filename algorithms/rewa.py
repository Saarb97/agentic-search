import time
from typing import List, Tuple, Dict, Any, Optional
from core.state import Domain, SearchResult
from core.priority_queue import PriorityQueue
from core.search_node import SearchNode

class RestartingWeightedAStar:
    """
    Restarting Weighted A* (ReWA*) search algorithm.
    Runs Weighted A* searches restarting from the initial state for each weight
    in a decreasing schedule. Uses a global SEEN map to prune states.
    """
    def __init__(self, domain: Domain, weight_schedule: List[float], use_seen: bool = True) -> None:
        if not weight_schedule:
            raise ValueError("weight_schedule cannot be empty")
        for w in weight_schedule:
            if w < 1.0:
                raise ValueError("All weights must be >= 1.0")
        for i in range(1, len(weight_schedule)):
            if weight_schedule[i] >= weight_schedule[i-1]:
                raise ValueError("weight_schedule must be strictly decreasing")
        self.domain = domain
        self.weight_schedule = weight_schedule
        self.use_seen = use_seen
        self._expansion_limit: Optional[int] = None

    def set_expansion_limit(self, limit: int) -> None:
        self._expansion_limit = limit

    def search(self) -> SearchResult:
        t_start = time.perf_counter()
        
        start_state = self.domain.initial_state()
        if self.domain.is_goal(start_state):
            t_curr = time.perf_counter()
            return SearchResult(
                solution_path=[start_state],
                solution_cost=0.0,
                expanded_nodes=0,
                generated_nodes=0,
                peak_open_size=0,
                improvement_sequence=[(t_curr - t_start, 0.0)]
            )

        seen: Dict[Any, float] = {start_state: 0.0}
        incumbent_cost = float('inf')
        incumbent_node: Optional[SearchNode] = None
        improvement_sequence: List[Tuple[float, float]] = []

        expanded_nodes = 0
        generated_nodes = 0
        peak_open_size = 0

        for weight in self.weight_schedule:
            # Check expansion limit before starting iteration
            if self._expansion_limit is not None and expanded_nodes >= self._expansion_limit:
                break

            open_pq = PriorityQueue()
            start_node = SearchNode(start_state, g=0.0, h=self.domain.heuristic(start_state))
            open_pq.push(start_node, start_node.g + weight * start_node.h)
            
            closed: Dict[Any, float] = {}
            g_values: Dict[Any, float] = {start_state: 0.0}

            while len(open_pq) > 0:
                peak_open_size = max(peak_open_size, len(open_pq))

                if self._expansion_limit is not None and expanded_nodes >= self._expansion_limit:
                    break

                node = open_pq.pop()
                state = node.state

                if state in closed and node.g >= closed[state]:
                    continue

                closed[state] = node.g

                if self.domain.is_goal(state):
                    if node.g < incumbent_cost:
                        incumbent_cost = node.g
                        incumbent_node = node
                        improvement_sequence.append((time.perf_counter() - t_start, node.g))
                    break

                if self.use_seen:
                    seen[state] = min(seen.get(state, float('inf')), node.g)

                expanded_nodes += 1

                for succ_state, step_cost in self.domain.successors(state):
                    generated_nodes += 1
                    g_succ = node.g + step_cost
                    h_succ = self.domain.heuristic(succ_state)

                    if self.use_seen:
                        if g_succ >= seen.get(succ_state, float('inf')):
                            continue

                    if g_succ >= g_values.get(succ_state, float('inf')):
                        continue

                    # Update g_values
                    g_values[succ_state] = g_succ

                    if succ_state in closed:
                        del closed[succ_state]

                    succ_node = SearchNode(succ_state, g=g_succ, h=h_succ, parent=node)
                    open_pq.push(succ_node, g_succ + weight * h_succ)

        t_curr = time.perf_counter()
        
        if incumbent_node is not None:
            path = incumbent_node.reconstruct_path()
            cost = incumbent_cost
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
