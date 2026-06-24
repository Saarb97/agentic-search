import time
from typing import List, Tuple, Dict, Any, Optional, Set
from core.state import Domain, SearchResult
from core.priority_queue import PriorityQueue
from core.search_node import SearchNode

class AnytimeRepairingAStar:
    """
    Anytime Repairing A* (ARA*) search algorithm.
    Decreases weight scheduling from w0 to w_min by delta_w.
    Uses an INCONS list to defer re-expansions within an iteration.
    """
    def __init__(self, domain: Domain, w0: float, w_min: float, delta_w: float) -> None:
        if w0 < 1.0 or w_min < 1.0 or delta_w <= 0:
            raise ValueError("w0 >= 1.0, w_min >= 1.0, and delta_w > 0 are required")
        self.domain = domain
        self.w0 = w0
        self.w_min = w_min
        self.delta_w = delta_w
        self.weight = w0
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

        self.weight = self.w0
        incumbent_cost = float('inf')
        incumbent_node: Optional[SearchNode] = None
        improvement_sequence: List[Tuple[float, float]] = []

        open_pq = PriorityQueue()
        start_node = SearchNode(start_state, g=0.0, h=self.domain.heuristic(start_state))
        open_pq.push(start_node, start_node.g + self.weight * start_node.h)

        g_values: Dict[Any, float] = {start_state: 0.0}
        incons: Dict[Any, SearchNode] = {}  # state -> node

        expanded_nodes = 0
        generated_nodes = 0
        peak_open_size = 1

        while self.weight >= self.w_min:
            closed: Set[Any] = set()  # Expanded states in current iteration

            # ImprovePath loop
            while len(open_pq) > 0:
                peak_open_size = max(peak_open_size, len(open_pq))

                if self._expansion_limit is not None and expanded_nodes >= self._expansion_limit:
                    break

                # Iteration termination check:
                # C_best <= min_{n in OPEN} (g(n) + h(n))
                min_f = float('inf')
                for n in open_pq.all_nodes():
                    min_f = min(min_f, n.g + n.h)
                
                # Check standard suboptimality condition for robustness
                min_f_all = min_f
                for n in incons.values():
                    min_f_all = min(min_f_all, n.g + n.h)
                    
                if incumbent_cost <= self.weight * min_f_all or incumbent_cost <= min_f:
                    break

                node = open_pq.pop()
                state = node.state

                if state in closed:
                    continue

                closed.add(state)

                if self.domain.is_goal(state):
                    if node.g < incumbent_cost:
                        incumbent_cost = node.g
                        incumbent_node = node
                        improvement_sequence.append((time.perf_counter() - t_start, node.g))
                    continue

                expanded_nodes += 1

                for succ_state, step_cost in self.domain.successors(state):
                    generated_nodes += 1
                    g_succ = node.g + step_cost
                    h_succ = self.domain.heuristic(succ_state)

                    if g_succ >= g_values.get(succ_state, float('inf')):
                        continue

                    g_values[succ_state] = g_succ
                    succ_node = SearchNode(succ_state, g=g_succ, h=h_succ, parent=node)

                    if succ_state in closed:
                        incons[succ_state] = succ_node
                    else:
                        open_pq.push(succ_node, g_succ + self.weight * h_succ)

            # Check if expansion limit was hit
            if self._expansion_limit is not None and expanded_nodes >= self._expansion_limit:
                break

            # If both open_pq and incons are empty, no more states to search
            if len(open_pq) == 0 and len(incons) == 0:
                break

            # If weight is w_min, we are done
            if self.weight == self.w_min:
                break

            # Decrease weight
            self.weight = max(self.w_min, self.weight - self.delta_w)

            # Merge: union of open_pq and incons, keeping best node per state
            merged_nodes = {}
            for node in open_pq.all_nodes():
                s = node.state
                if s not in merged_nodes or node.g < merged_nodes[s].g:
                    merged_nodes[s] = node
            for s, node in incons.items():
                if s not in merged_nodes or node.g < merged_nodes[s].g:
                    merged_nodes[s] = node

            incons.clear()
            open_pq.rebuild(merged_nodes.values(), lambda n: n.g + self.weight * n.h)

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
