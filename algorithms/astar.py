import time
from typing import List, Tuple, Dict, Any, Optional
from core.state import Domain, SearchResult
from core.priority_queue import PriorityQueue
from core.search_node import SearchNode

class AStar:
    """
    Standard A* search algorithm.
    Priority: g(n) + h(n).
    Maintains a CLOSED map to skip nodes if their g-value is worse than or equal to what is in CLOSED.
    Does not reopen closed nodes.
    """
    def __init__(self, domain: Domain) -> None:
        self.domain = domain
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

        open_pq = PriorityQueue()
        start_node = SearchNode(start_state, g=0.0, h=self.domain.heuristic(start_state))
        open_pq.push(start_node, start_node.g + start_node.h)
        
        closed: Dict[Any, float] = {}  # state -> best g-value when expanded
        
        expanded_nodes = 0
        generated_nodes = 0
        peak_open_size = 1
        
        solution_node: Optional[SearchNode] = None
        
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
                solution_node = node
                break
                
            expanded_nodes += 1
            
            for succ_state, step_cost in self.domain.successors(state):
                generated_nodes += 1
                g_succ = node.g + step_cost
                
                if succ_state in closed and g_succ >= closed[succ_state]:
                    continue
                    
                succ_node = SearchNode(succ_state, g=g_succ, h=self.domain.heuristic(succ_state), parent=node)
                open_pq.push(succ_node, succ_node.g + succ_node.h)
                
        t_curr = time.perf_counter()
        elapsed = t_curr - t_start
        
        if solution_node is not None:
            path = solution_node.reconstruct_path()
            cost = solution_node.g
            improvement_sequence = [(elapsed, cost)]
        else:
            path = None
            cost = float('inf')
            improvement_sequence = []
            
        return SearchResult(
            solution_path=path,
            solution_cost=cost,
            expanded_nodes=expanded_nodes,
            generated_nodes=generated_nodes,
            peak_open_size=peak_open_size,
            improvement_sequence=improvement_sequence
        )


class WeightedAStar:
    """
    Weighted A* search algorithm.
    Priority: g(n) + w * h(n).
    Supports reopening closed nodes if a cheaper path is found.
    Validates that weight >= 1.0.
    """
    def __init__(self, domain: Domain, weight: float) -> None:
        if weight < 1.0:
            raise ValueError("weight must be >= 1.0")
        self.domain = domain
        self.weight = weight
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

        open_pq = PriorityQueue()
        start_node = SearchNode(start_state, g=0.0, h=self.domain.heuristic(start_state))
        open_pq.push(start_node, start_node.g + self.weight * start_node.h)
        
        closed: Dict[Any, float] = {}  # state -> best g-value when expanded
        g_values: Dict[Any, float] = {start_state: 0.0} # state -> best g-value seen
        
        expanded_nodes = 0
        generated_nodes = 0
        peak_open_size = 1
        
        solution_node: Optional[SearchNode] = None
        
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
                solution_node = node
                break
                
            expanded_nodes += 1
            
            for succ_state, step_cost in self.domain.successors(state):
                generated_nodes += 1
                g_succ = node.g + step_cost
                
                if g_succ >= g_values.get(succ_state, float('inf')):
                    continue
                
                g_values[succ_state] = g_succ
                
                if succ_state in closed:
                    del closed[succ_state]
                    
                succ_node = SearchNode(succ_state, g=g_succ, h=self.domain.heuristic(succ_state), parent=node)
                open_pq.push(succ_node, succ_node.g + self.weight * succ_node.h)
                
        t_curr = time.perf_counter()
        elapsed = t_curr - t_start
        
        if solution_node is not None:
            path = solution_node.reconstruct_path()
            cost = solution_node.g
            improvement_sequence = [(elapsed, cost)]
        else:
            path = None
            cost = float('inf')
            improvement_sequence = []
            
        return SearchResult(
            solution_path=path,
            solution_cost=cost,
            expanded_nodes=expanded_nodes,
            generated_nodes=generated_nodes,
            peak_open_size=peak_open_size,
            improvement_sequence=improvement_sequence
        )
