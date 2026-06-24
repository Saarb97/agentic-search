import math
from typing import List, Tuple, Optional
from core.state import Domain

class GridDomain(Domain[Tuple[int, int]]):
    """
    2D Grid Pathfinding Domain.
    States are represented as immutable Tuple[int, int] (x, y).
    """
    def __init__(
        self,
        grid_map: List[str],
        start: Tuple[int, int],
        goal: Tuple[int, int],
        allow_diagonal: bool = False,
        heuristic_type: Optional[str] = None
    ) -> None:
        if not grid_map or not grid_map[0]:
            raise ValueError("Grid map cannot be empty.")
        self.grid_map = grid_map
        self.height = len(grid_map)
        self.width = len(grid_map[0])
        
        if any(len(row) != self.width for row in grid_map):
            raise ValueError("Grid map must be rectangular.")
            
        self.start = start
        self.goal = goal
        self.allow_diagonal = allow_diagonal
        
        # Validation of start
        if not (0 <= start[0] < self.width and 0 <= start[1] < self.height):
            raise ValueError("Start coordinate is out of bounds.")
        if self.grid_map[start[1]][start[0]] == '#':
            raise ValueError("Start coordinate is on an obstacle.")
            
        # Validation of goal
        if not (0 <= goal[0] < self.width and 0 <= goal[1] < self.height):
            raise ValueError("Goal coordinate is out of bounds.")
        if self.grid_map[goal[1]][goal[0]] == '#':
            raise ValueError("Goal coordinate is on an obstacle.")

        if heuristic_type is not None:
            ht = heuristic_type.lower()
            if ht not in ["octile", "manhattan"]:
                raise ValueError(f"Invalid heuristic type: {heuristic_type}")
            self.heuristic_type = ht
        else:
            self.heuristic_type = "octile" if allow_diagonal else "manhattan"

    def initial_state(self) -> Tuple[int, int]:
        return self.start

    def is_goal(self, state: Tuple[int, int]) -> bool:
        return state == self.goal

    def successors(self, state: Tuple[int, int]) -> List[Tuple[Tuple[int, int], float]]:
        x, y = state
        if not (0 <= x < self.width and 0 <= y < self.height):
            return []
            
        results = []
        # Cardinal moves
        cardinal_dirs = [(0, -1), (0, 1), (-1, 0), (1, 0)]
        for dx, dy in cardinal_dirs:
            nx, ny = x + dx, y + dy
            if 0 <= nx < self.width and 0 <= ny < self.height and self.grid_map[ny][nx] != '#':
                results.append(((nx, ny), 1.0))
                
        # Diagonal moves
        if self.allow_diagonal:
            diagonal_dirs = [(-1, -1), (-1, 1), (1, -1), (1, 1)]
            for dx, dy in diagonal_dirs:
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.width and 0 <= ny < self.height and self.grid_map[ny][nx] != '#':
                    results.append(((nx, ny), math.sqrt(2)))
                    
        return results

    def heuristic(self, state: Tuple[int, int]) -> float:
        x, y = state
        gx, gy = self.goal
        dx = abs(x - gx)
        dy = abs(y - gy)
        
        if self.heuristic_type == "manhattan":
            return float(dx + dy)
        elif self.heuristic_type == "octile":
            return 1.0 * abs(dx - dy) + math.sqrt(2) * min(dx, dy)
        else:
            raise ValueError(f"Unknown heuristic type: {self.heuristic_type}")
