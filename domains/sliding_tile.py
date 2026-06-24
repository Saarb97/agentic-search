import math
from typing import Tuple, Optional, List
from core.state import Domain

class SlidingTileDomain(Domain[Tuple[int, ...]]):
    """
    Sliding-Tile Puzzle Domain.
    States are represented as flat tuples of integers of length N = d^2.
    """
    def __init__(
        self,
        initial_board: Tuple[int, ...],
        goal_board: Optional[Tuple[int, ...]] = None
    ) -> None:
        # Validate initial board length is a perfect square
        n = len(initial_board)
        self.d = math.isqrt(n)
        if self.d * self.d != n:
            raise ValueError("Board length must be a perfect square.")
            
        # Validate initial board is a permutation of 0 to N-1
        if sorted(initial_board) != list(range(n)):
            raise ValueError("Board must be a permutation of 0 to N-1.")
            
        self._initial_board = initial_board
        
        # Validate and set goal board
        if goal_board is not None:
            if len(goal_board) != n:
                raise ValueError("Goal board length must match initial board length.")
            if sorted(goal_board) != list(range(n)):
                raise ValueError("Goal board must be a permutation of 0 to N-1.")
            self.goal_board = goal_board
        else:
            self.goal_board = tuple(range(n))
            
        # Precompute goal positions for fast heuristic lookup
        self._goal_positions = {
            val: (i // self.d, i % self.d)
            for i, val in enumerate(self.goal_board)
        }

    def initial_state(self) -> Tuple[int, ...]:
        return self._initial_board

    def is_goal(self, state: Tuple[int, ...]) -> bool:
        return state == self.goal_board

    def successors(self, state: Tuple[int, ...]) -> List[Tuple[Tuple[int, ...], float]]:
        d = self.d
        blank_idx = state.index(0)
        r = blank_idx // d
        c = blank_idx % d
        
        results = []
        # Potential shifts: Up, Down, Left, Right
        moves = []
        if r > 0:
            moves.append(blank_idx - d)
        if r < d - 1:
            moves.append(blank_idx + d)
        if c > 0:
            moves.append(blank_idx - 1)
        if c < d - 1:
            moves.append(blank_idx + 1)
            
        for target_idx in moves:
            # Swap blank (0) with the tile at target_idx
            lst = list(state)
            lst[blank_idx], lst[target_idx] = lst[target_idx], lst[blank_idx]
            results.append((tuple(lst), 1.0))
            
        return results

    def heuristic(self, state: Tuple[int, ...]) -> float:
        d = self.d
        total_dist = 0
        for curr_idx, val in enumerate(state):
            if val == 0:
                continue
            curr_r = curr_idx // d
            curr_c = curr_idx % d
            goal_r, goal_c = self._goal_positions[val]
            total_dist += abs(curr_r - goal_r) + abs(curr_c - goal_c)
        return float(total_dist)

    def is_solvable(self, board: Tuple[int, ...]) -> bool:
        """
        Check if the puzzle is solvable.
        """
        if len(board) != len(self._initial_board):
            raise ValueError("Board size does not match the domain instance size.")
            
        n = len(board)
        d = math.isqrt(n)
        if d * d != n:
            raise ValueError("Board size must be a perfect square.")
            
        def get_parity(b: Tuple[int, ...]) -> int:
            non_zeros = [x for x in b if x != 0]
            inversions = 0
            for i in range(len(non_zeros)):
                for j in range(i + 1, len(non_zeros)):
                    if non_zeros[i] > non_zeros[j]:
                        inversions += 1
            if d % 2 != 0:
                return inversions % 2
            else:
                blank_idx = b.index(0)
                row = blank_idx // d
                return (inversions + row) % 2
                
        return get_parity(board) == get_parity(self.goal_board)
