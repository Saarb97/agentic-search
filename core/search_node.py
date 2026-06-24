from typing import Generic, List, Optional, TypeVar

State = TypeVar('State')

class SearchNode(Generic[State]):
    """
    Represents a node in the search space, tracking state, cost, and lineage.
    Optimized for memory efficiency via __slots__.
    """
    __slots__ = ('state', 'g', 'h', 'parent')

    def __init__(
        self,
        state: State,
        g: float,
        h: float,
        parent: Optional['SearchNode[State]'] = None
    ) -> None:
        self.state: State = state
        self.g: float = g
        self.h: float = h
        self.parent: Optional[SearchNode[State]] = parent

    @property
    def f(self) -> float:
        """Returns the standard unweighted f-value: f(n) = g(n) + h(n)."""
        return self.g + self.h

    def reconstruct_path(self) -> List[State]:
        """Reconstructs the path of states from the start state to this node."""
        path: List[State] = []
        curr: Optional[SearchNode[State]] = self
        while curr is not None:
            path.append(curr.state)
            curr = curr.parent
        path.reverse()
        return path

    def __repr__(self) -> str:
        return f"SearchNode(state={self.state}, g={self.g}, h={self.h}, f={self.f})"
