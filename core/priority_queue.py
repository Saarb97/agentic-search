import heapq
from typing import Any, Callable, Iterable, List, Tuple, Generic, TypeVar
from core.search_node import SearchNode

State = TypeVar('State')

class PriorityQueue(Generic[State]):
    """
    A priority queue implementation wrapping standard library heapq.
    Elements are stored as (priority, seq, node) tuples to ensure:
    1. Comparison is done primarily on priority.
    2. Sequence number resolves ties in FIFO order without comparing SearchNode/State.
    """

    def __init__(self) -> None:
        self._heap: List[Tuple[Any, int, SearchNode[State]]] = []
        self._seq: int = 0

    def push(self, node: SearchNode[State], priority: Any) -> None:
        """Pushes a node onto the queue with the given priority."""
        self._seq += 1
        heapq.heappush(self._heap, (priority, self._seq, node))

    def pop(self) -> SearchNode[State]:
        """Pops and returns the node with the lowest priority."""
        if not self._heap:
            raise IndexError("pop from an empty priority queue")
        return heapq.heappop(self._heap)[2]

    def peek(self) -> SearchNode[State]:
        """Returns the node with the lowest priority without removing it."""
        if not self._heap:
            raise IndexError("peek from an empty priority queue")
        return self._heap[0][2]

    def all_nodes(self) -> List[SearchNode[State]]:
        """Returns a list of all nodes currently in the queue (unordered)."""
        return [item[2] for item in self._heap]

    def clear(self) -> None:
        """Removes all elements from the priority queue."""
        self._heap.clear()
        self._seq = 0

    def rebuild(self, nodes: Iterable[SearchNode[State]], priority_fn: Callable[[SearchNode[State]], Any]) -> None:
        """
        Rebuilds the queue in O(N) time using new priorities.
        Useful for weight schedules in Anytime algorithms.
        """
        self._heap = []
        for node in nodes:
            self._seq += 1
            self._heap.append((priority_fn(node), self._seq, node))
        heapq.heapify(self._heap)

    def __len__(self) -> int:
        """Returns the number of elements in the priority queue."""
        return len(self._heap)
