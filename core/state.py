from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Generic, List, Optional, Tuple, TypeVar

State = TypeVar('State')

class Domain(ABC, Generic[State]):
    """
    Abstract Base Class defining the contract for search domains.
    Concrete domains must specify the state type and implement goal check,
    successor generation, and heuristic calculation.
    """

    @abstractmethod
    def initial_state(self) -> State:
        """Returns the starting state of the search problem."""
        pass

    @abstractmethod
    def is_goal(self, state: State) -> bool:
        """Returns True if the given state is a goal state, False otherwise."""
        pass

    @abstractmethod
    def successors(self, state: State) -> List[Tuple[State, float]]:
        """
        Generates successor states and the transition cost to each.
        Returns a list of tuples: (successor_state, step_cost).
        """
        pass

    @abstractmethod
    def heuristic(self, state: State) -> float:
        """Returns the heuristic estimate from the given state to the goal."""
        pass


@dataclass
class SearchResult(Generic[State]):
    """
    Standardized dataclass encapsulating the metrics and solution path
    returned by any search algorithm.
    """
    solution_path: Optional[List[State]]
    solution_cost: float
    expanded_nodes: int
    generated_nodes: int
    peak_open_size: int
    improvement_sequence: List[Tuple[float, float]]  # List of (time_in_seconds, solution_cost)
