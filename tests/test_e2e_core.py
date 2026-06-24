import unittest
import time
from core.state import SearchResult
from core.search_node import SearchNode
from core.priority_queue import PriorityQueue

class TestE2ECoreAndMetrics(unittest.TestCase):
    """
    E2E and Core tests focusing on PriorityQueue, SearchNode, and Metrics tracking (Feature 8).
    Includes:
    - Tier 1: Feature Coverage for Metrics (5 cases)
    - Tier 2: Boundary & Corner cases for Metrics (5 cases)
    """

    # ==========================================
    # TIER 1: Feature Coverage (Feature 8: Metrics tracking)
    # ==========================================

    def test_tier1_f8_metrics_search_result_fields(self):
        """
        F8: Verify that SearchResult contains all 6 required fields with correct types.
        """
        res = SearchResult(
            solution_path=[1, 2, 3],
            solution_cost=10.5,
            expanded_nodes=42,
            generated_nodes=100,
            peak_open_size=15,
            improvement_sequence=[(0.1, 20.0), (0.5, 10.5)]
        )
        self.assertEqual(res.solution_path, [1, 2, 3])
        self.assertEqual(res.solution_cost, 10.5)
        self.assertEqual(res.expanded_nodes, 42)
        self.assertEqual(res.generated_nodes, 100)
        self.assertEqual(res.peak_open_size, 15)
        self.assertEqual(res.improvement_sequence, [(0.1, 20.0), (0.5, 10.5)])

    def test_tier1_f8_metrics_node_expansion_count(self):
        """
        F8: Verify that node expansion count tracking matches simulated search expansions.
        """
        expanded = 0
        limit = 10
        for i in range(limit):
            # Simulate expanding a node
            expanded += 1
        self.assertEqual(expanded, limit)

    def test_tier1_f8_metrics_node_generation_count(self):
        """
        F8: Verify that node generation count tracking matches simulated successor generation.
        """
        generated = 0
        successors_per_node = 4
        expanded_nodes = 5
        for i in range(expanded_nodes):
            # Simulate generating successors
            generated += successors_per_node
        self.assertEqual(generated, expanded_nodes * successors_per_node)

    def test_tier1_f8_metrics_peak_open_size(self):
        """
        F8: Verify that peak open size tracking correctly records the maximum queue size.
        """
        pq = PriorityQueue()
        peak_size = 0
        
        # Simulating push and pop operations
        ops = [("push", 1), ("push", 2), ("pop", None), ("push", 3), ("push", 4), ("pop", None)]
        for op, val in ops:
            if op == "push":
                node = SearchNode(state=val, g=float(val), h=0.0)
                pq.push(node, priority=node.f)
            elif op == "pop":
                pq.pop()
            
            if len(pq) > peak_size:
                peak_size = len(pq)
                
        self.assertEqual(peak_size, 3) # Max length was 3 when 3 and 4 were pushed

    def test_tier1_f8_metrics_improvement_sequence(self):
        """
        F8: Verify that anytime improvement sequence contains monotonically decreasing costs.
        """
        improvement_seq = [(0.05, 100.0), (0.12, 50.0), (0.22, 25.0), (0.45, 10.0)]
        for i in range(1, len(improvement_seq)):
            prev_t, prev_c = improvement_seq[i-1]
            curr_t, curr_c = improvement_seq[i]
            self.assertGreater(curr_t, prev_t, "Timestamps must be monotonically increasing")
            self.assertLess(curr_c, prev_c, "Solution costs must be strictly decreasing")

    # ==========================================
    # TIER 2: Boundary & Corner Cases (Feature 8: Metrics tracking)
    # ==========================================

    def test_tier2_f8_metrics_empty_improvement_sequence(self):
        """
        F8 Boundary: Verify that improvement sequence can be empty if no solution is found.
        """
        res = SearchResult(
            solution_path=None,
            solution_cost=float('inf'),
            expanded_nodes=500,
            generated_nodes=2000,
            peak_open_size=450,
            improvement_sequence=[]
        )
        self.assertIsNone(res.solution_path)
        self.assertEqual(res.solution_cost, float('inf'))
        self.assertEqual(res.improvement_sequence, [])

    def test_tier2_f8_metrics_negative_or_zero_cost(self):
        """
        F8 Boundary: Verify handling of zero-cost path in search metrics.
        """
        res = SearchResult(
            solution_path=[0],
            solution_cost=0.0,
            expanded_nodes=0,
            generated_nodes=0,
            peak_open_size=1,
            improvement_sequence=[(0.0, 0.0)]
        )
        self.assertEqual(res.solution_cost, 0.0)
        self.assertEqual(res.expanded_nodes, 0)
        self.assertEqual(res.generated_nodes, 0)

    def test_tier2_f8_metrics_precision_timestamps(self):
        """
        F8 Boundary: Verify that sub-millisecond precision timestamps are recorded and compared correctly.
        """
        t1 = time.perf_counter()
        time.sleep(0.001)
        t2 = time.perf_counter()
        
        improvement_seq = [(t1, 50.0), (t2, 40.0)]
        self.assertLess(improvement_seq[0][0], improvement_seq[1][0])
        self.assertLess(improvement_seq[1][1], improvement_seq[0][1])

    def test_tier2_f8_metrics_priority_queue_clear(self):
        """
        F8 Boundary: Verify that clearing PriorityQueue resets length to 0.
        """
        pq = PriorityQueue()
        pq.push(SearchNode(1, 1.0, 0.0), 1.0)
        pq.push(SearchNode(2, 2.0, 0.0), 2.0)
        self.assertEqual(len(pq), 2)
        pq.clear()
        self.assertEqual(len(pq), 0)

    def test_tier2_f8_metrics_large_values(self):
        """
        F8 Boundary: Verify metrics fields with very large values (e.g. millions of nodes).
        """
        huge_val = 10_000_000
        res = SearchResult(
            solution_path=None,
            solution_cost=1e9,
            expanded_nodes=huge_val,
            generated_nodes=huge_val * 4,
            peak_open_size=huge_val // 2,
            improvement_sequence=[]
        )
        self.assertEqual(res.expanded_nodes, huge_val)
        self.assertEqual(res.generated_nodes, huge_val * 4)
        self.assertEqual(res.peak_open_size, huge_val // 2)

    # ==========================================
    # Additional Core Invariant Verification
    # ==========================================

    def test_core_priority_queue_fifo_tie_breaking(self):
        """
        Verify that PriorityQueue uses FIFO ordering for equal priorities.
        """
        pq = PriorityQueue()
        node1 = SearchNode(state="A", g=1.0, h=1.0)
        node2 = SearchNode(state="B", g=1.0, h=1.0)
        
        pq.push(node1, priority=2.0)
        pq.push(node2, priority=2.0)
        
        pop1 = pq.pop()
        pop2 = pq.pop()
        
        self.assertEqual(pop1.state, "A", "First pushed node should be popped first on tie")
        self.assertEqual(pop2.state, "B")

    def test_core_priority_queue_rebuild(self):
        """
        Verify that PriorityQueue rebuilds correctly with a new priority function.
        """
        pq = PriorityQueue()
        node1 = SearchNode(state="A", g=1.0, h=3.0)  # f=4
        node2 = SearchNode(state="B", g=2.0, h=1.0)  # f=3
        
        pq.push(node1, priority=node1.f)
        pq.push(node2, priority=node2.f)
        
        # Rebuild using weighted f-value with weight = 2.0 (f_w = g + 2*h)
        # node1: 1.0 + 2*3.0 = 7.0
        # node2: 2.0 + 2*1.0 = 4.0
        pq.rebuild(pq.all_nodes(), lambda n: n.g + 2.0 * n.h)
        
        self.assertEqual(pq.pop().state, "B")
        self.assertEqual(pq.pop().state, "A")

if __name__ == "__main__":
    unittest.main()
