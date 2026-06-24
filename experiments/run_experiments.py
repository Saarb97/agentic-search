import os
import sys
import time
import random
import math
from typing import List, Tuple, Dict, Any, Optional

# Add the project root to sys.path to allow importing from core, domains, algorithms
project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if project_root not in sys.path:
    sys.path.insert(0, project_root)

# Import domains
from domains.grid import GridDomain
from domains.sliding_tile import SlidingTileDomain

# Import algorithms
from algorithms.astar import AStar, WeightedAStar
from algorithms.awa import AnytimeWeightedAStar
from algorithms.ara import AnytimeRepairingAStar
from algorithms.rewa import RestartingWeightedAStar

# Attempt to import matplotlib for plotting
try:
    import matplotlib
    matplotlib.use('Agg')  # Non-interactive backend
    import matplotlib.pyplot as plt
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False

# ==========================================
# 1. Benchmark Instance Definitions
# ==========================================

# 20x20 Grid maps
GRID_MAPS = {
    "open": [
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "....................",
        "...................."
    ],
    "cluttered": [
        "....#....#....#.....",
        "....#....#....#.....",
        "....#....#....#.....",
        "....#....#....#.....",
        "....................",
        "....#....#....#.....",
        "....#....#....#.....",
        "....#....#....#.....",
        "....#....#....#.....",
        "....................",
        "....#....#....#.....",
        "....#....#....#.....",
        "....#....#....#.....",
        "....#....#....#.....",
        "....................",
        "....#....#....#.....",
        "....#....#....#.....",
        "....#....#....#.....",
        "....#....#....#.....",
        "...................."
    ],
    "maze": [
        ".#....#....#....#...",
        ".#.##.#.##.#.##.#.#.",
        ".#.#..#..#..#..#..#.",
        ".#.#.##.#.##.#.##.#.",
        "...#....#....#....#.",
        "#########.#########.",
        "..................#.",
        ".##################.",
        ".#..................",
        ".#.################.",
        ".#.#..............#.",
        ".#.#.############.#.",
        ".#.#.#..........#.#.",
        ".#.#.#.########.#.#.",
        ".#.#.#.#......#.#.#.",
        ".#.#.#.#.####.#.#.#.",
        ".#.#.#.#.#..#.#.#.#.",
        ".#.#.#.#.##.#.#.#.#.",
        "....................",
        "####################"
    ]
}

GRID_INSTANCES = [
    # (map_type, start, goal, name)
    ("open", (2, 2), (5, 5), "Open_Short"),
    ("open", (2, 2), (10, 10), "Open_Medium"),
    ("open", (1, 1), (18, 18), "Open_Long"),
    
    ("cluttered", (0, 0), (3, 0), "Cluttered_Short"),
    ("cluttered", (0, 0), (8, 0), "Cluttered_Medium"),
    ("cluttered", (0, 0), (18, 18), "Cluttered_Long"),
    
    ("maze", (0, 0), (0, 4), "Maze_Short"),
    ("maze", (0, 0), (8, 8), "Maze_Medium"),
    ("maze", (0, 0), (18, 0), "Maze_Long")
]

def generate_8_puzzle_instances() -> List[Tuple[int, ...]]:
    """
    Generates 5 solvable 8-puzzle instances of different optimal depths
    by performing a BFS backwards from the goal state.
    """
    goal = (0, 1, 2, 3, 4, 5, 6, 7, 8)
    domain = SlidingTileDomain(goal)
    
    queue = [(goal, 0)]
    visited = {goal: 0}
    
    # We target optimal depths: 4, 8, 12, 16, 20
    target_depths = [4, 8, 12, 16, 20]
    instances = {}
    
    idx = 0
    while idx < len(queue) and len(instances) < len(target_depths):
        state, depth = queue[idx]
        idx += 1
        
        if depth in target_depths and depth not in instances:
            instances[depth] = state
            
        for succ_state, _ in domain.successors(state):
            if succ_state not in visited:
                visited[succ_state] = depth + 1
                queue.append((succ_state, depth + 1))
                
    return [instances[d] for d in sorted(target_depths)]

def generate_15_puzzle_instances() -> List[Tuple[int, ...]]:
    """
    Generates 3 solvable 15-puzzle instances using random walks from the goal.
    """
    random.seed(42)
    goal = tuple(range(16))
    domain = SlidingTileDomain(goal)
    
    instances = []
    # Run walks of length 6, 12, 18
    for walk_len in [6, 12, 18]:
        curr = goal
        visited = {curr}
        for _ in range(walk_len):
            succs = [s for s, _ in domain.successors(curr) if s not in visited]
            if not succs:
                succs = [s for s, _ in domain.successors(curr)]
            curr = random.choice(succs)
            visited.add(curr)
        instances.append(curr)
    return instances

# ==========================================
# 2. Experiment Execution
# ==========================================

def run_experiment_on_instance(domain: Any, alg_name: str, exp_limit: int = 100000) -> Dict[str, Any]:
    """Runs a specific algorithm on a domain and returns the SearchResult metrics."""
    if alg_name == "A*":
        searcher = AStar(domain)
    elif alg_name == "WA* (1.5)":
        searcher = WeightedAStar(domain, weight=1.5)
    elif alg_name == "WA* (2.0)":
        searcher = WeightedAStar(domain, weight=2.0)
    elif alg_name == "WA* (3.0)":
        searcher = WeightedAStar(domain, weight=3.0)
    elif alg_name == "AWA* (3.0)":
        searcher = AnytimeWeightedAStar(domain, weight=3.0)
    elif alg_name == "ARA* (3.0)":
        searcher = AnytimeRepairingAStar(domain, w0=3.0, w_min=1.0, delta_w=0.5)
    elif alg_name == "ReWA* (3.0)":
        searcher = RestartingWeightedAStar(domain, weight_schedule=[3.0, 2.5, 2.0, 1.5, 1.0])
    else:
        raise ValueError(f"Unknown algorithm: {alg_name}")

    searcher.set_expansion_limit(exp_limit)
    
    t_start = time.perf_counter()
    result = searcher.search()
    t_end = time.perf_counter()
    
    runtime = t_end - t_start
    
    return {
        "cost": result.solution_cost,
        "expanded": result.expanded_nodes,
        "generated": result.generated_nodes,
        "peak_open": result.peak_open_size,
        "runtime": runtime,
        "improvement_sequence": result.improvement_sequence
    }

def main():
    print("Initializing directories...")
    os.makedirs(os.path.join(project_root, "experiments"), exist_ok=True)
    
    print("Generating Sliding-Tile Puzzle instances...")
    tile8_instances = generate_8_puzzle_instances()
    tile15_instances = generate_15_puzzle_instances()
    
    algorithms = [
        "A*",
        "WA* (1.5)",
        "WA* (2.0)",
        "WA* (3.0)",
        "AWA* (3.0)",
        "ARA* (3.0)",
        "ReWA* (3.0)"
    ]
    
    # Grid results structure: instance_name -> alg_name -> metrics
    grid_results = {}
    print("\n--- Running Grid Benchmarks ---")
    for map_type, start, goal, inst_name in GRID_INSTANCES:
        print(f"Running on Grid instance: {inst_name}...")
        grid_results[inst_name] = {}
        domain = GridDomain(GRID_MAPS[map_type], start, goal, allow_diagonal=True)
        
        for alg in algorithms:
            res = run_experiment_on_instance(domain, alg)
            grid_results[inst_name][alg] = res
            print(f"  {alg:12s} | Cost: {res['cost']:6.2f} | Exp: {res['expanded']:6d} | Gen: {res['generated']:6d} | Time: {res['runtime']:.4f}s")
            
    # Sliding Tile 8-puzzle results
    tile8_results = {}
    print("\n--- Running 8-Puzzle Benchmarks ---")
    for idx, inst in enumerate(tile8_instances):
        inst_name = f"8-Puzzle_Depth_{(idx+1)*4}"
        print(f"Running on 8-puzzle instance: {inst_name}...")
        tile8_results[inst_name] = {}
        domain = SlidingTileDomain(inst)
        
        for alg in algorithms:
            res = run_experiment_on_instance(domain, alg)
            tile8_results[inst_name][alg] = res
            print(f"  {alg:12s} | Cost: {res['cost']:6.2f} | Exp: {res['expanded']:6d} | Gen: {res['generated']:6d} | Time: {res['runtime']:.4f}s")
            
    # Sliding Tile 15-puzzle results
    tile15_results = {}
    print("\n--- Running 15-Puzzle Benchmarks ---")
    for idx, inst in enumerate(tile15_instances):
        inst_name = f"15-Puzzle_Walk_{[6, 12, 18][idx]}"
        print(f"Running on 15-puzzle instance: {inst_name}...")
        tile15_results[inst_name] = {}
        domain = SlidingTileDomain(inst)
        
        for alg in algorithms:
            res = run_experiment_on_instance(domain, alg)
            tile15_results[inst_name][alg] = res
            print(f"  {alg:12s} | Cost: {res['cost']:6.2f} | Exp: {res['expanded']:6d} | Gen: {res['generated']:6d} | Time: {res['runtime']:.4f}s")

    # ==========================================
    # 3. Plotting Results
    # ==========================================
    if not HAS_MATPLOTLIB:
        print("\nWARNING: matplotlib is not installed. Plots could not be generated.")
        print("Experiment run completed successfully (results printed to console).")
        return

    print("\nGenerating plots...")
    
    # Plot anytime curves for key instances
    # Let's pick 'Grid: Maze_Long' and '8-Puzzle_Depth_20'
    anytime_algs = ["AWA* (3.0)", "ARA* (3.0)", "ReWA* (3.0)"]
    
    # Grid anytime curve
    plt.figure(figsize=(10, 6))
    grid_key = "Maze_Long"
    found_anytime_grid = False
    for alg in anytime_algs:
        seq = grid_results[grid_key][alg]["improvement_sequence"]
        if seq:
            found_anytime_grid = True
            times, costs = zip(*seq)
            # Add initial step to make curve step-like
            plt.step(times, costs, where='post', label=alg, marker='o')
    if found_anytime_grid:
        plt.title(f"Anytime Solution Cost Profile ({grid_key})")
        plt.xlabel("Elapsed Time (seconds)")
        plt.ylabel("Solution Path Cost")
        plt.grid(True)
        plt.legend()
        plt.savefig(os.path.join(project_root, "experiments", "grid_anytime_curve.png"))
        print("Saved experiments/grid_anytime_curve.png")
    plt.close()
    
    # Sliding Tile anytime curve
    plt.figure(figsize=(10, 6))
    tile_key = "8-Puzzle_Depth_20"
    found_anytime_tile = False
    for alg in anytime_algs:
        seq = tile8_results[tile_key][alg]["improvement_sequence"]
        if seq:
            found_anytime_tile = True
            times, costs = zip(*seq)
            plt.step(times, costs, where='post', label=alg, marker='o')
    if found_anytime_tile:
        plt.title(f"Anytime Solution Cost Profile ({tile_key})")
        plt.xlabel("Elapsed Time (seconds)")
        plt.ylabel("Solution Path Cost")
        plt.grid(True)
        plt.legend()
        plt.savefig(os.path.join(project_root, "experiments", "sliding_tile_anytime_curve.png"))
        print("Saved experiments/sliding_tile_anytime_curve.png")
    plt.close()
    
    # Comparison bar charts
    # We want charts comparing path cost, expansions, generated nodes, peak open size, and runtime
    # Let's average these metrics across all instances for Grid and Sliding-Tile
    
    def generate_averaged_comparison(results_dict, domain_name):
        metrics = ["cost", "expanded", "generated", "peak_open", "runtime"]
        titles = ["Final Path Cost", "Total Node Expansions", "Total Generated Nodes", "Peak OPEN Size", "Runtime (s)"]
        
        fig, axes = plt.subplots(3, 2, figsize=(14, 15))
        axes = axes.ravel()
        
        for m_idx, metric in enumerate(metrics):
            ax = axes[m_idx]
            values = []
            for alg in algorithms:
                # Average metric value over all instances in results_dict
                total = 0.0
                count = 0
                for inst_name in results_dict:
                    val = results_dict[inst_name][alg][metric]
                    if val != float('inf'):
                        total += val
                        count += 1
                avg = total / count if count > 0 else 0.0
                values.append(avg)
                
            bars = ax.bar(algorithms, values, color=['navy', 'blue', 'dodgerblue', 'skyblue', 'green', 'orange', 'red'])
            ax.set_title(titles[m_idx])
            ax.set_xticks(range(len(algorithms)))
            ax.set_xticklabels(algorithms, rotation=30, ha="right")
            ax.grid(axis='y', linestyle='--', alpha=0.7)
            
            # Label bars with values
            for bar in bars:
                height = bar.get_height()
                if height >= 1000:
                    label = f"{height/1000:.1f}k"
                elif height >= 10:
                    label = f"{height:.1f}"
                else:
                    label = f"{height:.4f}"
                ax.annotate(label,
                            xy=(bar.get_x() + bar.get_width() / 2, height),
                            xytext=(0, 3),  # 3 points vertical offset
                            textcoords="offset points",
                            ha='center', va='bottom', fontsize=8)
                            
        # Disable the unused subplot (6th one)
        axes[5].axis('off')
        
        plt.suptitle(f"Algorithm Performance Comparison - Averaged over {domain_name} Instances", fontsize=16, weight='bold')
        plt.tight_layout(rect=[0, 0, 1, 0.96])
        
        filename = f"{domain_name.lower().replace('-', '_')}_comparison.png"
        plt.savefig(os.path.join(project_root, "experiments", filename))
        print(f"Saved experiments/{filename}")
        plt.close()
        
    generate_averaged_comparison(grid_results, "Grid")
    # Combine tile8 and tile15 for sliding tile comparison
    all_tile_results = {**tile8_results, **tile15_results}
    generate_averaged_comparison(all_tile_results, "Sliding-Tile")

if __name__ == "__main__":
    main()
