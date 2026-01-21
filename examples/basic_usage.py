"""
Basic usage examples for the motion planning package.
"""

import matplotlib.pyplot as plt
from motion_planning.algorithms import VRM_Class
from motion_planning.environment import Env
from motion_planning.visualization.comparison_plots import plot_comparison

def example_vrm():
    """Example using the VRM algorithm."""
    print("Running VRM Algorithm Example...")
    
    # Define start and goal
    start = (2, 2)
    goal = (49, 24)
    
    # Create VRM planner
    vrm = VRM_Class(start, goal, step_len=0.8, goal_sample_rate=0.05, 
                   iter_max=5000, plot_nodes=False, print_nodes=False)
    
    # Run planning
    path, goal_found, cost, _, iterations, _, _, time_taken = vrm.planning()
    
    print(f"VRM Results:")
    print(f"  Goal found: {goal_found}")
    print(f"  Path cost: {cost:.2f}")
    print(f"  Iterations: {iterations}")
    print(f"  Time taken: {time_taken:.2f} ms")
    print(f"  Path length: {len(path)} nodes")
    
    # Plot results
    vrm.plot_grid("VRM Algorithm Result")
    if path and len(path) > 0:
        if hasattr(path, 'shape') and path.shape[1] == 2:
            plt.plot(path[:, 0], path[:, 1], 'r-', linewidth=2, label='VRM Path')
        else:
            # Convert to plottable format
            import numpy as np
            path_array = np.array(path)
            plt.plot(path_array[:, 0], path_array[:, 1], 'r-', linewidth=2, label='VRM Path')
    
    plt.legend()
    plt.show()

def example_algorithm_comparison():
    """Example comparing multiple algorithms."""
    print("\nRunning Algorithm Comparison Example...")
    
    # Simulated results for demonstration
    algorithms = ['VRM', 'RRT*', 'A*', 'Dijkstra', 'RRT-Connect']
    costs = [52.3, 53.1, 51.8, 52.0, 54.2]
    times = [1.2, 0.8, 0.1, 0.15, 0.9]
    
    # Plot comparison
    plot_comparison(algorithms, costs, times)
    
    # Create summary DataFrame
    import pandas as pd
    summary = pd.DataFrame({
        'Algorithm': algorithms,
        'Cost': costs,
        'Time': times,
        'Cost/Time Ratio': [c/t for c, t in zip(costs, times)]
    })
    
    print("\nAlgorithm Comparison Summary:")
    print(summary.to_string(index=False))

def example_custom_environment():
    """Example with custom environment."""
    print("\nRunning Custom Environment Example...")
    
    # Create environment with custom obstacles
    env = Env(environment_type=2)  # Complex environment
    
    # Add additional obstacles
    env.add_circle_obstacle(25, 15, 2.5)
    env.add_rectangle_obstacle(30, 20, 5, 3)
    
    # Plot environment
    fig, ax = plt.subplots(figsize=(8, 5))
    
    # Plot boundaries
    for (ox, oy, w, h) in env.obs_boundary:
        ax.add_patch(plt.Rectangle((ox, oy), w, h, 
                                  edgecolor='black', facecolor='black', fill=True))
    
    # Plot rectangular obstacles
    for (ox, oy, w, h) in env.obs_rectangle:
        ax.add_patch(plt.Rectangle((ox, oy), w, h, 
                                  edgecolor='black', facecolor='gray', fill=True))
    
    # Plot circular obstacles
    for (ox, oy, r) in env.obs_circle:
        ax.add_patch(plt.Circle((ox, oy), r, 
                               edgecolor='black', facecolor='gray', fill=True))
    
    ax.plot(2, 2, "bs", markersize=10, label="Start")
    ax.plot(49, 24, "gs", markersize=10, label="Goal")
    
    ax.set_title("Custom Environment with Added Obstacles")
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.axis("equal")
    ax.legend()
    ax.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.show()

def example_data_export():
    """Example of exporting results to files."""
    print("\nRunning Data Export Example...")
    
    from motion_planning.data_handling.data_writer import DataWriter
    
    # Create data writer
    writer = DataWriter(output_dir="example_results")
    
    # Example algorithm results
    algorithms_data = [
        {
            'algorithm': 'VRM',
            'success_rate': 0.95,
            'avg_cost': 52.3,
            'avg_time': 1.2,
            'min_cost': 51.8,
            'max_cost': 53.1,
            'avg_samples': 2450,
            'runs': [
                {'cost': 51.8, 'time': 1.1, 'samples': 2300, 'success': True},
                {'cost': 52.3, 'time': 1.2, 'samples': 2500, 'success': True},
                {'cost': 53.1, 'time': 1.3, 'samples': 2550, 'success': True}
            ]
        },
        {
            'algorithm': 'A*',
            'success_rate': 1.0,
            'avg_cost': 51.8,
            'avg_time': 0.1,
            'min_cost': 51.8,
            'max_cost': 51.8,
            'avg_samples': 0,
            'runs': [
                {'cost': 51.8, 'time': 0.1, 'samples': 0, 'success': True},
                {'cost': 51.8, 'time': 0.1, 'samples': 0, 'success': True}
            ]
        }
    ]
    
    # Export comparison data
    csv_file, excel_file = writer.write_algorithm_comparison(algorithms_data)
    print(f"Exported comparison data:")
    print(f"  CSV: {csv_file}")
    print(f"  Excel: {excel_file}")
    
    # Export path data (example)
    import numpy as np
    example_path = np.array([[2, 2], [10, 5], [20, 10], [30, 15], [40, 20], [49, 24]])
    path_file = writer.write_path_csv('example_path', example_path, 'VRM')
    print(f"  Path data: {path_file}")

def main():
    """Run all examples."""
    print("=" * 60)
    print("Motion Planning Package Examples")
    print("=" * 60)
    
    # Run examples
    example_vrm()
    example_algorithm_comparison()
    example_custom_environment()
    example_data_export()
    
    print("\n" + "=" * 60)
    print("All examples completed!")
    print("=" * 60)

if __name__ == "__main__":
    main()