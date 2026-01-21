"""
Visualization functions for algorithm comparison.
"""

import matplotlib.pyplot as plt
import numpy as np

def plot_comparison(algorithms, costs, times):
    """
    Plot comparison of costs and times for different algorithms.
    
    Args:
        algorithms: List of algorithm names
        costs: List of path costs
        times: List of computation times
    """
    if len(algorithms) == 0:
        print("No data to plot")
        return
    
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8))
    
    # Bar positions
    x = np.arange(len(algorithms))
    width = 0.35
    
    # Plot costs
    bars1 = ax1.bar(x, costs, width, color='skyblue', edgecolor='black')
    ax1.set_ylabel('Path Cost', fontsize=12)
    ax1.set_title('Algorithm Comparison: Path Costs', fontsize=14, fontweight='bold')
    ax1.set_xticks(x)
    ax1.set_xticklabels(algorithms, rotation=45, ha='right')
    ax1.grid(True, alpha=0.3, axis='y')
    
    # Add value labels on bars
    for bar in bars1:
        height = bar.get_height()
        ax1.annotate(f'{height:.2f}',
                    xy=(bar.get_x() + bar.get_width() / 2, height),
                    xytext=(0, 3),  # 3 points vertical offset
                    textcoords="offset points",
                    ha='center', va='bottom', fontsize=9)
    
    # Plot times
    bars2 = ax2.bar(x, times, width, color='lightcoral', edgecolor='black')
    ax2.set_ylabel('Time (seconds)', fontsize=12)
    ax2.set_title('Algorithm Comparison: Computation Times', fontsize=14, fontweight='bold')
    ax2.set_xlabel('Algorithms', fontsize=12)
    ax2.set_xticks(x)
    ax2.set_xticklabels(algorithms, rotation=45, ha='right')
    ax2.grid(True, alpha=0.3, axis='y')
    
    # Add value labels on bars
    for bar in bars2:
        height = bar.get_height()
        ax2.annotate(f'{height:.3f}',
                    xy=(bar.get_x() + bar.get_width() / 2, height),
                    xytext=(0, 3),  # 3 points vertical offset
                    textcoords="offset points",
                    ha='center', va='bottom', fontsize=9)
    
    plt.tight_layout()
    plt.show()

def plot_path_comparison(paths_dict, env=None):
    """
    Plot multiple paths for comparison.
    
    Args:
        paths_dict: Dictionary of {algorithm_name: path}
        env: Environment for obstacles (optional)
    """
    fig, ax = plt.subplots(figsize=(10, 6))
    
    # Plot environment if provided
    if env:
        from ..environment.env import Env
        if isinstance(env, Env):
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
    
    # Plot paths
    colors = plt.cm.tab20(np.linspace(0, 1, len(paths_dict)))
    
    for (algo, path), color in zip(paths_dict.items(), colors):
        if path is not None and len(path) > 0:
            # Convert path to plottable format
            if isinstance(path, np.ndarray):
                if path.ndim == 2:
                    x, y = path[:, 0], path[:, 1]
                elif path.ndim == 1:
                    if len(path) % 2 == 0:
                        x, y = path[::2], path[1::2]
                    else:
                        continue
            elif isinstance(path, list):
                if all(isinstance(p, (list, tuple)) and len(p) == 2 for p in path):
                    x, y = zip(*path)
                else:
                    continue
            else:
                continue
            
            ax.plot(x, y, color=color, linewidth=2, label=algo, marker='o', markersize=3)
    
    # Add start and goal markers
    ax.plot(2, 2, 'bs', markersize=12, label='Start', zorder=5)
    ax.plot(49, 24, 'gs', markersize=12, label='Goal', zorder=5)
    
    ax.set_title('Path Planning Algorithms Comparison', fontsize=14, fontweight='bold')
    ax.set_xlabel('X', fontsize=12)
    ax.set_ylabel('Y', fontsize=12)
    ax.axis('equal')
    ax.grid(True, alpha=0.3)
    ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left')
    
    plt.tight_layout()
    plt.show()

def plot_cost_vs_time(algorithms, costs, times):
    """
    Plot cost vs time scatter plot.
    
    Args:
        algorithms: List of algorithm names
        costs: List of path costs
        times: List of computation times
    """
    fig, ax = plt.subplots(figsize=(10, 6))
    
    # Create scatter plot
    scatter = ax.scatter(times, costs, s=100, alpha=0.7, 
                        c=np.arange(len(algorithms)), cmap='viridis')
    
    # Add labels for each point
    for i, algo in enumerate(algorithms):
        ax.annotate(algo, (times[i], costs[i]), 
                   xytext=(5, 5), textcoords='offset points',
                   fontsize=9, alpha=0.8)
    
    ax.set_xlabel('Computation Time (seconds)', fontsize=12)
    ax.set_ylabel('Path Cost', fontsize=12)
    ax.set_title('Cost vs Time: Algorithm Performance', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3)
    
    # Add colorbar
    cbar = plt.colorbar(scatter)
    cbar.set_label('Algorithm Index', rotation=270, labelpad=15)
    
    plt.tight_layout()
    plt.show()

def plot_iteration_progress(iterations, costs_history, algorithm_names):
    """
    Plot cost vs iterations for multiple algorithms.
    
    Args:
        iterations: List of iteration numbers
        costs_history: List of lists, each containing cost history for an algorithm
        algorithm_names: List of algorithm names
    """
    fig, ax = plt.subplots(figsize=(10, 6))
    
    # Plot each algorithm's progress
    for i, (costs, name) in enumerate(zip(costs_history, algorithm_names)):
        if len(costs) == len(iterations):
            ax.plot(iterations, costs, linewidth=2, marker='o', 
                   markersize=4, label=name)
        else:
            # If costs length doesn't match iterations, use available points
            ax.plot(range(len(costs)), costs, linewidth=2, marker='o', 
                   markersize=4, label=name)
    
    ax.set_xlabel('Iterations', fontsize=12)
    ax.set_ylabel('Path Cost', fontsize=12)
    ax.set_title('Cost Convergence: Algorithm Progress', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3)
    ax.legend()
    
    # Set y-axis to start from 0
    ax.set_ylim(bottom=0)
    
    plt.tight_layout()
    plt.show()