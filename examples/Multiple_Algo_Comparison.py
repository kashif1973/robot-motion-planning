from motion_planning.algorithms import VRM_Class, RrtStar, AStar
from motion_planning.visualization.comparison_plots import plot_comparison

# Test different algorithms
algorithms = ['VRM', 'RRT*', 'A*']
costs = []
times = []

# Run VRM
vrm = VRM_Class((2, 2), (49, 24), iter_max=1000)
_, _, cost, _, _, _, _, time_taken = vrm.planning()
costs.append(cost)
times.append(time_taken / 1000)  # Convert ms to seconds

# Run other algorithms similarly...

# Plot comparison
plot_comparison(algorithms, costs, times)