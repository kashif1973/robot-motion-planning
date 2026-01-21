from motion_planning.algorithms import VRM_Class
import numpy as np

# Create a path
path = np.array([
    [2, 2], [10, 3], [15, 2], [20, 5], [25, 3],
    [30, 6], [35, 4], [40, 7], [45, 5], [49, 24]
])

# Smooth the path
smoothed_path, final_cost, smoothing_time, cost_history = VRM_Class.path_smooth(
    path, initial_cost=85.0, max_iterations=20
)

print(f"Original cost: 85.0")
print(f"Smoothed cost: {final_cost:.2f}")
print(f"Improvement: {(85.0 - final_cost)/85.0*100:.1f}%")