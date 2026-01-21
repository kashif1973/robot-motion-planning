from motion_planning.algorithms import VRM_Class
from motion_planning.environment import Env
import matplotlib.pyplot as plt

# Create environment
env = Env(environment_type=1)  # Simple environment

# Define start and goal
start = (2, 2)
goal = (49, 24)

# Create VRM planner
vrm = VRM_Class(start, goal, step_len=0.8, goal_sample_rate=0.05, 
               iter_max=5000, plot_nodes=False, print_nodes=False)

# Run planning
path, goal_found, cost, _, iterations, _, _, time_taken = vrm.planning()

print(f"Goal found: {goal_found}")
print(f"Path cost: {cost:.2f}")
print(f"Time: {time_taken:.2f} ms")

# Plot results
vrm.plot_grid("VRM Path Planning")
plt.show()