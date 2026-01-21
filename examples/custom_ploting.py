import matplotlib.pyplot as plt
from motion_planning.environment import Env
from motion_planning.algorithms import VRM_Class

# Create custom plot
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

# Plot environment on first axis
env = Env()
for (ox, oy, w, h) in env.obs_rectangle:
    ax1.add_patch(plt.Rectangle((ox, oy), w, h, 
                               edgecolor='black', facecolor='gray'))

# Run algorithm and plot on second axis
vrm = VRM_Class((2, 2), (49, 24))
path, _, _, _, _, _, _, _ = vrm.planning()

if path and len(path) > 0:
    path_array = np.array(path)
    ax2.plot(path_array[:, 0], path_array[:, 1], 'b-', linewidth=2)

plt.tight_layout()
plt.show()