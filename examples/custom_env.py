from motion_planning.environment import Env

# Create custom environment
env = Env(environment_type=2)  # Complex environment

# Add custom obstacles
env.add_circle_obstacle(25, 15, 3)
env.add_rectangle_obstacle(30, 20, 8, 4)

# Clear existing obstacles
env.clear_obstacles()

# Add completely custom obstacle set
env.obs_circle = [[10, 10, 2], [40, 20, 3]]
env.obs_rectangle = [[15, 15, 5, 3], [35, 10, 6, 4]]