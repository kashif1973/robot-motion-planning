from motion_planning.environment import Env

# Different environment types
env1 = Env(environment_type=1)  # Simple (paper environment)
env2 = Env(environment_type=2)  # Complex 1
env3 = Env(environment_type=3)  # Complex 2

# Custom workspace size
env = Env()
env.x_range = (0, 100)
env.y_range = (0, 50)