"""
Environment configuration for motion planning.
"""

class Env:
    """
    Environment with obstacles for path planning.
    """
    
    def __init__(self, environment_type=1):
        """
        Initialize environment.
        
        Args:
            environment_type: 1 for simple, 2 for complex, 3 for custom
        """
        self.x_range = (0, 50)
        self.y_range = (0, 30)
        self.obs_boundary = self._obs_boundary()
        self.obs_circle = self._obs_circle(environment_type)
        self.obs_rectangle = self._obs_rectangle(environment_type)
    
    @staticmethod
    def _obs_boundary():
        """Create boundary obstacles."""
        return [
            [0, 0, 1, 30],
            [0, 30, 50, 1],
            [1, 0, 50, 1],
            [50, 1, 1, 30]
        ]
    
    @staticmethod
    def _obs_rectangle(env_type=1):
        """Create rectangular obstacles based on environment type."""
        if env_type == 1:
            # Simple environment (used in paper)
            return [
                [20, 23, 12, 7],
                [20, 12, 12, 8],
                [20, 1, 12, 9],
            ]
        elif env_type == 2:
            # Complex environment 1
            return [
                [7, 9, 3, 16],
                [21, 26, 16, 2],
                [26, 3, 7, 12],
                [36, 9, 10, 7]
            ]
        elif env_type == 3:
            # Complex environment 2
            return [
                [14, 12, 8, 2],
                [18, 22, 8, 3],
                [26, 7, 2, 12],
                [32, 14, 10, 2]
            ]
        else:
            # Default to complex 1
            return [
                [7, 9, 3, 16],
                [21, 26, 16, 2],
                [26, 3, 7, 12],
                [36, 9, 10, 7]
            ]
    
    @staticmethod
    def _obs_circle(env_type=1):
        """Create circular obstacles based on environment type."""
        if env_type == 1:
            # Simple environment (used in paper)
            return [
                [7, 12, 3],
            ]
        else:
            # Complex environments
            return [
                [40, 22, 3],
                [10, 5, 2],
                [17, 10, 3],
                [27, 21, 3.5]
            ]
    
    def add_circle_obstacle(self, x, y, radius):
        """Add a new circular obstacle."""
        self.obs_circle.append([x, y, radius])
    
    def add_rectangle_obstacle(self, x, y, width, height):
        """Add a new rectangular obstacle."""
        self.obs_rectangle.append([x, y, width, height])
    
    def clear_obstacles(self):
        """Clear all obstacles (keep boundaries)."""
        self.obs_circle = []
        self.obs_rectangle = []