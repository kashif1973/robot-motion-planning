"""
Tests for the VRM algorithm.
"""

import unittest
import numpy as np
from motion_planning.algorithms import VRM_Class, Node
from motion_planning.environment import Env, Utils

class TestVRM(unittest.TestCase):
    """Test cases for VRM algorithm."""
    
    def setUp(self):
        """Set up test environment."""
        self.start = (2, 2)
        self.goal = (49, 24)
        self.env = Env(environment_type=1)  # Simple environment
    
    def test_node_creation(self):
        """Test Node class functionality."""
        node = Node((5, 10))
        self.assertEqual(node.x, 5)
        self.assertEqual(node.y, 10)
        self.assertIsNone(node.parent)
        
        # Test distance calculation
        node1 = Node((0, 0))
        node2 = Node((3, 4))
        distance = Node.distance(node1, node2)
        self.assertEqual(distance, 5.0)
    
    def test_vrm_initialization(self):
        """Test VRM class initialization."""
        vrm = VRM_Class(self.start, self.goal, iter_max=100)
        
        self.assertEqual(vrm.s_start.x, self.start[0])
        self.assertEqual(vrm.s_start.y, self.start[1])
        self.assertEqual(vrm.s_goal.x, self.goal[0])
        self.assertEqual(vrm.s_goal.y, self.goal[1])
        self.assertEqual(vrm.iter_max, 100)
        self.assertEqual(len(vrm.vertex), 1)
    
    def test_collision_detection(self):
        """Test collision detection utilities."""
        utils = Utils(self.env)
        
        # Test points inside obstacles
        node_in_circle = Node((7, 12))  # Inside circle obstacle
        self.assertTrue(utils.is_inside_obs(node_in_circle))
        
        node_in_rect = Node((25, 25))  # Inside rectangle obstacle
        self.assertTrue(utils.is_inside_obs(node_in_rect))
        
        # Test points outside obstacles
        node_free = Node((5, 5))
        self.assertFalse(utils.is_inside_obs(node_free))
    
    def test_path_smoothing(self):
        """Test path smoothing functionality."""
        # Create a simple zigzag path
        path = np.array([
            [2, 2],
            [10, 3],
            [15, 2],
            [20, 5],
            [25, 3],
            [30, 6],
            [35, 4],
            [40, 7],
            [45, 5],
            [49, 24]
        ])
        
        initial_cost = 85.0  # Approximate
        
        # Test smoothing
        smoothed_path, final_cost, smoothing_time, cost_history = VRM_Class.path_smooth(
            path, initial_cost, max_iterations=10
        )
        
        self.assertIsInstance(smoothed_path, np.ndarray)
        self.assertLessEqual(final_cost, initial_cost)
        self.assertGreater(len(cost_history), 0)
        self.assertGreater(smoothing_time, 0)
    
    def test_vrm_planning_smoke_test(self):
        """Smoke test for VRM planning (runs without errors)."""
        vrm = VRM_Class(self.start, self.goal, iter_max=100, 
                       plot_nodes=False, print_nodes=False)
        
        # Run a few iterations
        path, goal_found, cost, _, iterations, _, _, _ = vrm.planning()
        
        # Basic assertions
        self.assertIsInstance(path, list)
        self.assertIsInstance(goal_found, bool)
        self.assertIsInstance(cost, (int, float))
        self.assertIsInstance(iterations, int)
        
        # Cost should be non-negative
        self.assertGreaterEqual(cost, 0)
    
    def test_environment_configuration(self):
        """Test environment obstacle configuration."""
        env = Env(environment_type=2)  # Complex environment
        
        # Check obstacle counts
        self.assertGreater(len(env.obs_circle), 0)
        self.assertGreater(len(env.obs_rectangle), 0)
        self.assertEqual(len(env.obs_boundary), 4)  # Always 4 boundaries
        
        # Test adding obstacles
        initial_circle_count = len(env.obs_circle)
        env.add_circle_obstacle(10, 20, 2)
        self.assertEqual(len(env.obs_circle), initial_circle_count + 1)
        
        # Test clearing obstacles
        env.clear_obstacles()
        self.assertEqual(len(env.obs_circle), 0)
        self.assertEqual(len(env.obs_rectangle), 0)
        self.assertEqual(len(env.obs_boundary), 4)  # Boundaries remain

if __name__ == "__main__":
    unittest.main()