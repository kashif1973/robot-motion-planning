"""
Utility functions for collision checking and geometry.
"""

import math
import numpy as np
from ..algorithms.base import Node

class Utils:
    """
    Utility class for collision checking and environment updates.
    """
    
    def __init__(self, env=None):
        """
        Initialize utilities.
        
        Args:
            env: Environment instance (optional)
        """
        self.delta = 0.5
        if env:
            self.obs_circle = env.obs_circle
            self.obs_rectangle = env.obs_rectangle
            self.obs_boundary = env.obs_boundary
        else:
            from .env import Env
            env = Env()
            self.obs_circle = env.obs_circle
            self.obs_rectangle = env.obs_rectangle
            self.obs_boundary = env.obs_boundary
    
    def update_obs(self, obs_cir, obs_bound, obs_rec):
        """Update obstacle lists."""
        self.obs_circle = obs_cir
        self.obs_boundary = obs_bound
        self.obs_rectangle = obs_rec
    
    def get_obs_vertex(self):
        """Get vertices of rectangular obstacles."""
        delta = self.delta
        obs_list = []
        
        for (ox, oy, w, h) in self.obs_rectangle:
            vertex_list = [
                [ox - delta, oy - delta],
                [ox + w + delta, oy - delta],
                [ox + w + delta, oy + h + delta],
                [ox - delta, oy + h + delta]
            ]
            obs_list.append(vertex_list)
        
        return obs_list
    
    def is_collision(self, start, end):
        """Check if line between start and end collides with obstacles."""
        if self.is_inside_obs(start) or self.is_inside_obs(end):
            return True
        
        o, d = self._get_ray(start, end)
        obs_vertex = self.get_obs_vertex()
        
        # Check rectangle collisions
        for (v1, v2, v3, v4) in obs_vertex:
            if self._is_intersect_rec(start, end, o, d, v1, v2):
                return True
            if self._is_intersect_rec(start, end, o, d, v2, v3):
                return True
            if self._is_intersect_rec(start, end, o, d, v3, v4):
                return True
            if self._is_intersect_rec(start, end, o, d, v4, v1):
                return True
        
        # Check circle collisions
        for (x, y, r) in self.obs_circle:
            if self._is_intersect_circle(o, d, [x, y], r):
                return True
        
        return False
    
    def is_inside_obs(self, node):
        """Check if node is inside any obstacle."""
        delta = self.delta
        
        # Check circles
        for (x, y, r) in self.obs_circle:
            if math.hypot(node.x - x, node.y - y) <= r + delta:
                return True
        
        # Check rectangles
        for (x, y, w, h) in self.obs_rectangle:
            if (0 <= node.x - (x - delta) <= w + 2 * delta and
                0 <= node.y - (y - delta) <= h + 2 * delta):
                return True
        
        # Check boundaries
        for (x, y, w, h) in self.obs_boundary:
            if (0 <= node.x - (x - delta) <= w + 2 * delta and
                0 <= node.y - (y - delta) <= h + 2 * delta):
                return True
        
        return False
    
    def _is_intersect_rec(self, start, end, o, d, a, b):
        """Check intersection with rectangle edge."""
        v1 = [o[0] - a[0], o[1] - a[1]]
        v2 = [b[0] - a[0], b[1] - a[1]]
        v3 = [-d[1], d[0]]
        
        div = np.dot(v2, v3)
        if div == 0:
            return False
        
        t1 = np.linalg.norm(np.cross(v2, v1)) / div
        t2 = np.dot(v1, v3) / div
        
        if t1 >= 0 and 0 <= t2 <= 1:
            shot = Node((o[0] + t1 * d[0], o[1] + t1 * d[1]))
            dist_obs = self._get_dist(start, shot)
            dist_seg = self._get_dist(start, end)
            return dist_obs <= dist_seg
        
        return False
    
    def _is_intersect_circle(self, o, d, a, r):
        """Check intersection with circle."""
        d2 = np.dot(d, d)
        delta = self.delta
        
        if d2 == 0:
            return False
        
        t = np.dot([a[0] - o[0], a[1] - o[1]], d) / d2
        
        if 0 <= t <= 1:
            shot = Node((o[0] + t * d[0], o[1] + t * d[1]))
            if self._get_dist(shot, Node(a)) <= r + delta:
                return True
        
        return False
    
    @staticmethod
    def _get_ray(start, end):
        """Get ray from start to end."""
        orig = [start.x, start.y]
        direc = [end.x - start.x, end.y - start.y]
        return orig, direc
    
    @staticmethod
    def _get_dist(start, end):
        """Get distance between two nodes."""
        return math.hypot(end.x - start.x, end.y - start.y)