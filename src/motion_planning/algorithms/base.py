"""
Base classes for motion planning algorithms.
"""

import math

class Node:
    """Node class for path planning."""
    
    def __init__(self, n):
        self.x = n[0]
        self.y = n[1]
        self.parent = None
    
    def __repr__(self):
        return f"Node({self.x}, {self.y})"
    
    def __eq__(self, other):
        if isinstance(other, Node):
            return self.x == other.x and self.y == other.y
        return False
    
    def __hash__(self):
        return hash((self.x, self.y))
    
    @staticmethod
    def distance(node1, node2):
        """Calculate Euclidean distance between two nodes."""
        return math.hypot(node1.x - node2.x, node1.y - node2.y)
    
    @staticmethod
    def angle(node1, node2):
        """Calculate angle between two nodes."""
        return math.atan2(node2.y - node1.y, node2.x - node1.x)