#!/usr/bin/env python3
"""
Script to run the motion planning GUI application.
"""

import sys
import os

# Add the src directory to the Python path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from gui.motion_planning_gui import main

if __name__ == "__main__":
    main()