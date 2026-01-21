# Installation Guide

## Prerequisites

- Python 3.8 or higher
- pip (Python package installer)

## Installation Methods

### Method 1: Install from GitHub (Recommended)

```bash
# Clone the repository
git clone https://github.com/yourusername/robot-motion-planning.git
cd robot-motion-planning

# Install in development mode
pip install -e .

## Method 2: Install via pip (When published)
pip install robot-motion-planning

## Method 3: Manual Installation
# Clone repository
git clone https://github.com/yourusername/robot-motion-planning.git
cd robot-motion-planning

# Install dependencies
pip install -r requirements.txt

# Install package
python setup.py install

## For development and contributions:
git clone https://github.com/yourusername/robot-motion-planning.git
cd robot-motion-planning

# Create virtual environment (optional but recommended)
python -m venv venv
source venv/bin/activate  # On Windows: venv\Scripts\activate

# Install in development mode with testing dependencies
pip install -e .[dev]

# Run tests
pytest tests/

## To verify the installation:
import motion_planning
print(motion_planning.__version__)

# Test VRM algorithm
from motion_planning.algorithms import VRM_Class
vrm = VRM_Class((2, 2), (49, 24))
print("VRM algorithm imported successfully!")

## Troubleshooting
## Common Issues
# 1. ImportError: No module named 'tkinter'
    # On Ubuntu/Debian: sudo apt-get install python3-tk
    # On Fedora: sudo dnf install python3-tkinter
    # On macOS: Comes pre-installed with Python
    # On Windows: Comes pre-installed with Python

# 2. Matplotlib backend issues
import matplotlib
matplotlib.use('TkAgg')  # Set backend before importing pyplot

# 3. Missing dependencies
pip install --upgrade pip
pip install --force-reinstall -r requirements.txt

# Getting Help
    # If you encounter issues:
    # Check the GitHub Issues
    # Create a new issue with your error message and system information

    ### **docs/usage.md**
    ```markdown
    # Usage Guide

    ## Quick Start

    ### Running the GUI Application

    ```bash
    # After installation
    motion-planning-gui

    # Or run directly
    python src/gui/motion_planning_gui.py

# How to Use This Structure
mkdir -p robot-motion-planning/{src/motion_planning/{algorithms,environment,visualization,data_handling,path_smoothing},src/gui,tests,examples,data,docs,scripts}
# Copy all the files to their respective directories
# Install the package:
cd robot-motion-planning
pip install -e .

# Run the GUI:
python scripts/run_gui.py
# or
motion-planning-gui
# Test the package:
pytest tests/
