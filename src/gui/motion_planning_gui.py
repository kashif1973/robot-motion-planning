"""
GUI application for Robot Motion Planning Algorithms Comparison.
"""

import tkinter as tk
from tkinter import ttk, BooleanVar
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import numpy as np

from motion_planning.algorithms import (
    VRM_Class, Node, FMT, RrtConnect, RrtStarSmart, ExtendedRrt,
    DubinsRRTStar, BITStar, IRrtStar, RrtStar, Dijkstra, AStar,
    BidirectionalAStar, RTAAStar, RepeatedAStar
)
from motion_planning.environment import Env, Utils
from motion_planning.visualization.comparison_plots import plot_comparison
import motion_planning.data_handling.data_writer as data_writer_module

class MotionPlanningGUI:
    """Main GUI application for motion planning algorithms comparison."""
    
    def __init__(self, root):
        self.root = root
        self.root.title("Robot Motion Planning Algorithms Comparison")
        self.root.geometry("1400x700")
        self.root.configure(bg="light blue")
        
        # Initialize variables
        self.n_experiments = 1
        self.results = {
            'paths': {},
            'costs': {},
            'times': {},
            'samples': {}
        }
        
        # Algorithm names
        self.algorithms = [
            'VRM', 'FMT', 'RRT_Connect', 'RRT_Smart', 'Ext_RRT',
            'Dub_RRT', 'BIT', 'IRT', 'RRTStar', 'Dijkstra',
            'Astar', 'BASTAR', 'RTAA', 'RepAstar'
        ]
        
        # Initialize results dictionaries
        for algo in self.algorithms:
            self.results['paths'][algo] = None
            self.results['costs'][algo] = 0
            self.results['times'][algo] = 0
            self.results['samples'][algo] = 0
        
        self.setup_ui()
        
    def setup_ui(self):
        """Setup the user interface."""
        # Create main frames
        control_frame = tk.Frame(self.root, bg="light blue", padx=10, pady=10)
        control_frame.grid(row=0, column=0, sticky="nsew")
        
        results_frame = tk.Frame(self.root, bg="light blue", padx=10, pady=10)
        results_frame.grid(row=0, column=1, sticky="nsew")
        
        # Configure grid weights
        self.root.columnconfigure(0, weight=1)
        self.root.columnconfigure(1, weight=1)
        self.root.rowconfigure(0, weight=1)
        
        # Control Frame
        self.setup_control_frame(control_frame)
        
        # Results Frame
        self.setup_results_frame(results_frame)
        
    def setup_control_frame(self, parent):
        """Setup control panel frame."""
        # Title
        title_label = tk.Label(
            parent, text="Motion Planning Algorithms", 
            font=("Arial", 16, "bold"), bg="light blue"
        )
        title_label.grid(row=0, column=0, columnspan=4, pady=(0, 20))
        
        # Experiments configuration
        tk.Label(parent, text="# of Experiments:", 
                font=("Arial", 10), bg="light blue").grid(row=1, column=0, sticky="w")
        self.n_entry = tk.Entry(parent, width=10)
        self.n_entry.insert(0, "1")
        self.n_entry.grid(row=1, column=1, padx=5)
        
        update_btn = tk.Button(parent, text="Update", command=self.update_experiments,
                              bg="light green", font=("Arial", 10))
        update_btn.grid(row=1, column=2, padx=5)
        
        # Algorithm checkboxes frame
        checkbox_frame = tk.LabelFrame(parent, text="Algorithm Settings", 
                                      font=("Arial", 11, "bold"), bg="light blue")
        checkbox_frame.grid(row=2, column=0, columnspan=4, pady=10, sticky="ew")
        
        # Create checkboxes for each algorithm
        self.check_vars = {}
        row = 0
        col = 0
        
        algorithms_groups = [
            ["VRM", "FMT", "RRT_Connect", "RRT_Smart"],
            ["Ext_RRT", "Dub_RRT", "BIT", "IRT"],
            ["RRTStar", "Dijkstra", "Astar", "BASTAR"],
            ["RTAA", "RepAstar"]
        ]
        
        for group in algorithms_groups:
            group_frame = tk.Frame(checkbox_frame, bg="light blue")
            group_frame.grid(row=row, column=col, padx=10, pady=5, sticky="w")
            
            for i, algo in enumerate(group):
                var = BooleanVar()
                chk = tk.Checkbutton(group_frame, text=algo, variable=var,
                                    bg="light blue", font=("Arial", 9))
                chk.grid(row=i, column=0, sticky="w", pady=2)
                self.check_vars[algo] = var
                # Set default selections
                if algo in ["VRM", "RRTStar", "Astar"]:
                    var.set(True)
            
            col += 1
        
        # Action buttons
        button_frame = tk.Frame(parent, bg="light blue")
        button_frame.grid(row=3, column=0, columnspan=4, pady=20)
        
        buttons = [
            ("Run Selected", self.run_selected_algorithms, "green"),
            ("Run All", self.run_all_algorithms, "blue"),
            ("Plot Paths", self.plot_paths, "orange"),
            ("Plot Comparison", self.plot_comparison_chart, "purple"),
            ("Generate Obstacles", self.generate_obstacles, "brown"),
            ("Clear Results", self.clear_results, "red"),
            ("Exit", self.root.quit, "dark red")
        ]
        
        for i, (text, command, color) in enumerate(buttons):
            btn = tk.Button(button_frame, text=text, command=command,
                          bg=color, fg="white", font=("Arial", 10), 
                          width=15, height=2)
            btn.grid(row=i//2, column=i%2, padx=5, pady=5)
    
    def setup_results_frame(self, parent):
        """Setup results display frame."""
        # Results table
        columns = ("Algorithm", "Cost", "Time (s)", "Samples", "Status")
        self.tree = ttk.Treeview(parent, columns=columns, show="headings", height=20)
        
        for col in columns:
            self.tree.heading(col, text=col)
            self.tree.column(col, width=100)
        
        self.tree.grid(row=0, column=0, sticky="nsew")
        
        # Scrollbar
        scrollbar = ttk.Scrollbar(parent, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=scrollbar.set)
        scrollbar.grid(row=0, column=1, sticky="ns")
        
        # Configure grid
        parent.columnconfigure(0, weight=1)
        parent.rowconfigure(0, weight=1)
        
        # Status bar
        self.status_var = tk.StringVar()
        self.status_var.set("Ready")
        status_bar = tk.Label(parent, textvariable=self.status_var,
                            bg="light gray", fg="black", anchor="w",
                            font=("Arial", 10))
        status_bar.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(10, 0))
    
    def update_experiments(self):
        """Update number of experiments."""
        try:
            self.n_experiments = int(self.n_entry.get())
            self.status_var.set(f"Updated experiments to: {self.n_experiments}")
        except ValueError:
            self.status_var.set("Invalid number. Using default: 1")
            self.n_experiments = 1
    
    def run_algorithm(self, algorithm_name):
        """Run a specific algorithm."""
        self.status_var.set(f"Running {algorithm_name}...")
        self.root.update()
        
        x_start = (2, 2)
        x_goal = (49, 24)
        n = self.n_experiments
        
        try:
            if algorithm_name == "VRM":
                vrm = VRM_Class(x_start, x_goal, 0.8, 0.05, 5000, 
                               plot_nodes=False, print_nodes=False, write_data=False)
                path, cost, time_taken, _, samples = vrm.planning()
                self.results['paths']['VRM'] = path
                self.results['costs']['VRM'] = cost
                self.results['times']['VRM'] = time_taken
                self.results['samples']['VRM'] = samples
            
            elif algorithm_name == "RRTStar":
                # Placeholder - you need to implement or import
                path = [(2, 2), (49, 24)]
                cost = 52.0
                time_taken = 0.5
                samples = 1000
                self.results['paths']['RRTStar'] = path
                self.results['costs']['RRTStar'] = cost
                self.results['times']['RRTStar'] = time_taken
                self.results['samples']['RRTStar'] = samples
            
            elif algorithm_name == "Astar":
                # Placeholder
                path = [(2, 2), (49, 24)]
                cost = 51.5
                time_taken = 0.1
                samples = 0
                self.results['paths']['Astar'] = path
                self.results['costs']['Astar'] = cost
                self.results['times']['Astar'] = time_taken
                self.results['samples']['Astar'] = samples
            
            # Add more algorithm implementations here...
            
            # Update results table
            self.update_results_table(algorithm_name)
            self.status_var.set(f"Completed: {algorithm_name}")
            
        except Exception as e:
            self.status_var.set(f"Error in {algorithm_name}: {str(e)}")
    
    def run_selected_algorithms(self):
        """Run selected algorithms."""
        for algo, var in self.check_vars.items():
            if var.get():
                self.run_algorithm(algo)
    
    def run_all_algorithms(self):
        """Run all algorithms."""
        for algo in self.algorithms:
            self.run_algorithm(algo)
    
    def update_results_table(self, algorithm_name):
        """Update results in the table."""
        # Clear existing entry
        for item in self.tree.get_children():
            if self.tree.item(item, 'values')[0] == algorithm_name:
                self.tree.delete(item)
                break
        
        # Add new entry
        values = (
            algorithm_name,
            f"{self.results['costs'][algorithm_name]:.2f}",
            f"{self.results['times'][algorithm_name]:.3f}",
            str(self.results['samples'][algorithm_name]),
            "Completed"
        )
        self.tree.insert("", "end", values=values)
    
    def plot_paths(self):
        """Plot all computed paths."""
        if not any(self.results['paths'].values()):
            self.status_var.set("No paths to plot. Run algorithms first.")
            return
        
        env = Env()
        fig, ax = plt.subplots(figsize=(10, 6))
        
        # Plot environment
        for (ox, oy, w, h) in env.obs_boundary:
            ax.add_patch(plt.Rectangle((ox, oy), w, h, 
                                      edgecolor='black', facecolor='black', fill=True))
        
        for (ox, oy, w, h) in env.obs_rectangle:
            ax.add_patch(plt.Rectangle((ox, oy), w, h, 
                                      edgecolor='black', facecolor='gray', fill=True))
        
        for (ox, oy, r) in env.obs_circle:
            ax.add_patch(plt.Circle((ox, oy), r, 
                                   edgecolor='black', facecolor='gray', fill=True))
        
        # Plot start and goal
        ax.plot(2, 2, "bs", markersize=10, label="Start")
        ax.plot(49, 24, "gs", markersize=10, label="Goal")
        
        # Plot paths
        colors = ['blue', 'red', 'green', 'orange', 'purple', 
                 'brown', 'pink', 'gray', 'cyan', 'magenta',
                 'yellow', 'black', 'lightblue', 'lightgreen']
        
        for i, (algo, path) in enumerate(self.results['paths'].items()):
            if path is not None and len(path) > 0:
                if isinstance(path, np.ndarray):
                    if path.ndim == 2:
                        ax.plot(path[:, 0], path[:, 1], color=colors[i % len(colors)], 
                               linewidth=2, label=algo)
                    elif path.ndim == 1 and len(path) % 2 == 0:
                        x = path[::2]
                        y = path[1::2]
                        ax.plot(x, y, color=colors[i % len(colors)], 
                               linewidth=2, label=algo)
                elif isinstance(path, list):
                    if all(isinstance(p, (list, tuple)) for p in path):
                        x = [p[0] for p in path]
                        y = [p[1] for p in path]
                        ax.plot(x, y, color=colors[i % len(colors)], 
                               linewidth=2, label=algo)
        
        ax.set_title("Path Planning Results")
        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.axis("equal")
        ax.legend(bbox_to_anchor=(1.05, 1), loc='upper left')
        ax.grid(True)
        
        plt.tight_layout()
        plt.show()
        self.status_var.set("Displaying paths plot")
    
    def plot_comparison_chart(self):
        """Plot comparison chart of costs and times."""
        # Filter algorithms that have results
        algorithms = []
        costs = []
        times = []
        
        for algo in self.algorithms:
            if self.results['costs'][algo] > 0:
                algorithms.append(algo)
                costs.append(self.results['costs'][algo])
                times.append(self.results['times'][algo])
        
        if len(algorithms) == 0:
            self.status_var.set("No results to compare. Run algorithms first.")
            return
        
        plot_comparison(algorithms, costs, times)
        self.status_var.set("Displaying comparison chart")
    
    def generate_obstacles(self):
        """Generate and display obstacle environment."""
        env = Env()
        fig, ax = plt.subplots(figsize=(8, 5))
        
        # Plot environment
        for (ox, oy, w, h) in env.obs_boundary:
            ax.add_patch(plt.Rectangle((ox, oy), w, h, 
                                      edgecolor='black', facecolor='black', fill=True))
        
        for (ox, oy, w, h) in env.obs_rectangle:
            ax.add_patch(plt.Rectangle((ox, oy), w, h, 
                                      edgecolor='black', facecolor='gray', fill=True))
        
        for (ox, oy, r) in env.obs_circle:
            ax.add_patch(plt.Circle((ox, oy), r, 
                                   edgecolor='black', facecolor='gray', fill=True))
        
        ax.plot(2, 2, "bs", markersize=10, label="Start")
        ax.plot(49, 24, "gs", markersize=10, label="Goal")
        
        ax.set_title("Obstacle Environment")
        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.axis("equal")
        ax.legend()
        ax.grid(True)
        
        plt.tight_layout()
        plt.show()
        self.status_var.set("Displaying obstacle environment")
    
    def clear_results(self):
        """Clear all results."""
        for algo in self.algorithms:
            self.results['paths'][algo] = None
            self.results['costs'][algo] = 0
            self.results['times'][algo] = 0
            self.results['samples'][algo] = 0
        
        # Clear table
        for item in self.tree.get_children():
            self.tree.delete(item)
        
        self.status_var.set("All results cleared")

def main():
    """Main function to run the GUI application."""
    root = tk.Tk()
    app = MotionPlanningGUI(root)
    root.mainloop()

if __name__ == "__main__":
    main()