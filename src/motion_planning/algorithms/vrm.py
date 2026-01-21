"""
Modified Simulated Annealing (VRM) path planning algorithm.
Original implementation with improvements.
"""

import os
import sys
import math
import random
import time
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.patches import Rectangle

sys.path.append(os.path.dirname(os.path.abspath(__file__)) + "/../../../")

from .base import Node
from ..environment import Env, Utils

class VRM_Class:
    """
    Variable Random Method (VRM) / Modified Simulated Annealing for path planning.
    """
    
    def __init__(self, s_start, s_goal, step_len=0.8, goal_sample_rate=0.05, 
                 iter_max=5000, plot_nodes=False, print_nodes=False, write_data=False):
        """
        Initialize VRM planner.
        
        Args:
            s_start: Start position (x, y)
            s_goal: Goal position (x, y)
            step_len: Step length for straight movements
            goal_sample_rate: Probability to sample goal
            iter_max: Maximum iterations
            plot_nodes: Whether to plot nodes during planning
            print_nodes: Whether to print node information
            write_data: Whether to write planning data
        """
        self.s_start = Node(s_start)
        self.s_goal = Node(s_goal)
        self.step_len = step_len
        self.goal_sample_rate = goal_sample_rate
        self.iter_max = iter_max
        self.V1 = [self.s_start]
        self.V2 = [self.s_goal]
        self.vertex = [self.s_start]
        self.plot_nodes = plot_nodes
        self.print_nodes = print_nodes
        self.write_data = write_data
        
        self.env = Env()
        self.utils = Utils()
        
        self.x_range = self.env.x_range
        self.y_range = self.env.y_range
        self.obs_circle = self.env.obs_circle
        self.obs_rectangle = self.env.obs_rectangle
        self.obs_boundary = self.env.obs_boundary
        
        # Calculate workspace metrics
        work_space_area = (self.x_range[1] - self.x_range[0] - 2) * (self.y_range[1] - self.y_range[0] - 2)
        self.obs_area = sum([math.pi * r**2 for (_, _, r) in self.obs_circle]) + \
                       sum([width * height for (_, _, width, height) in self.obs_rectangle])
        self.obs_density = self.obs_area / work_space_area * 100
        
        print(f'No of circular Obstacles: {len(self.obs_circle)}, '
              f'Rectangular Obstacles: {len(self.obs_rectangle)}, '
              f'Obstacle Area: {self.obs_area:.2f}, '
              f'Obstacle Density: {self.obs_density:.1f}%')
        
        if self.plot_nodes:
            self.fig, self.ax = plt.subplots()
    
    def planning(self):
        """Main planning loop for VRM algorithm."""
        rad_str, GOAL_RADIUS, goal, path, cost, T, temperature, ii, acc_j, band_i, cl, wt_init, fact, fact_d, delta_i, wt, band, band_limit = self._load_parameters()
        
        i = 0
        data = []
        if self.write_data:
            data.append([ii, self.vertex[ii].x, self.vertex[ii].y, band, delta_i, 
                        temperature, 0, acc_j, i, fact, fact_d, wt_init, wt, 
                        band_i, band_limit])
        
        st_time = time.time()
        
        for i in range(self.iter_max):
            r_find, GOAL = False, False
            nn = self.vertex[ii]
            rand, Is_InRange, Is_collision, d_r = self._range_straight(rad_str, goal, nn)
            
            if d_r < GOAL_RADIUS:
                # Goal reached
                c = math.hypot(rand.x - nn.x, rand.y - nn.y)
                cost += c
                c = math.hypot(rand.x - goal.x, rand.y - goal.y)
                cost += c
                
                if self.plot_nodes:
                    plt.plot([nn.x, rand.x], [nn.y, rand.y], "-g")
                    plt.pause(0.00000000001)
                
                r_find, GOAL = True, True
                self.vertex.append(rand)
                T.append(temperature)
                
                if self.write_data:
                    data.append([ii+1, self.V2[0].x, self.V2[0].y, band, delta_i, 
                                temperature, 0, acc_j, i, fact, fact_d, wt_init, 
                                wt, band_i, band_limit])
                
                path.append(np.array([self.V2[0].x, self.V2[0].y]))
                temp_time = (time.time() - st_time) * 1000
                return path, GOAL, cost, T, i, acc_j, data, temp_time
            
            elif Is_InRange and not Is_collision:
                # Straight movement possible
                c = math.hypot(rand.x - nn.x, rand.y - nn.y)
                cost += c
                self.vertex.append(rand)
                T.append(temperature)
                
                if self.print_nodes:
                    print(f'Straight Node# {ii}; coord ({rand.x},{rand.y}); cost {cost:.2f}')
                
                r_find, GOAL = True, False
                band = band_i
                
                if self.write_data:
                    data.append([ii, self.vertex[ii].x, self.vertex[ii].y, band, 
                                delta_i, temperature, 0, acc_j, i, fact, fact_d, 
                                wt_init, wt, band_i, band_limit])
                
                ii += 1
            
            else:
                # Need random exploration
                j = 0
                band, temperature, wt, delta = self._annealing(j, temperature, band_i, 
                                                              band, band_limit, wt, 
                                                              wt_init, fact, fact_d, delta_i)
                
                while not r_find and not GOAL:
                    j += 1
                    Is_InRange, rand_c, Is_coll = self._range(cl, nn, band)
                    d_r = math.hypot(goal.x - rand_c.x, goal.y - rand_c.y)
                    
                    if d_r < GOAL_RADIUS:
                        # Goal found in random search
                        GOAL = True
                        r_find = True
                        self.vertex.append(rand_c)
                        T.append(temperature)
                        c = math.hypot(rand.x - nn.x, rand.y - nn.y)
                        cost += c
                        
                        if self.plot_nodes:
                            plt.plot([nn.x, rand.x], [nn.y, rand.y], "-g")
                            plt.pause(1)
                        
                        if self.write_data:
                            data.append([ii, self.vertex[ii].x, self.vertex[ii].y, 
                                        band, delta, temperature, j, acc_j, i, 
                                        fact, fact_d, wt_init, wt, band_i, band_limit])
                            data.append([ii+1, self.V2[0].x, self.V2[0].y, band, 
                                        delta_i, temperature, 0, acc_j, i, fact, 
                                        fact_d, wt_init, wt, band_i, band_limit])
                        
                        path.append(np.array([self.V2[0].x, self.V2[0].y]))
                        temp_time = (time.time() - st_time) * 1000
                        return path, GOAL, cost, T, i, acc_j, data, temp_time
                    
                    if Is_InRange and not Is_coll:
                        d_p = math.hypot(goal.x - nn.x, goal.y - nn.y)
                        if d_r > GOAL_RADIUS and d_r < (d_p + delta):
                            rand = rand_c
                            r_find = True
                            self.vertex.append(rand)
                            T.append(temperature)
                            
                            if self.write_data:
                                data.append([ii, self.vertex[ii].x, self.vertex[ii].y, 
                                            band, delta, temperature, j, acc_j, i, 
                                            fact, fact_d, wt_init, wt, band_i, band_limit])
                            
                            c = math.hypot(rand.x - nn.x, rand.y - nn.y)
                            cost += c
                            
                            if self.print_nodes:
                                print(f'Random Node# {ii}; Weight {wt:.2f}, '
                                      f'Temperature {temperature:.2f}, band {band:.2f}; '
                                      f'coord ({rand.x},{rand.y}); cost {cost:.2f}')
                            
                            ii += 1
                            acc_j += j
                            band = band_i
                        else:
                            r_find = False
                    else:
                        band, band_limit, temperature, wt, delta = self._heating(
                            j, temperature, band, band_limit, wt, wt_init, fact, 
                            fact_d, delta)
                        
                        if j == self.iter_max:
                            print(f'Cannot find random number after {j} iterations')
                            print(f'Band: {band:.2f}, Delta: {delta:.2f}')
                            print(f'Stuck in local minima')
                            
                            if self.write_data:
                                data.append([ii, self.vertex[ii].x, self.vertex[ii].y, 
                                            band, delta, temperature, j, acc_j, i, 
                                            fact, fact_d, wt_init, wt, band_i, band_limit])
                            
                            GOAL = False
                            r_find = False
                            band = band_i
                            j = 0
                            break
            
            pt = np.array([self.vertex[ii-1].x, self.vertex[ii-1].y])
            path.append(pt)
            
            if self.plot_nodes:
                self._plot_grid("VRM")
                plt.plot(pt[0], pt[1], "yo", linewidth=0.1)
                plt.plot([nn.x, pt[0]], [nn.y, pt[1]], "-g")
                
                # Draw search rectangle
                wt_band = wt * band
                if wt_band > band_limit:
                    wt_band = band_limit
                if wt_band < band_i:
                    wt_band = band_i
                
                rectangle = Rectangle((nn.x - wt_band / 2, nn.y - wt_band / 2), 
                                     wt_band, wt_band, edgecolor='blue', facecolor='none')
                self.ax.add_patch(rectangle)
                plt.pause(0.00001)
        
        temp_time = (time.time() - st_time) * 1000
        return path, GOAL, cost, T, i, acc_j, data, temp_time
    
    def _load_parameters(self):
        """Load and initialize algorithm parameters."""
        rad_str = 1.5
        GOAL_RADIUS = 1.0
        goal = self.V2[0]
        path = []
        cost, T = 0, [0]
        temperature = 0
        ii, acc_j = 0, 0
        band_i, cl = 1.5, 0.0
        wt_init, fact, fact_d, delta_i = 1.5, 10.0, 0.005, 0
        wt = wt_init
        band = band_i
        band_limit = band + 5.5
        
        return rad_str, GOAL_RADIUS, goal, path, cost, T, temperature, ii, acc_j, band_i, cl, wt_init, fact, fact_d, delta_i, wt, band, band_limit
    
    def _range_straight(self, rad_str, goal, nn):
        """Generate straight movement towards goal."""
        th = math.atan2(nn.y - goal.y, nn.x - goal.x)
        rand = Node([nn.x + rad_str * math.cos(th), nn.y + rad_str * math.sin(th)])
        Is_InRange = self._range_check(rand)
        Is_collision = self.utils.is_collision(nn, rand) if Is_InRange else True
        d_r = math.hypot(goal.x - rand.x, goal.y - rand.y)
        
        return rand, Is_InRange, Is_collision, d_r
    
    def _range_check(self, rand):
        """Check if node is within workspace bounds."""
        return (self.x_range[0] < rand.x < self.x_range[1] and 
                self.y_range[0] < rand.y < self.y_range[1])
    
    def _range(self, cl, nn, band):
        """Generate random node within search band."""
        num_range = [nn.x - band + cl, nn.y - band + cl, 
                    nn.x + band - cl, nn.y + band - cl]
        rand_c = Node([random.uniform(num_range[0], num_range[2]), 
                      random.uniform(num_range[1], num_range[3])])
        Is_coll = self.utils.is_collision(nn, rand_c)
        Is_InRange = self._range_check(rand_c)
        
        return Is_InRange, rand_c, Is_coll
    
    @staticmethod
    def _annealing(j, temperature, band_i, band, band_limit, wt, wt_init, fact, fact_d, DELTA_xx):
        """Annealing process for MSA."""
        inc = 10
        a = inc
        b = a + inc
        c = b + inc
        d = c + inc
        temp_limit = d
        
        aa = (a + b) / 2
        bb = (b + c) / 2
        cc = (c + d) / 2
        dd = (c + d) / 2
        
        if wt > wt_init:
            if 0 < temperature <= a:
                temperature = aa
                wt = temperature / d
            elif a < temperature <= b:
                temperature = bb
                wt = temperature / d
            elif b < temperature <= c:
                temperature = cc
                wt = temperature / d
            elif c < temperature <= d:
                temperature = dd
                wt = temperature / d
            elif temperature > d:
                temperature = temp_limit / 2
                wt = temperature / d
        
        band = wt * band
        band = max(band_i, min(band, band_limit))
        DELTA_xx = math.hypot(band / 2, band / 2) * fact_d
        
        return band, temperature, wt, DELTA_xx
    
    @staticmethod
    def _heating(j, temperature, band, band_limit, wt, wt_init, fact, fact_d, DELTA_xx):
        """Heating process for MSA."""
        if j in [500, 1000, 2000, 5000, 15000, 25000, 35000, 45000]:
            temperature += 0.4
            wt += fact * temperature
            band = wt * band
            band_limit += 0.05
            DELTA_xx += fact_d * temperature
        
        band = max(band, band_limit)  # Ensure band doesn't exceed limit
        DELTA_xx = min(math.hypot(band, band) * fact_d * wt, math.hypot(band, band))
        
        return band, band_limit, temperature, wt, DELTA_xx
    
    def plot_grid(self, name="VRM Path Planning"):
        """Plot the environment with obstacles and path."""
        fig, ax = plt.subplots()
        
        # Plot boundaries
        for (ox, oy, w, h) in self.obs_boundary:
            ax.add_patch(patches.Rectangle(
                (ox, oy), w, h, edgecolor='black', facecolor='black', fill=True))
        
        # Plot rectangular obstacles
        for (ox, oy, w, h) in self.obs_rectangle:
            ax.add_patch(patches.Rectangle(
                (ox, oy), w, h, edgecolor='black', facecolor='gray', fill=True))
        
        # Plot circular obstacles
        for (ox, oy, r) in self.obs_circle:
            ax.add_patch(patches.Circle(
                (ox, oy), r, edgecolor='black', facecolor='gray', fill=True))
        
        # Plot start and goal
        plt.plot(self.s_start.x, self.s_start.y, "bs", linewidth=3, markersize=10, label='Start')
        plt.plot(self.s_goal.x, self.s_goal.y, "gs", linewidth=3, markersize=10, label='Goal')
        
        plt.title(name)
        plt.axis("equal")
        plt.xlabel("X")
        plt.ylabel("Y")
        plt.legend()
        plt.grid(True)
        
        return fig, ax
    
    def _plot_grid(self, name):
        """Internal plotting method for live updates."""
        self.ax.clear()
        
        # Replot everything
        self.plot_grid(name)
        
    @staticmethod
    def path_smooth(path, init_cost, max_iterations=30, plot_smooth=False):
        """Smooth path using triangle inequality."""
        if len(path) == 0:
            return path, init_cost, 0, [init_cost]
        
        x, y = path[:, 0], path[:, 1]
        cost_history = [init_cost]
        start_time = time.time()
        
        for iteration in range(max_iterations):
            i = 0
            while i < len(x) - 2:
                if not Utils().is_collision(Node([x[i], y[i]]), Node([x[i+2], y[i+2]])):
                    # Remove middle point
                    x = np.delete(x, i+1)
                    y = np.delete(y, i+1)
                else:
                    i += 1
            
            current_cost = sum(math.hypot(x[i+1] - x[i], y[i+1] - y[i]) 
                              for i in range(len(x) - 1))
            cost_history.append(current_cost)
        
        smoothing_time = time.time() - start_time
        smoothed_path = np.column_stack([x, y])
        
        return smoothed_path, cost_history[-1], smoothing_time, cost_history