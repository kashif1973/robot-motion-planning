"""
Data writing utilities for motion planning results.
"""

import csv
import json
import pandas as pd
from datetime import datetime
import os

class DataWriter:
    """
    Handles writing algorithm results to various formats.
    """
    
    def __init__(self, output_dir="results"):
        """
        Initialize data writer.
        
        Args:
            output_dir: Directory to save results
        """
        self.output_dir = output_dir
        self.timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        
        # Create output directory if it doesn't exist
        if not os.path.exists(output_dir):
            os.makedirs(output_dir)
    
    def write_csv(self, filename, data, headers=None):
        """
        Write data to CSV file.
        
        Args:
            filename: Output filename (without extension)
            data: List of data rows
            headers: Column headers (optional)
        """
        filepath = os.path.join(self.output_dir, f"{filename}_{self.timestamp}.csv")
        
        with open(filepath, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
            if headers:
                writer.writerow(headers)
            writer.writerows(data)
        
        print(f"Data written to {filepath}")
        return filepath
    
    def write_excel(self, filename, data_dict):
        """
        Write data to Excel file with multiple sheets.
        
        Args:
            filename: Output filename (without extension)
            data_dict: Dictionary of {sheet_name: data_list}
        """
        filepath = os.path.join(self.output_dir, f"{filename}_{self.timestamp}.xlsx")
        
        with pd.ExcelWriter(filepath, engine='openpyxl') as writer:
            for sheet_name, data in data_dict.items():
                if isinstance(data, list) and len(data) > 0:
                    # Convert to DataFrame
                    if isinstance(data[0], dict):
                        df = pd.DataFrame(data)
                    elif isinstance(data[0], list):
                        # Use first row as headers if available
                        df = pd.DataFrame(data[1:], columns=data[0] if len(data) > 1 else None)
                    else:
                        df = pd.DataFrame(data)
                    
                    df.to_excel(writer, sheet_name=sheet_name[:31], index=False)
        
        print(f"Excel file written to {filepath}")
        return filepath
    
    def write_path_csv(self, filename, path_data, algorithm_name=""):
        """
        Write path coordinates to CSV.
        
        Args:
            filename: Output filename
            path_data: Path coordinates (list of (x,y) or numpy array)
            algorithm_name: Name of algorithm (for metadata)
        """
        filepath = os.path.join(self.output_dir, f"{filename}_{self.timestamp}.csv")
        
        # Convert path data to list of coordinates
        if hasattr(path_data, '__len__'):
            if isinstance(path_data[0], (list, tuple)) and len(path_data[0]) == 2:
                coordinates = path_data
            elif hasattr(path_data, 'shape') and path_data.shape[1] == 2:
                coordinates = path_data.tolist()
            else:
                # Try to reshape
                try:
                    import numpy as np
                    if isinstance(path_data, np.ndarray):
                        if path_data.ndim == 1:
                            coordinates = [(path_data[i], path_data[i+1]) 
                                         for i in range(0, len(path_data)-1, 2)]
                        else:
                            coordinates = path_data.tolist()
                except:
                    coordinates = []
        
        with open(filepath, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
            writer.writerow(['Algorithm', algorithm_name])
            writer.writerow(['Timestamp', self.timestamp])
            writer.writerow(['X', 'Y'])
            for coord in coordinates:
                if len(coord) == 2:
                    writer.writerow([coord[0], coord[1]])
        
        print(f"Path data written to {filepath}")
        return filepath
    
    def write_summary_json(self, filename, summary_data):
        """
        Write summary data to JSON file.
        
        Args:
            filename: Output filename
            summary_data: Dictionary of summary statistics
        """
        filepath = os.path.join(self.output_dir, f"{filename}_{self.timestamp}.json")
        
        # Add timestamp to summary
        summary_data['timestamp'] = self.timestamp
        summary_data['export_date'] = datetime.now().isoformat()
        
        with open(filepath, 'w') as jsonfile:
            json.dump(summary_data, jsonfile, indent=2)
        
        print(f"Summary written to {filepath}")
        return filepath
    
    def write_algorithm_comparison(self, algorithms_data):
        """
        Write comparison data for multiple algorithms.
        
        Args:
            algorithms_data: List of dictionaries with algorithm results
        """
        # Prepare CSV data
        csv_data = []
        headers = ['Algorithm', 'Success_Rate', 'Avg_Cost', 'Avg_Time', 
                  'Min_Cost', 'Max_Cost', 'Avg_Samples']
        
        for algo_data in algorithms_data:
            row = [
                algo_data.get('algorithm', 'Unknown'),
                algo_data.get('success_rate', 0),
                algo_data.get('avg_cost', 0),
                algo_data.get('avg_time', 0),
                algo_data.get('min_cost', 0),
                algo_data.get('max_cost', 0),
                algo_data.get('avg_samples', 0)
            ]
            csv_data.append(row)
        
        # Write to CSV
        csv_file = self.write_csv('algorithm_comparison', csv_data, headers)
        
        # Also write to Excel with formatted sheets
        excel_data = {
            'Summary': [headers] + csv_data,
            'Detailed_Results': self._prepare_detailed_results(algorithms_data)
        }
        
        excel_file = self.write_excel('algorithm_comparison', excel_data)
        
        return csv_file, excel_file
    
    def _prepare_detailed_results(self, algorithms_data):
        """
        Prepare detailed results for Excel export.
        """
        detailed_data = []
        
        # Header row
        detailed_data.append(['Algorithm', 'Run', 'Cost', 'Time', 'Samples', 'Success'])
        
        for algo_data in algorithms_data:
            algorithm = algo_data.get('algorithm', 'Unknown')
            runs = algo_data.get('runs', [])
            
            for i, run in enumerate(runs):
                detailed_data.append([
                    algorithm,
                    i + 1,
                    run.get('cost', 0),
                    run.get('time', 0),
                    run.get('samples', 0),
                    run.get('success', False)
                ])
        
        return detailed_data