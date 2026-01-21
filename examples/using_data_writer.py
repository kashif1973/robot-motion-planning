from motion_planning.data_handling.data_writer import DataWriter
import numpy as np

# Create data writer
writer = DataWriter(output_dir="my_results")

# Export path data
path = np.array([[2, 2], [10, 5], [20, 10], [30, 15], [40, 20], [49, 24]])
writer.write_path_csv("my_path", path, algorithm_name="VRM")

# Export algorithm comparison
algorithms_data = [
    {
        'algorithm': 'VRM',
        'success_rate': 0.95,
        'avg_cost': 52.3,
        'avg_time': 1.2,
        'runs': [
            {'cost': 51.8, 'time': 1.1, 'success': True},
            {'cost': 52.3, 'time': 1.2, 'success': True}
        ]
    }
]

writer.write_algorithm_comparison(algorithms_data)