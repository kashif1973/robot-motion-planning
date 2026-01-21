from motion_planning.algorithms import VRM_Class
from motion_planning.data_handling.data_writer import DataWriter
import time

def run_batch_experiments(n_runs=10):
    """Run multiple experiments and collect statistics."""
    results = []
    writer = DataWriter("batch_results")
    
    for i in range(n_runs):
        print(f"Run {i+1}/{n_runs}")
        
        vrm = VRM_Class((2, 2), (49, 24), iter_max=5000, 
                       plot_nodes=False, print_nodes=False)
        
        start_time = time.time()
        path, goal_found, cost, _, iterations, _, _, _ = vrm.planning()
        elapsed_time = time.time() - start_time
        
        results.append({
            'run': i+1,
            'goal_found': goal_found,
            'cost': cost,
            'iterations': iterations,
            'time': elapsed_time,
            'path_length': len(path)
        })
        
        # Save individual run
        if path and len(path) > 0:
            writer.write_path_csv(f"run_{i+1}", path, f"VRM_run_{i+1}")
    
    # Save summary
    summary = {
        'total_runs': n_runs,
        'success_rate': sum(1 for r in results if r['goal_found']) / n_runs,
        'avg_cost': sum(r['cost'] for r in results if r['goal_found']) / n_runs,
        'avg_time': sum(r['time'] for r in results) / n_runs,
        'results': results
    }
    
    writer.write_summary_json("batch_summary", summary)
    return results

# Run batch experiments
results = run_batch_experiments(5)