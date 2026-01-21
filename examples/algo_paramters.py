# VRM parameters
vrm = VRM_Class(
    start=(2, 2),
    goal=(49, 24),
    step_len=0.8,          # Step length for straight movements
    goal_sample_rate=0.05, # Probability to sample goal directly
    iter_max=5000,         # Maximum iterations
    plot_nodes=True,       # Visualize during planning
    print_nodes=False,     # Print node information
    write_data=False       # Export planning data
)

# Other algorithms have similar parameter sets