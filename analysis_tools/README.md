# Performance analysis tools

## CPU and memory usage

Collect runtime statistics and plot them:

1. Run `./analyze_performance.sh [--py-spy]`.
2. In another terminal, run `launch_envhydrolab.sh`. The analysis script waits for all ROS 2 nodes to start before it begins capturing data.
3. Press `Ctrl+C` in the analysis terminal to stop the capture. The CPU, memory and topics frequency plots are generated automatically in `performance_analysis/capture_<timestamp>` in the repository root.
