#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

source "$REPO_ROOT/install/setup.bash"

TIMESTAMP=$(date +'%d-%m-%y_%H:%M:%S')
CAPTURE_DIR="$REPO_ROOT/performance_analysis/capture_$TIMESTAMP"
MEM_DIR="$CAPTURE_DIR/mem"
CPU_DIR="$CAPTURE_DIR/cpu"
FREQ_DIR="$CAPTURE_DIR/freq"
PYSPY_DIR="$CAPTURE_DIR/py-spy"
PYSPY_LOG_DIR="$CAPTURE_DIR/py-spy/log"


ENABLE_PYSPY=false
for arg in "$@"; do
    case "$arg" in
        --py-spy)
            ENABLE_PYSPY=true
            ;;
        -h|--help)
            echo "Usage: $(basename "$0") [--py-spy]"
            exit 0
            ;;
        *)
            echo "Unknown argument: $arg" >&2
            echo "Usage: $(basename "$0") [--py-spy]" >&2
            exit 1
            ;;
    esac
done


mkdir -p "$MEM_DIR"
mkdir -p "$CPU_DIR"
mkdir -p "$FREQ_DIR"

if $ENABLE_PYSPY; then
    mkdir -p "$PYSPY_DIR"
    mkdir -p "$PYSPY_LOG_DIR"
fi

EXPECTED_NODES=(
    "ball_detector"
    "ball_grabber"
    "gimbal_controller"
    "gimbal_tracker"
    "hover_controller"
    "mission_behavior_tree"
    "pilot_node"
    "raycasted_approach_coordinator_node"
)

declare -A NODE_EXECUTABLES=(
    ["ball_detector"]="ball_detector"
    ["ball_grabber"]="ball_grabber"
    ["gimbal_controller"]="gimbal_controller"
    ["gimbal_tracker"]="gimbal_tracker"
    ["hover_controller"]="hover_controller"
    ["mission_behavior_tree"]="behavior_tree"
    ["pilot_node"]="pilot"
    ["raycasted_approach_coordinator_node"]="raycasted_approach_coordinator_node"
)

TOPICS_TO_ANALYZE=(
    "/vision/ball_detection/result"
)

declare -A TOPIC_TO_HZ_FILE=(
    ["/vision/ball_detection/result"]="ball_detection_result"
)

node_is_running() {
    local node="$1"
    grep -Eq "(^|/)${node}$" <<< "$NODE_LIST"
}

node_pid() {
    local node="$1"
    local executable="${NODE_EXECUTABLES[$node]}"
    pgrep -n -f "(^|/)${executable}(\.py)?( |$)"
}

stop_capture_and_plot() {
    trap '' INT TERM
    kill -INT "${PYSPY_PIDS[@]}" 2>/dev/null
    wait "${PYSPY_PIDS[@]}" 2>/dev/null
    kill "$MEM_PID" "$CPU_PID" "${FREQ_PIDS[@]}" 2>/dev/null
    wait

    echo -e "Plotting results...\n"

    python3 "$SCRIPT_DIR/plot_performance.py" "$CAPTURE_DIR" \
        || echo -e "\nFailed to make plots automatically. Use 'plot_performance.py' to do this manually."

    for topic in "${TOPICS_TO_ANALYZE[@]}"; do
        file_name="${TOPIC_TO_HZ_FILE[$topic]}"

        python3 "$SCRIPT_DIR/plot_frequency.py" --output "$CAPTURE_DIR/frequency_$file_name.png" "$FREQ_DIR/$file_name.log" \
            || echo -e "\nFailed to make topic frequency plots automatically. Use 'plot_frequency.py' to do this manually."
    done

    exit 0
}

echo -e "Please run mission in another terminal!\n"

echo -e "Waiting for all expected nodes to be running...\n"

declare -A NODE_PIDS=()
while true; do
    NODE_LIST="$(ros2 node list 2>/dev/null)"
    NODE_PIDS=()
    PIDS=()
    MISSING=()

    for node in "${EXPECTED_NODES[@]}"; do
        pid=""
        if node_is_running "$node"; then
            pid="$(node_pid "$node")"
        fi

        if [ -n "$pid" ]; then
            NODE_PIDS[$node]="$pid"
            PIDS+=("$pid")
        else
            MISSING+=("$node")
        fi
    done

    if [ ${#MISSING[@]} -eq 0 ]; then
        break
    fi

    echo "Still waiting for: ${MISSING[*]}"
    sleep 1
done

PID_LIST=$(IFS=,; echo "${PIDS[*]}")
echo -e "All nodes are running. PIDs: $PID_LIST\n"
echo -e "Logging to capture_$TIMESTAMP (Ctrl+C to stop)\n"

COMMON_PID_ARGS=(1 -h -H -I -p "$PID_LIST")
pidstat "${COMMON_PID_ARGS[@]}" -r > "$MEM_DIR/pidstat.log" &
MEM_PID=$!
pidstat "${COMMON_PID_ARGS[@]}" -u > "$CPU_DIR/pidstat.log" &
CPU_PID=$!

FREQ_PIDS=()
for topic in "${TOPICS_TO_ANALYZE[@]}"; do
    file_name="${TOPIC_TO_HZ_FILE[$topic]}.log"
    ros2 topic hz "$topic" > "$FREQ_DIR/$file_name" &
    FREQ_PIDS+=("$!")
done

PYSPY_PIDS=()
if $ENABLE_PYSPY; then
    for node in "${EXPECTED_NODES[@]}"; do
        pid="${NODE_PIDS[$node]}"
        py-spy record \
            --function \
            --rate 500 \
            --nonblocking \
            --format speedscope \
            -o "$PYSPY_DIR/$node.json" \
            --pid "$pid" > "$PYSPY_LOG_DIR/$node.log" 2>&1 &
        PYSPY_PIDS+=("$!")
    done
fi

trap stop_capture_and_plot INT TERM

wait "$MEM_PID" "$CPU_PID" "${FREQ_PIDS[@]}" "${PYSPY_PIDS[@]}"
