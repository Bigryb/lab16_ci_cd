#!/usr/bin/env bash

set -eo pipefail

source /opt/ros/jazzy/setup.bash

export TURTLEBOT3_MODEL=burger
export LIBGL_ALWAYS_SOFTWARE=1
export ROS_DOMAIN_ID=42

mkdir -p artifacts/ros_logs

export ROS_LOG_DIR="$(pwd)/artifacts/ros_logs"

echo "=================================="
echo "Starting TurtleBot3 SITL test"
echo "=================================="

echo "ROS distribution: $ROS_DISTRO"
echo "Display: $DISPLAY"

echo "Checking installed packages..."

ros2 pkg prefix turtlebot3_gazebo
ros2 pkg prefix ros_gz_bridge

echo "Starting Gazebo in headless mode..."

ros2 launch launch/sitl.launch.py \
    > artifacts/gazebo.log 2>&1 &

SIM_PID=$!

cleanup() {
    echo "Stopping simulation..."

    kill -TERM "$SIM_PID" 2>/dev/null || true
    wait "$SIM_PID" 2>/dev/null || true
}

trap cleanup EXIT

echo "Running SITL test..."

python3 -m pytest \
    tests/test_navigation.py \
    -v -s \
    --junitxml=artifacts/test-results.xml \
    2>&1 | tee artifacts/test.log

echo "=================================="
echo "Simulation test completed"
echo "=================================="

cat artifacts/result.json