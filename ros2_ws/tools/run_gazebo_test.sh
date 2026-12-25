#!/bin/bash
# Run one test in its own private simulator, then always shut it down.
# Usage: run_gazebo_test.sh <id 1-90> <log> "<launch arguments>" <test command...>
id=$1; log=$2; args=$3; shift 3
export ROS_DOMAIN_ID=$((100 + id)) GZ_PARTITION=amr_test_$id ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set -m
ros2 launch robot_bringup simulation.launch.py gui:=false $args > "$log" 2>&1 &
sim=$!
timeout "${TEST_TIMEOUT:-60}" "$@"; code=$?
kill -INT -- -$sim 2>/dev/null
for _ in $(seq 20); do kill -0 -- -$sim 2>/dev/null || break; sleep 0.25; done
kill -KILL -- -$sim 2>/dev/null
exit $code
