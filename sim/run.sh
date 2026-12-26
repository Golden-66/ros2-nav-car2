#!/bin/bash
# 用法: ./run.sh static|box|moving [次数]   (需先 source ROS 和工作空间)
cd "$(dirname "$0")"
S=$1; N=${2:-10}; mkdir -p results
python3 -c "import world; world.write_map('/tmp/simmap')"
python3 sim_robot.py $S /tmp/sim_state.json > /tmp/sim.log 2>&1 & A=$!
sleep 2
ros2 launch car_bringup sim.launch.py safety:=${SAFETY:-false} yield:=${YIELD:-false} > /tmp/bringup.log 2>&1 & B=$!
ros2 launch car_navigation navigation.launch.py map:=/tmp/simmap.yaml > /tmp/nav.log 2>&1 & C=$!
python3 run_trials.py $S $N /tmp/sim_state.json results/${TAG:-$S}.json
kill -INT $B $C; sleep 4; kill -9 $A $B $C 2>/dev/null
pkill -9 -f component_container; pkill -9 -f base_driver; pkill -9 -f yield_node; pkill -9 -f collision_monitor; pkill -9 -f lifecycle_manager; pkill -9 -f robot_state_publisher
exit 0
