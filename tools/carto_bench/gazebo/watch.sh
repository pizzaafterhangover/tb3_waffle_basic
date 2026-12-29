#!/bin/bash
# Watch and measure one live drive on this PC: Gazebo window, Cartographer's map in RViz, scores from live.py.
# usage: watch.sh CONFIG.lua NAME [make_bag.py options]   writes bags/NAME and results/NAME.json
# Same private ROS domain and Gazebo partition as make_bag.py, so do not run it while a bag is being recorded.
cd "$(dirname "$0")/.." || exit 1
config=$1 name=$2; shift 2
source /opt/ros/lyrical/setup.bash; source ../install/setup.bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=carto_bench
tmp=$(mktemp -d) windows=
trap 'trap - EXIT; kill -INT $drive $slam 2>/dev/null; kill -TERM -- $windows 2>/dev/null; wait $drive $slam; rm -rf "$tmp"' EXIT
trap exit INT TERM
# live.py itself only accepts the network domain 90; calling pi() keeps this run on this PC.
python3 -u -c 'import sys, live; live.pi(*sys.argv[1:], False)' "$config" "results/$name.json" > "$tmp/slam" 2>&1 & slam=$!
until grep -q "Start make_bag" "$tmp/slam"; do kill -0 $slam 2>/dev/null || { cat "$tmp/slam"; exit 1; }; sleep 0.5; done
python3 gazebo/make_bag.py "bags/$name" "$@" & drive=$!
rviz2 -d gazebo/watch.rviz --ros-args -p use_sim_time:=true > "$tmp/rviz" 2>&1 & windows=$!
sleep 5
setsid gz sim -g > "$tmp/gui" 2>&1 & windows+=" -$!"  # gz starts the window as a child
wait $drive && wait $slam; cat "$tmp/slam"
python3 live.py score "results/$name.json" "bags/$name"
