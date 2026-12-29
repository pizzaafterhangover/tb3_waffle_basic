#!/bin/bash
# run.sh STAGE RUN...: replays amcl/STAGE.json on the runs, half of them on each of two domains; writes amcl/STAGE.jsonl
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
source /opt/ros/lyrical/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
stage=$1; shift; half=$((($# + 1) / 2))
ROS_DOMAIN_ID=${DOMAIN_A:-94} taskset -c ${CORES_A:-8-13} python3 amcl/replay.py amcl/$stage.json amcl/$stage.a.jsonl "${@:1:$half}" 2>&1 | grep -v Deprec &
ROS_DOMAIN_ID=${DOMAIN_B:-95} taskset -c ${CORES_B:-14-19} python3 amcl/replay.py amcl/$stage.json amcl/$stage.b.jsonl "${@:$((half + 1))}" 2>&1 | grep -v Deprec &
wait; cat amcl/$stage.a.jsonl amcl/$stage.b.jsonl > amcl/$stage.jsonl; rm amcl/$stage.[ab].jsonl
