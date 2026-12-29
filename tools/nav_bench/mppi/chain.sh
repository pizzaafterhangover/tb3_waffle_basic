#!/bin/bash
# W3 = the final nav2.yaml with the user's present tree, Y2 = the same with tree_near.xml, base = the user's present values.
cd "$(dirname "$0")"; . /opt/ros/lyrical/setup.bash
(LIMIT=45 python3 run.py base 1,2 --course six_r,six_s,nook_r,nook_s,loop --lanes 4 --first 6) &
(python3 run.py Y2 1,2,3,4,5 --course six_r,six_s,nook_r,nook_s,loop --lanes 6 --first 0
 python3 run.py Y2 1,2,3 --course home --lanes 6 --first 0
 python3 run.py Y2 1,2 --course six_r,six_s --follow --lanes 6 --first 0) &
wait
python3 run.py W3 1,2,3 --course six_r --arm --lanes 10
python3 run.py W3 1,2,3 --course six_r --arm --norear --lanes 10
echo all done
