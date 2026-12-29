#!/bin/bash
# pi.sh OUT ROUNDS, on the Pi: 5 starts each in turn of A0, A3 and A3 with the lifecycle manager 5 s later. LOCALHOST only: the Pi allows no private network without sudo
cd "$(dirname "$(readlink -f "$0")")" || exit 1
sed 's#source /home/pa28/workspaces/waffle_mpx/install/setup.bash#true#' lane.sh > lane_pi.sh; chmod +x lane_pi.sh
for ((r = 0; r < $2; r++)); do for c in "LOCALHOST A0 0" "LOCALHOST A3 0" "LOCALHOST A3 5"; do
  read -r range id delay <<< "$c"; timeout -k 5 300 ./lane_pi.sh $range $id $delay 5 94 0,1,2,3 "$PWD/$1" || echo "$c: stopped early"
done; echo "round $((r + 1))/$2 $(wc -l < "$1") $(date +%T)"; done
