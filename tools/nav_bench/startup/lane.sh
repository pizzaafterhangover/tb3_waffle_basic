#!/bin/bash
# lane.sh RANGE ID DELAY N DOMAIN CORES OUT, SUBNET runs inside a private network that has only a loopback
S=$(dirname "$(readlink -f "$0")"); source /opt/ros/lyrical/setup.bash; source /home/pa28/workspaces/waffle_mpx/install/setup.bash
export NAV_RANGE=$1; shift; cmd=(python3 "$S/startup.py" "$1" "$2" 0 "$3" "$4" "$5" "$6")
[ $NAV_RANGE = LOCALHOST ] && exec "${cmd[@]}"
exec unshare -Urn bash -c 'ip link set lo up; ip link set lo multicast on; ip route add 224.0.0.0/4 dev lo; exec "$@"' _ "${cmd[@]}"
