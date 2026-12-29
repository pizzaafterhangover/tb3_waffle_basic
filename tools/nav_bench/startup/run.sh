#!/bin/bash
# run.sh OUT [SLOTS]: 5 conditions in turn on 4 lanes, 6 starts a slot; 80 slots = 96 starts each, about 25 minutes. Continues where OUT stopped.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
out=$PWD/$1; slots=${2:-80}; mkdir -p slots
conditions=("LOCALHOST A0 0" "SUBNET A0 0" "LOCALHOST A0 5" "LOCALHOST A3 0" "SUBNET A3 0"); lanes=("92 4,5" "93 6,7" "94 20,21" "95 22,23")
for ((i = 0; i < slots; i += 4)); do
  bad=$(find /dev/shm -name 'fastdds_port*' ! -name '*_el' -size 0); [ -n "$bad" ] && { echo "empty port file, stopped at slot $i: $bad"; exit 1; }
  for ((l = 0; l < 4; l++)); do
    s=$((i + l)); [ -s slots/$s.jsonl ] && [ "$(wc -l < slots/$s.jsonl)" = 6 ] && continue
    rm -f slots/$s.jsonl; read -r range id delay <<< "${conditions[$((s % 5))]}"; read -r domain cores <<< "${lanes[$l]}"
    timeout -k 5 150 ./lane.sh $range $id $delay 6 $domain $cores $PWD/slots/$s.jsonl > slots/$s.out 2>&1 &
  done
  wait; cat slots/*.jsonl > "$out"; echo "slot $((i + 4))/$slots  $(wc -l < "$out") starts  $(date +%T)"
done
