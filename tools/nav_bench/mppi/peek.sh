#!/bin/bash
# peek.sh PATTERN...: legs of drives that are still running
cd "$(dirname "$0")"; for p in "$@"; do for f in out/$p.txt; do [ -s "$f" ] && echo "$(basename $f .txt): $(grep -oE "'status': '[a-z]+', 'goal': '[a-z_]+[0-9]*'|'seconds': [0-9.]+|[A-Za-z]*Error.*" "$f" | sed -E "s/'status': '//;s/', 'goal': '[a-z_]*([0-9]*)'/:\1/;s/'seconds': //;s/\.[0-9]*$//" | tr '\n' ' ')"; done; done; date +%T
