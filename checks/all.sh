#!/bin/bash
# Runs every check, saves the output, prints a scoreboard. checks/all.sh [name filter]
cd "$(dirname "$0")/.." || exit 1
mkdir -p out/checks; bad=0; f=${1:-}
run() { local n=$1; shift; [[ -n $f && $n != *$f* ]] && return
  local t=$SECONDS; if "$@" > "out/checks/$n.log" 2>&1; then r=ok; else r=FAIL; bad=1; fi
  printf "%-5s %-24s %4ds  %s\n" $r $n $((SECONDS-t)) "$(grep -v '^\s*$' out/checks/$n.log | tail -1 | cut -c1-140)" | tee -a out/checks/summary.txt; }
[[ -z $f ]] && : > out/checks/summary.txt
for c in checks/*.py; do run $(basename $c .py) uv run python $c; done
for c in checks/*.mjs; do run $(basename $c .mjs) node $c; done
exit $bad
