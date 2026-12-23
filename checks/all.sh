#!/bin/bash
# Runs every check, saves each output, prints a scoreboard. checks/all.sh [name filter]    JOBS=4 at once by default
cd "$(dirname "$0")/.." || exit 1
if [ "$1" = "--one" ]; then            # one check, called by the line at the bottom
  f=$2; n=$(basename "${f%.*}"); t=$SECONDS
  case $f in *.py) py=.venv/bin/python; [ -x $py ] || py="uv run python"; a=; [ "$n" = c1_sesame ] && a=--no-write; $py "$f" $a ;; *) node "$f" ;; esac > "out/checks/$n.log" 2>&1 && r=ok || r=FAIL
  printf "%-5s %-20s %4ds  %s\n" $r "$n" $((SECONDS-t)) "$(grep -v '^[[:space:]]*$' "out/checks/$n.log" | tail -n 1 | cut -c1-130)"
  [ $r = ok ]; exit
fi
mkdir -p out/checks; f=${1:-}
# walk_strip draws a picture on request; c3_links needs the internet and is slow: ask for it by name
ls checks/*.py checks/*.mjs | grep -v walk_strip | { [ -n "$f" ] && grep -- "$f" || grep -v c3_links; } > out/checks/.list
xargs -n 1 -P "${JOBS:-4}" checks/all.sh --one < out/checks/.list | tee out/checks/.new; bad=$(grep -c ^FAIL out/checks/.new)
if [ -z "$f" ]; then { date; sort -k2 out/checks/.new; echo "$bad failed"; } > out/checks/summary.txt; fi
rm -f out/checks/.list out/checks/.new; echo "$bad failed"; [ "$bad" = 0 ]
