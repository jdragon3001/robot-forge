#!/bin/bash
# Train one machine as jobs under 10 minutes in the shared queue; each carries on where the last stopped.
# checks/walk_train.sh <machine or folder> <log> [forge.train options, e.g. --minutes 6 --ppo]
cd "$(dirname "$0")/.."; m=$1; log=$2; shift 2
for k in {1..12}; do
  ../../plans/tools/heavy --kind cpu --mem 4 -- .venv/bin/python -u -m forge.train $m --slice 9 "$@" >> $log 2>&1; c=$?
  echo "slice $k ended with $c" >> $log
  [ $c = 0 ] && exit 0
  [ $c = 75 ] || [ $c -gt 128 ] || exit $c
done
exit 75
