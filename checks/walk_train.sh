#!/bin/bash
# Train one machine as jobs under 10 minutes; each carries on where the last stopped.
# checks/walk_train.sh <machine or folder> <log> [forge.train options, e.g. --minutes 6 --ppo]
cd "$(dirname "$0")/.."; m=$1; log=$2; shift 2
q=; [ -x ../../plans/tools/heavy ] && q="../../plans/tools/heavy --kind cpu --mem 4 --"      # a queue for a shared computer, where there is one
for k in {1..12}; do
  $q .venv/bin/python -u -m forge.train $m --slice 9 "$@" >> $log 2>&1; c=$?
  echo "slice $k ended with $c" >> $log
  [ $c = 0 ] && exit 0
  [ $c = 75 ] || [ $c -gt 128 ] || exit $c
done
exit 75
