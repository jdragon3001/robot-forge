#!/bin/zsh
# One whole proof: run.sh <set> <heights> <per turn> <resolution 0-1> <pattern|black> <detail> [seed]. Stop and start it as you like: done photos are kept.
set -e; cd ${0:A:h}/../../..; S=.tmp/rig/sets/$1; H=../../plans/tools/heavy
PY=(uv run --offline --no-sync --with opencv-contrib-python python -m)
[[ -f machines/rig/proof/owl_true.ply ]] || $H --kind quick --mem 3 -- $PY machines.rig.testobject
[[ -x .tmp/rig/rebuild ]] || swiftc -O -swift-version 5 machines/rig/rebuild/main.swift -o .tmp/rig/rebuild
[[ -f $S/plan.json ]] || $H --kind quick --mem 2 -- $PY machines.rig.capture plan $1 --heights $2 --per $3 --res $4 --mat $5 --seed ${7:-1}
N=$(( $2 * $3 )); while (( $(ls $S/raw 2>/dev/null | grep -c json) < N )); do $H --kind gpu --mem 6 -- blender -b --factory-startup -P machines/rig/capture.py -- $1 7 | grep -E "photos|Error|error"; done
$H --kind quick --mem 3 -- zsh -c "$PY machines.rig.capture develop $1 && $PY machines.rig.rebuild.mask $S/photos $S/out"
$H --kind gpu --mem 10 -- .tmp/rig/rebuild $S/out/masked $S/out $6
$H --kind quick --mem 3 -- $PY machines.rig.rebuild.measure $S/out
