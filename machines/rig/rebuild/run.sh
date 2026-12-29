#!/bin/bash
# One whole proof: run.sh <set> <heights> <per turn> <resolution 0-1> <pattern|black> <cpu|apple level: medium, full...> [seed] [samples]
# Stop and start it as you like: finished photos are kept. "cpu" is dense.py, free, any computer; the other words use Apple's PhotogrammetrySession (Mac only).
set -e; cd "$(dirname "$0")/../../.."; S=.tmp/rig/sets/$1; H=../../plans/tools/heavy; export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
[[ -x $H ]] || { H=run; run() { while [[ $1 != -- ]]; do shift; done; shift; "$@"; }; }      # $H is a queue for a shared computer; without one the jobs just run
PY="uv run --no-sync --with opencv-contrib-python python -m"; G=cpu; [[ $(uname) == Darwin ]] && G=gpu
BL=$(uv run --no-sync python -c 'from forge.tools import need; print(need("blender"))')
[[ -f machines/rig/proof/owl_true.ply && -f machines/rig/proof/mat_$5.png ]] || $H --kind quick --mem 3 -- $PY machines.rig.testobject
[[ -f $S/plan.json ]] || $H --kind quick --mem 2 -- $PY machines.rig.capture plan $1 --heights $2 --per $3 --res $4 --mat $5 --seed ${7:-1} --spp ${8:-4}
N=$(( $2 * $3 )); while (( $(ls $S/raw 2>/dev/null | grep -c json) < N )); do $H --kind $G --mem 4 -- "$BL" -b --factory-startup -P machines/rig/capture.py -- $1 7 | grep -E "photos|Error|error"; done
$H --kind quick --mem 3 -- bash -c "$PY machines.rig.capture develop $1 && $PY machines.rig.rebuild.mask $S/photos $S/out"
if [[ $6 == cpu ]]; then $H --kind cpu --mem 5 -- $PY machines.rig.rebuild.dense $S/photos $S/out; $H --kind quick --mem 3 -- $PY machines.rig.rebuild.measure $S/out
else
  [[ -x .tmp/rig/rebuild-mac ]] || swiftc -O -swift-version 5 machines/rig/rebuild/main.swift -o .tmp/rig/rebuild-mac
  $H --kind gpu --mem 10 -- .tmp/rig/rebuild-mac $S/out/masked $S/out $6; $H --kind quick --mem 3 -- $PY machines.rig.rebuild.measure $S/out apple
fi
