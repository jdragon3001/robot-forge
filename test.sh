#!/bin/bash
# The quick test: the parts list, the fit proof and its planted faults, the walking and scanning programs, and the app itself in a hidden browser.
# Needs uv, Node, a C compiler and Google Chrome. checks/all.sh runs everything and takes hours.
cd "$(dirname "$0")" || exit 1
uv sync --quiet || exit 1
[ -d app/node_modules ] || (cd app && npm ci --silent) || exit 1
mkdir -p out/checks; bad=0
one() { local n=$1 t=$SECONDS; shift; "$@" > "out/checks/$n.log" 2>&1 && r=ok || { r=FAIL; bad=1; }; printf '%-5s%-16s%4ds\n' $r "$n" $((SECONDS-t)); [ $r = ok ] || tail -n 15 "out/checks/$n.log"; }
one c3_parts .venv/bin/python checks/c3_parts.py
one c2_fit_catches .venv/bin/python checks/c2_fit_catches.py
one walk_parity .venv/bin/python checks/walk_parity.py
one c7_rig .venv/bin/python checks/c7_rig.py
one app_smoke node checks/app_smoke.mjs tuck
[ $bad = 0 ] && echo "All passed." || echo "Something failed. The whole output is in out/checks/."
exit $bad
