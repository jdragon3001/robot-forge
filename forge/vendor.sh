#!/bin/bash
# Fetches the published Sesame robot (dorianborian, Apache-2.0) and the sesame-ml simulation model (Luke Hollis, Apache-2.0) into vendor/, which git ignores.
# Only the CAD, the print files and the model, about 60 MB. Needed to remake Sesame and for checks c1 and c2_sesame, never to open the app.
set -e; cd "$(dirname "$0")/.."; mkdir -p vendor
get() {   # folder, address, commit, paths
  local d=vendor/$1 u=$2 c=$3; shift 3
  [ -e "$d/$1" ] && return
  echo "Fetching $u"
  rm -rf "$d.part"; git clone -q --filter=blob:none --no-checkout "$u" "$d.part"; git -C "$d.part" checkout -q "$c" -- LICENSE "$@"; rm -rf "$d"; mv "$d.part" "$d"
}
get sesame-robot https://github.com/dorianborian/sesame-robot fe4a1aaaece3d3d619778a61038ee0b0be49d536 hardware/cad/Sesame-ESP32-v122.step hardware/printing/stl
get sesame-ml https://github.com/lukehollis/sesame-ml a3910f67b4aeb9ca9080a1ba1ffa971e53e35a18 src/sesame_ml/assets
