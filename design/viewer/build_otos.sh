#!/usr/bin/env bash
# Build the OTOS mount viewer, viewer/otos.html (one self-contained file).
# The pieces come from parts/otos_mount/otos_mount.scad, turned UPSIDE DOWN (part="flipped"):
# the floor side is up, so the nut pockets and rivet pins are on top, as on the printer.
set -euo pipefail
cd "$(dirname "$0")"
O=/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD
out=../../viewer
mkdir -p "$out"
rm -rf stl_otos; mkdir -p stl_otos
for p in mount board resistors nuts screws plate; do
  log=$("$O" --backend=manifold -D 'part="flipped"' -D "show=\"$p\"" --export-format binstl -o stl_otos/$p.stl ../parts/otos_mount/otos_mount.scad 2>&1) \
    || { echo "FAILED: $p" >&2; echo "$log" >&2; exit 1; }
  if grep -qE 'WARNING|ERROR' <<< "$log"; then echo "FAILED (warnings): $p" >&2; grep -E 'WARNING|ERROR' <<< "$log" >&2; exit 1; fi
done
/opt/homebrew/bin/uv run -q --with numpy python pack.py stl_otos template.html "$out/otos.html" otos.json
