#!/usr/bin/env bash
# Build the next-gen base viewer, viewer/nextgen_base.html (one self-contained file),
# with the garage viewer template and packer in design/viewer. Also renders scratch pictures.
# Stops on any OpenSCAD failure, WARNING or ERROR.
set -euo pipefail
cd "$(dirname "$0")"
O=/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD
V=../../viewer
out=../../../viewer
mkdir -p "$out" ../scratch
rm -rf stl; mkdir -p stl
for p in shell rail_r rail_l spacers baffle_r baffle_l bottom traction omni axles blocks motors belts packs holders racks; do
  log=$("$O" --backend=manifold -D "show=\"$p\"" --export-format binstl -o stl/$p.stl base.scad 2>&1) \
    || { echo "FAILED: $p" >&2; echo "$log" >&2; exit 1; }
  if grep -qE 'WARNING|ERROR' <<< "$log"; then echo "FAILED (warnings): $p" >&2; grep -E 'WARNING|ERROR' <<< "$log" >&2; exit 1; fi
done
/opt/homebrew/bin/uv run -q --with numpy python "$V/pack.py" stl "$V/template.html" "$out/nextgen_base.html" base.json
# check pictures. OpenSCAD's camera at rotation z = 0 looks from the BACK (-y) toward the front.
cam() { "$O" --backend=manifold --render --projection=p --imgsize=1400,1000 --colorscheme=Tomorrow --camera="$2" -o "../scratch/base_$1.png" base.scad >/dev/null 2>&1; }
cam iso   "0,0,120,62,0,35,1500"
cam below "0,0,60,125,0,30,1300"
cam front "0,0,150,88,0,180,1500"
cam rear  "0,0,70,78,0,0,1100"
# the inside: shell, racks and bottom panel left out, seen from above
"$O" --backend=manifold --render --projection=p --imgsize=1400,1000 --colorscheme=Tomorrow --camera="0,0,50,40,0,25,1100" \
  -D 'show="inside"' -o ../scratch/base_inside.png base.scad >/dev/null 2>&1
"$O" --backend=manifold --render --projection=p --imgsize=1400,1000 --colorscheme=Tomorrow --camera="150,0,60,80,0,0,650" \
  -D 'show="inside"' -o ../scratch/base_channel.png base.scad >/dev/null 2>&1   # one wheel channel, from the back
