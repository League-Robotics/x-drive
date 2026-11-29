#!/usr/bin/env bash
# Build the lidar pavilion viewer, viewer/lidar.html (one self-contained file).
# Every piece is exported in place from parts/lidar_mount/lidar_mount.scad, then packed
# with lidar.json (title, parts panel, notes). Stops on any OpenSCAD failure, WARNING or ERROR.
set -euo pipefail
cd "$(dirname "$0")"
O=/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD
out=../../viewer
mkdir -p "$out"
rm -rf stl_lidar; mkdir -p stl_lidar
for p in base pavilion lidar scan screws pins lego; do
  log=$("$O" --backend=manifold -D "piece=\"$p\"" --export-format binstl -o stl_lidar/$p.stl ../parts/lidar_mount/lidar_mount.scad 2>&1) \
    || { echo "FAILED: $p" >&2; echo "$log" >&2; exit 1; }
  if grep -qE 'WARNING|ERROR' <<< "$log"; then echo "FAILED (warnings): $p" >&2; grep -E 'WARNING|ERROR' <<< "$log" >&2; exit 1; fi
done
/opt/homebrew/bin/uv run -q --with numpy python pack.py stl_lidar template.html "$out/lidar.html" lidar.json
