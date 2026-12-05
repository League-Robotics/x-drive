#!/usr/bin/env bash
# Export print-ready STLs (print orientation) for every part, and run the fit checks.
# Usage: bash tools/make_parts.sh
set -euo pipefail
cd "$(dirname "$0")/.."
O=/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD
TMP=$(mktemp -d)

stl() {  # scad out [-D ...]
    local scad=$1 out=$2; shift 2
    mkdir -p "$(dirname "$out")"
    "$O" --backend=manifold -o "$out" "$@" "$scad" 2>&1 | grep -E 'WARNING|ERROR|assert' || true
    echo "  $out"
}

echo "beam socket"
# 45: front-left and back-right corners; 135: front-right and back-left (frame.scad)
for a in 45 135; do
    stl parts/beam_socket/beam_socket.scad parts/beam_socket/stl/beam_socket_$a.stl -D 'part="print"' -D tab_angle=$a
done

echo "shelf bracket"
for v in open_back plug; do
    stl parts/shelf_bracket/shelf_bracket.scad parts/shelf_bracket/stl/shelf_bracket_$v.stl -D 'part="print"' -D "variant=\"$v\""
    # side-insertion check: bracket must slide onto the channel through its open side
    "$O" --backend=manifold -o "$TMP/sweep_$v.stl" -D 'part="sweep_check"' -D "variant=\"$v\"" \
        parts/shelf_bracket/shelf_bracket.scad >/dev/null 2>&1 || true
done
echo "lidar mount"
for p in base pavilion; do   # pavilion comes out upside down, deck on the bed
    stl parts/lidar_mount/lidar_mount.scad parts/lidar_mount/stl/lidar_$p.stl -D "piece=\"print_$p\""
done
echo "tag hat"   # tag face on the bed, pegs up
stl parts/tag_hat/tag_hat.scad parts/tag_hat/stl/tag_hat.stl -D 'hat="print"'
echo "otos mount"   # plate face on the bed, posts up
stl parts/otos_mount/otos_mount.scad parts/otos_mount/stl/otos_mount.stl -D 'part="print"'
echo "pi case plate"   # case face on the bed, nut pockets up
stl parts/pi_case_plate/pi_case_plate.scad parts/pi_case_plate/stl/pi_case_plate.stl -D 'part="print"'
echo "phone holder"   # back face on the bed, turned 45 degrees to fit the 256 bed
stl parts/phone_holder/phone_holder.scad parts/phone_holder/stl/phone_holder.stl -D 'part="print"'
/opt/homebrew/bin/uv run -q --with trimesh --with numpy --with scipy --with networkx python - "$TMP" <<'PY'
import sys, os, glob, trimesh
tmp = sys.argv[1]; bad = False
for name in ["open_back", "plug"]:
    f = os.path.join(tmp, f"sweep_{name}.stl")   # OpenSCAD writes nothing when the overlap is empty
    v = trimesh.load(f).volume if os.path.exists(f) and os.path.getsize(f) else 0.0
    ok = abs(v) < 0.05; bad |= not ok
    print(f"  slide-in check {name}: overlap {v:.3f} mm3 {'OK' if ok else 'BLOCKED'}")
for f in sorted(glob.glob("parts/*/stl/*.stl")):
    m = trimesh.load(f)
    print(f"  {f}: {m.volume/1000:.1f} cm3, {len(m.split())} body, watertight {m.is_watertight}, {m.extents.round(1).tolist()} mm")
sys.exit(1 if bad else 0)
PY
rm -rf "$TMP"
