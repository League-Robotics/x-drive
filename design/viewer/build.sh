#!/usr/bin/env bash
# Build the interactive 3D mock-up viewer/frame.html (one self-contained file),
# following the garage 3D Viewer Reference (usb-power-switch/design/viewer).
#  1. export each part once, as mounted, from its own file   -> stl_base/
#  2. assembly/frame.scad places every copy; export each piece -> stl/
#  3. pack.py packs the pieces into template.html
# Stops on any OpenSCAD failure, WARNING or ERROR.
set -euo pipefail
cd "$(dirname "$0")"
O=/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD
out=../../viewer
mkdir -p "$out"

run() {  # out.stl scad [-D ...]
  local o=$1 scad=$2; shift 2
  log=$("$O" --backend=manifold "$@" --export-format binstl -o "$o" "$scad" 2>&1) \
    || { echo "FAILED: $o" >&2; echo "$log" >&2; exit 1; }
  if grep -qE 'WARNING|ERROR' <<< "$log"; then
    echo "FAILED (warnings): $o" >&2; grep -E 'WARNING|ERROR' <<< "$log" >&2; exit 1
  fi
}

# 1. parts, as mounted, in their own channel frame
rm -rf stl_base stl; mkdir -p stl_base stl
S=../parts/beam_socket/beam_socket.scad
B=../parts/shelf_bracket/shelf_bracket.scad
A='-D part="assembly"'
run stl_base/channel_288.stl $S -D 'part="assembly"' -D 'piece="channel"' -D channel_len=288
for a in 45 135; do   # wheel arm to the front-left/back-right (45) or front-right/back-left (135)
  run stl_base/socket_$a.stl $S -D 'part="assembly"' -D 'piece="body"' -D tab_angle=$a
done
for a in 45 135; do   # back sockets: only the rail flange on the bent plate, so a 2.5 mm step
  run stl_base/socket_${a}_s25.stl $S -D 'part="assembly"' -D 'piece="body"' -D tab_angle=$a -D step_h=2.5
done
W=../parts/switch_frame/switch_frame.scad
run stl_base/switch_frame.stl $W -D 'piece="frame"'
run stl_base/switch_body.stl $W -D 'piece="switch"'
run stl_base/lego_plate.stl ../parts/lego_plate/lego_plate.scad
run stl_base/lego_adapter.stl ../parts/lego_adapter/lego_adapter.scad
for w in mount board hardware; do   # OTOS mount, in its arm frame
  run stl_base/otos_$w.stl ../parts/otos_mount/otos_mount.scad -D 'part="assembly"' -D "show=\"$w\""
done
for w in holder phone screws; do   # phone holder, in its own frame
  run stl_base/phone_$w.stl ../parts/phone_holder/phone_holder.scad -D "part=\"$w\""
done
for v in plug open_back; do
  run stl_base/bracket_$v.stl $B -D 'part="assembly"' -D 'piece="body"' -D at_z=0 -D "variant=\"$v\""
done

# 2. every piece in place
F=../assembly/frame.scad
pieces="top_plate top_screws tlego_front tlego_centre tlego_back tlego_left tlego_right tlego_screws_fitted tlego_screws_new shelf shelf_screws rail_left rail_right flat_front flat_front_bottom flat_back flat_mid adapt_fl adapt_fr adapt_ml adapt_mr lego_left lego_right hub hub_usb otos_mount otos_board otos_hw converter makita switch_frame switch phone_holder phone phone_screws"
for c in fl fr bl br; do pieces="$pieces vertical_$c socket_$c top_$c shelfbr_$c bentT_$c bentB_$c motor_$c wheel_$c"; done
for p in $pieces; do run stl/$p.stl $F -D "piece=\"$p\""; done

# 3. pack
/opt/homebrew/bin/uv run -q --with numpy python pack.py stl template.html "$out/frame.html"
bash build_lidar.sh   # the lidar pavilion page (cwd is this folder)
bash build_otos.sh    # the OTOS mount page
