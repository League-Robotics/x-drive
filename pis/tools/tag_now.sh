#!/usr/bin/env bash
# pis/tools/tag_now.sh [SECONDS] — where AprilCam's floor camera (buzzkill camera 7) sees the robot's
# tag (36h11 #62) right now: prints "wx wy yaw n" (cm, cm, radians, detections) averaged over SECONDS
# (default 2), or nothing if it is not in view. Uses AprilCam's own detection (tag_record.py).
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KEY="${HERE}/../../../../home-projects/busboom-home-network/config/files/ansible"
ssh -i "$KEY" -o StrictHostKeyChecking=no -o ConnectTimeout=6 ansible@192.168.1.23 \
  "cd /tmp && sudo -u aprilcam ~aprilcam/.local/share/pipx/venvs/aprilcam/bin/python -u - 7 62 ${1:-2}" \
  < "${HERE}/tag_record.py" 2>/dev/null | awk -F, 'NR>1 && NF==7 {n++; x+=$5; y+=$6; s+=sin($7); c+=cos($7)} END {if (n) printf "%.1f %.1f %.4f %d\n", x/n, y/n, atan2(s, c), n}'
