#!/usr/bin/env bash
# pis/tools/lights_watch.sh [MINUTES] — keep the garage lit during an unattended run, the way the
# Robot Garage Wiki says to (garage-lights page): look at a camera frame; only if it is dark, switch
# the garage_lights Shelly on once. No keeper loop: the relay is never re-sent "on" while it is light.
# The PIR toggles the relay on every edge, so the lights can go out mid-run when the room goes still.
END=$(( $(date +%s) + ${1:-120} * 60 ))
while [ "$(date +%s)" -lt "$END" ]; do
  B=$(curl -s -m 8 http://192.168.4.100/api/frame/color.jpg | python3 -c "
import sys, io
try:
    from PIL import Image
    im = Image.open(io.BytesIO(sys.stdin.buffer.read())).convert('L').resize((64, 36))
    px = list(im.getdata()); print(int(sum(px) / len(px)))
except Exception:
    print(-1)")
  if [ "$B" -ge 0 ] && [ "$B" -lt 25 ]; then
    curl -s -m 6 "http://garage_lights.home/rpc/Switch.Set?id=0&on=true" >/dev/null
    echo "$(date +%T) dark (brightness $B of 255): switched garage_lights on"
  fi
  sleep 45
done
