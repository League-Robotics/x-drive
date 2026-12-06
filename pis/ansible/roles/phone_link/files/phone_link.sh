#!/bin/bash
# Keep the USB link to the voice phone: adb forward of its audio API, screen on while charging,
# the app running. Runs as root (adb's key in /root/.android is the one the phone allowed).
PORT=${1:-8090}; APP=${2:-org.jointheleague.xdrive/.MainActivity}
while true; do
  adb wait-for-usb-device
  state=$(adb get-state 2>&1)
  if [ "$state" != device ]; then
    echo "phone: $state (on the phone: tick 'Always allow' and tap Allow)"; sleep 10; continue
  fi
  adb forward tcp:$PORT tcp:$PORT && echo "phone: forwarding $PORT"
  adb shell svc power stayon usb
  adb shell pidof org.jointheleague.xdrive >/dev/null || { echo "phone: starting the app"; adb shell am start -n "$APP"; }
  while [ "$(adb get-state 2>/dev/null)" = device ]; do
    adb forward --list | grep -q "tcp:$PORT" || adb forward tcp:$PORT tcp:$PORT
    sleep 5
  done
  echo "phone: gone"
done
