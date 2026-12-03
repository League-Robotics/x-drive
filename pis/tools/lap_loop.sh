#!/usr/bin/env bash
# pis/tools/lap_loop.sh PREFIX — laps of the tour at rising top speeds until the battery is low
# (under 10.7 V at the start of a lap). Each lap: pis/tools/lap_practice.sh; ceiling tags logged.
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
p="$1"; n=0
for v in 0.45 0.50 0.55 0.60 0.60 0.60 0.60 0.60 0.60 0.60 0.60 0.60; do
  mv=$(curl -s -m 5 http://192.168.4.100/drive/status.json | python3 -c "import json,sys; print(json.load(sys.stdin)['battery_mv'])")
  echo "== lap $n at $v m/s, battery $mv mV"
  [ "${mv:-0}" -lt 10700 ] && { echo "battery low: stopping"; break; }
  vr=$(python3 -c "print(min($v, 0.45))")
  (uv run -q pis/tools/ceiling_log.py pis/scratch/data/ceiling_${p}.jsonl --secs 420 > /dev/null 2>&1 &)
  ./pis/tools/lap_practice.sh ${p}_${n}_$(echo $v | tr -d .) $v --v-rough $vr --flyby 2>&1 | grep -v "^ *[0-9.]*s " | tail -2
  pkill -f "ceiling_log.py pis/scratch/data/ceiling_${p}" 2>/dev/null
  n=$((n+1))
done
echo "== done after $n laps"
