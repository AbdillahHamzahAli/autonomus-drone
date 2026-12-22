#!/usr/bin/env bash
# Satu lomba penuh tanpa jendela, lalu cetak hasil wasit. Argumen diteruskan ke race.launch.py.
# Dijalankan di dalam container lewat: ./dronectl trial [vision:=false speed:=4.0 ...]
set -uo pipefail
track=oval
for arg in "$@"; do [[ $arg == track:=* ]] && track="${arg#track:=}"; done
set -m   # tiap proses latar punya grup sendiri dan tetap menerima SIGINT
out="${TRIAL_DIR:-/project/runs/trial}"
limit="${TRIAL_TIMEOUT:-90}"
mkdir -p "$out"
rm -f "$out/result.json"

ros2 launch drone_racing sim.launch.py headless:=true track:="$track" >"$out/sim.log" 2>&1 &
sim=$!
race=
logger=
cleanup() {
  for pid in $race $logger $sim; do kill -INT -- "-$pid" 2>/dev/null; done
  for _ in $(seq 20); do
    kill -0 -- "-$sim" 2>/dev/null || return
    sleep 0.5
  done
  kill -KILL -- "-$sim" 2>/dev/null
}
trap cleanup EXIT

for _ in $(seq 60); do
  grep -q 'Ready for takeoff' "$out/sim.log" && break
  kill -0 $sim 2>/dev/null || { echo 'Simulasi berhenti:'; tail -20 "$out/sim.log"; exit 1; }
  sleep 1
done
ros2 launch drone_racing race.launch.py report:="$out/result.json" "$@" >"$out/race.log" 2>&1 &
race=$!
[[ -n "${TRIAL_LOGGER:-}" ]] && { python3 "$TRIAL_LOGGER" "$out" & logger=$!; }
for i in $(seq "$limit"); do
  [[ -s "$out/result.json" ]] && break
  if ((i == 20)) && ! grep -q 'status: TAKEOFF' "$out/race.log"; then
    echo 'Drone tidak lepas landas dalam 20 detik.'; break
  fi
  sleep 1
done
grep -E 'status:|dilewati|LOLOS|MELESET|ditemukan|mencari|HASIL|YOLO siap|Error|error' "$out/race.log" | sed -E 's/^\[([a-z_A-Z.]+-[0-9]+)\] \[[A-Z]+\] \[([0-9.]+)\] /\2 /'
[[ -s "$out/result.json" ]] || { echo "TIDAK SELESAI, lihat $out/*.log"; exit 1; }
