#!/usr/bin/env bash
# Satu lomba penuh tanpa jendela, lalu cetak hasil wasit. Argumen diteruskan ke race.launch.py.
# Dijalankan di dalam container lewat: ./dronectl trial [vision:=false speed:=4.0 ...]
# TRIAL_BAG=poses|full merekam rosbag ke $out/bag (full = termasuk gambar kamera, sekitar 28 MB/detik).
set -uo pipefail
sim_args=()   # argumen yang juga dibutuhkan simulasi
for arg in "$@"; do [[ $arg == track:=* || $arg == nav:=* ]] && sim_args+=("$arg"); done
set -m   # tiap proses latar punya grup sendiri dan tetap menerima SIGINT
out="${TRIAL_DIR:-/project/runs/trial}"
limit="${TRIAL_TIMEOUT:-90}"
mkdir -p "$out"
rm -rf "$out/result.json" "$out/bag"

ros2 launch drone_racing sim.launch.py headless:=true "${sim_args[@]}" >"$out/sim.log" 2>&1 &
sim=$!
race=
logger=
bag=
cleanup() {
  for pid in $race $logger $bag $sim; do kill -INT -- "-$pid" 2>/dev/null; done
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
if [[ -n "${TRIAL_BAG:-}" ]]; then
  topics=(/clock /ground_truth /fmu/out/vehicle_odometry /fmu/out/sensor_combined
          /vio/odometry /gate_detections /gates /racer_state)
  [[ $TRIAL_BAG == full ]] && topics+=(/camera/image)
  ros2 bag record -s mcap -o "$out/bag" --max-cache-size 500000000 --topics "${topics[@]}" >"$out/bag.log" 2>&1 &
  bag=$!
  sleep 3
fi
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
