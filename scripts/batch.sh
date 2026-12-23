#!/usr/bin/env bash
# Ulangi lomba beberapa kali dan catat satu baris per penerbangan ke runs/batch.tsv.
# Pemakaian (di host): scripts/batch.sh JUMLAH [argumen trial ...]   contoh: scripts/batch.sh 5 nav:=vio track:=slalom
set -uo pipefail
cd "$(dirname "$0")/.."
count=$1; shift
for i in $(seq "$count"); do
  rm -f runs/trial/result.json
  TRIAL_BAG=poses ./dronectl trial "$@" >runs/batch.log 2>&1
  row=$(python3 - <<'PY'
import json
try:
    r = json.load(open('runs/trial/result.json'))
    print(f"{r['passed']}/{r['total']}", f"meleset={len(r['missed'])}", f"ruang={r['min_margin_m']}", f"waktu={r['first_to_last_gate_s']}", sep='\t')
except FileNotFoundError:
    print('TIDAK SELESAI')
PY
)
  drift=$(./dronectl python3 /project/scripts/nav_error.py /project/runs/trial/bag 2>/dev/null \
    | grep 'vio/odometry' | grep -oE '(jarak_m|maks_m|drift_%)=[^ ]*' | tr '\n' '\t')
  printf '%s\t%s\t%s\t%s\n' "$(date +%H:%M:%S)" "$*" "$row" "$drift" | tee -a runs/batch.tsv
done
