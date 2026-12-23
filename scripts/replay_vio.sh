#!/usr/bin/env bash
# Jalankan OpenVINS pada rosbag rekaman (TRIAL_BAG=full) dan cetak drift-nya, tanpa terbang.
# Pemakaian: ./dronectl bash /project/scripts/replay_vio.sh BAG [KEY=NILAI ...]   (mengganti baris konfigurasi)
# Beberapa replay boleh berjalan bersamaan asal ROS_DOMAIN_ID berbeda.
set -uo pipefail
bag=$1; shift
export ROS_DOMAIN_ID=${REPLAY_DOMAIN:-90}
work=$(mktemp -d)
cp "$(ros2 pkg prefix --share drone_racing)"/config/openvins/*.yaml "$work/"
for change in "$@"; do
  grep -qE "^ *${change%%=*}:" "$work"/*.yaml || { echo "parameter tidak ada: ${change%%=*}"; exit 1; }
  sed -i -E "s|^( *${change%%=*}):.*|\1: ${change#*=}|" "$work"/*.yaml
done
set -m
ros2 run drone_racing vio_bridge >"$work/imu.log" 2>&1 & imu=$!
ros2 run ov_msckf run_subscribe_msckf "$work/estimator_config.yaml" --ros-args -r odomimu:=/vio/odometry >"$work/ov.log" 2>&1 & ov=$!
ros2 bag record -s mcap -o "$work/bag" --topics /ground_truth /fmu/out/vehicle_odometry /vio/odometry >"$work/rec.log" 2>&1 & rec=$!
sleep 3
ros2 bag play "$bag" --topics /camera/image /fmu/out/sensor_combined /ground_truth /fmu/out/vehicle_odometry \
  --disable-keyboard-controls >"$work/play.log" 2>&1
sleep 1
for pid in $rec $ov $imu; do kill -INT -- "-$pid" 2>/dev/null; done
sleep 2
kill -KILL -- "-$ov" "-$imu" 2>/dev/null
grep -iE "unable|died|Segmentation" "$work/ov.log" | head -3
python3 "$(dirname "$0")/nav_error.py" "$work/bag" | sed "s#^#[$*] #"
if [[ -n "${KEEP:-}" ]]; then echo "$work"; else rm -rf "$work"; fi
