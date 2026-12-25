#!/usr/bin/env python3
"""Sensor yang benar-benar dipakai EKF2 menurut log PX4 (.ulg terbaru kalau tidak disebut).

Pemakaian: ./dronectl python3 /project/scripts/ekf_sources.py [file.ulg]
"""
from pathlib import Path
import sys

from pyulog import ULog

from drone_racing.drone import MODEL

FLAGS = ('cs_gnss_pos', 'cs_gnss_vel', 'cs_gps_hgt', 'cs_baro_hgt', 'cs_mag_hdg', 'cs_mag_3d', 'cs_mag',
         'cs_ev_pos', 'cs_ev_vel', 'cs_ev_hgt', 'cs_ev_yaw', 'cs_inertial_dead_reckoning')

path = sys.argv[1] if len(sys.argv) > 1 else max((Path.home() / f'px4_{MODEL}/log').rglob('*.ulg'),
                                                      key=lambda log: log.stat().st_mtime)
data = ULog(str(path), ['estimator_status_flags']).get_dataset('estimator_status_flags').data
air = data['cs_in_air'] > 0
print(path, f'- {air.sum()} sampel di udara')
for flag in FLAGS:
    if flag in data:
        print(f'{flag:28s} {100 * data[flag][air].mean():5.1f}%')
