#!/usr/bin/env python3
"""Score a Gate 4 hover from a flight bag (runbook step A2).

Pass (master plan): position hold within +/-0.10 m for 2 continuous minutes in POSITION mode, zero EKF
resets, no LIO degradation. For every 120 s window this computes max |x - mean|, |y - mean|, |z - mean|
of /fmu/out/vehicle_local_position (and the same for /Odometry), and requires in that window: POSITION
mode throughout (from /fmu/out/vehicle_status, if recorded), xy/z valid, reset counters constant, and
bridge state FORWARDING (/px4_odom_bridge/state == 1, if recorded). Prints the best window.

Usage: gate4_hold_check.py BAG_DIR [window_s=120] [limit_m=0.10]
"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag = sys.argv[1]; WIN = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
LIM = float(sys.argv[3]) if len(sys.argv) > 3 else 0.10
POSCTL = 2
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
lp, lio, nav, arm, gst = [], [], [], [], []
while r.has_next():
    topic, data, t = r.read_next()
    s = t / 1e9
    if 'vehicle_local_position' in topic:
        m = deserialize_message(data, get_message(types[topic]))
        lp.append((s, m.x, m.y, m.z, m.xy_valid and m.z_valid, m.xy_reset_counter, m.z_reset_counter, m.heading_reset_counter))
    elif topic == '/Odometry':
        p = deserialize_message(data, get_message(types[topic])).pose.pose.position; lio.append((s, p.x, p.y, p.z))
    elif 'vehicle_status' in topic:
        m = deserialize_message(data, get_message(types[topic])); nav.append((s, m.nav_state)); arm.append((s, m.arming_state))
    elif topic == '/px4_odom_bridge/state':
        gst.append((s, deserialize_message(data, get_message(types[topic])).data))
if not lp: sys.exit('no vehicle_local_position in bag')
lp = np.array(lp, dtype=float); lio = np.array(lio) if lio else None
have_mode, have_guard = bool(nav), bool(gst)
def step_at(series, ts):  # last value at or before each ts
    a = np.array(series, dtype=float); i = np.searchsorted(a[:, 0], ts, side='right') - 1
    return np.where(i >= 0, a[np.clip(i, 0, None), 1], np.nan)
ts = lp[:, 0]
ok = lp[:, 4] > 0
z_ground = np.median(lp[ts <= ts[0] + 2.0, 3])  # NED: up is negative z
ok &= (z_ground - lp[:, 3]) > 0.3                 # airborne: > 0.3 m above the start height
if have_mode: ok &= step_at(nav, ts) == POSCTL; ok &= step_at(arm, ts) == 2
if have_guard: ok &= step_at(gst, ts) == 1
best = None
for t0 in np.arange(ts[0], ts[-1] - WIN, 1.0):
    m = (ts >= t0) & (ts <= t0 + WIN)
    if m.sum() < WIN * 5 or not ok[m].all(): continue
    if (lp[m, 5:8].max(axis=0) != lp[m, 5:8].min(axis=0)).any(): continue  # a reset inside the window
    dev = np.abs(lp[m, 1:4] - lp[m, 1:4].mean(axis=0)).max(axis=0)
    if best is None or dev.max() < best[1].max(): best = (t0, dev)
print('bag: %s  (%.0f s)  mode recorded: %s  guard state recorded: %s' % (bag, ts[-1] - ts[0], have_mode, have_guard))
if not have_mode: print('WARNING: no /fmu/out/vehicle_status in bag, POSITION mode not checked')
if best is None:
    print('FAIL: no %.0f s window airborne with %svalid estimate, constant reset counters%s' % (WIN, 'POSITION mode, ' if have_mode else '', ', guard FORWARDING' if have_guard else '')); sys.exit(1)
t0, dev = best
print('best %.0f s window starts %.0f s into the bag' % (WIN, t0 - ts[0]))
print('PX4 estimate  max |dev| x %.3f  y %.3f  z %.3f m   (limit %.2f)' % (*dev, LIM))
if lio is not None:
    m = (lio[:, 0] >= t0) & (lio[:, 0] <= t0 + WIN)
    if m.any(): print('LIO /Odometry max |dev| x %.3f  y %.3f  z %.3f m   (cross-check)' % tuple(np.abs(lio[m, 1:4] - lio[m, 1:4].mean(axis=0)).max(axis=0)))
print('RESULT: %s' % ('PASS (position-hold criterion; resets and LIO health also need the .ulg check)' if dev.max() <= LIM else 'FAIL'))
