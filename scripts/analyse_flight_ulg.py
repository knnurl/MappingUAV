"""Summarise a flight .ulg: armed periods (mode, throttle stick, takeoff state), and per flight vibration,
attitude, stick means, EV innovation test ratios, rangefinder use, resets, touchdown peaks.
Usage: analyse_flight_ulg.py LOG.ulg [HH:MM:SS of the first arm, to print wall-clock times]"""
import sys, datetime
import numpy as np
from pyulog import ULog

f = sys.argv[1]
TOPICS = ['vehicle_status', 'manual_control_setpoint', 'takeoff_status', 'vehicle_land_detected',
          'vehicle_local_position', 'vehicle_attitude', 'vehicle_imu_status', 'distance_sensor',
          'estimator_status_flags', 'vehicle_visual_odometry', 'estimator_innovation_test_ratios',
          'sensor_combined', 'actuator_motors', 'battery_status']
u = ULog(f, TOPICS)
def ds(n):
    try: return u.get_dataset(n).data
    except Exception: return None
vs = ds('vehicle_status')
arm = vs['arming_state']; ti = vs['timestamp']
i0 = np.where(arm == 2)[0][0]
T0 = ti[i0]; W0 = datetime.datetime.strptime(sys.argv[2] if len(sys.argv) > 2 else "00:00:00", "%H:%M:%S")
wall = lambda t: (W0 + datetime.timedelta(seconds=(float(t) - float(T0)) / 1e6)).strftime("%H:%M:%S")
NAV = {1: 'ALT', 2: 'POS', 15: 'STAB', 0: 'MAN'}

# armed periods with mode
edges = np.where(np.diff(arm.astype(int)) != 0)[0] + 1
per = []; s = ti[0] if arm[0] == 2 else None
for e in edges:
    if arm[e] == 2: s = ti[e]
    elif s is not None: per.append((s, ti[e])); s = None
if s is not None: per.append((s, u.last_timestamp))
mc = ds('manual_control_setpoint'); ts = ds('takeoff_status'); ld = ds('vehicle_land_detected')
lp = ds('vehicle_local_position')
print("log covers %s .. %s, %d armed periods" % (wall(u.start_timestamp), wall(u.last_timestamp), len(per)))
print("\n== armed periods: mode, max throttle stick (-1..1), takeoff_state max, airborne time, max height")
flights = []
for a, b in per:
    k = np.searchsorted(ti, a); mode = NAV.get(int(vs['nav_state'][min(k, len(ti)-1)]), vs['nav_state'][k])
    m = (mc['timestamp'] >= a) & (mc['timestamp'] <= b)
    thr = mc['throttle'][m] if m.any() else np.array([np.nan])
    tsm = (ts['timestamp'] >= a) & (ts['timestamp'] <= b) if ts is not None else None
    tko = int(ts['takeoff_state'][tsm].max()) if ts is not None and tsm.any() else -1
    lm = (ld['timestamp'] >= a) & (ld['timestamp'] <= b)
    air = ~ld['landed'][lm].astype(bool)
    t_air = 0.0
    if air.any():
        tt = ld['timestamp'][lm]; t_air = (tt[air][-1] - tt[air][0]) / 1e6
    pm = (lp['timestamp'] >= a) & (lp['timestamp'] <= b)
    h = (lp['z'][pm][0] - lp['z'][pm]).max() if pm.any() else 0
    # time throttle spent above 0.25 / 0.5
    dt = np.median(np.diff(mc['timestamp'][m])) / 1e6 if m.sum() > 1 else 0
    print("%s-%s %-4s %4.0fs | thr max %+.2f, >0.25 for %4.1fs, >0.5 for %4.1fs | takeoff_state max %d | airborne %5.1fs | max h %.2f m"
          % (wall(a), wall(b), mode, (b-a)/1e6, np.nanmax(thr), (thr > 0.25).sum()*dt, (thr > 0.5).sum()*dt, tko, t_air, h))
    if air.any(): flights.append((tt[air][0], tt[air][-1], mode))

att = ds('vehicle_attitude'); imu = ds('vehicle_imu_status'); dsn = ds('distance_sensor')
sf = ds('estimator_status_flags'); sc = ds('sensor_combined'); itr = ds('estimator_innovation_test_ratios')
vo = ds('vehicle_visual_odometry'); am = ds('actuator_motors')
def q2rp(q0, q1, q2, q3):
    roll = np.degrees(np.arctan2(2*(q0*q1 + q2*q3), 1 - 2*(q1*q1 + q2*q2)))
    pitch = np.degrees(np.arcsin(np.clip(2*(q0*q2 - q3*q1), -1, 1)))
    yaw = np.degrees(np.arctan2(2*(q0*q3 + q1*q2), 1 - 2*(q2*q2 + q3*q3)))
    return roll, pitch, yaw
for (a, b, mode) in flights:
    print("\n== FLIGHT %s -> %s (%.0f s airborne, %s)" % (wall(a), wall(b), (b-a)/1e6, mode))
    w = lambda d: (d['timestamp'] >= a) & (d['timestamp'] <= b)
    m = w(imu); print("  vibration: accel metric median %.2f p95 %.2f max %.2f m/s2 | gyro metric median %.3f max %.3f rad/s | accel clipping +%s" % (
        np.median(imu['accel_vibration_metric'][m]), np.percentile(imu['accel_vibration_metric'][m], 95), imu['accel_vibration_metric'][m].max(),
        np.median(imu['gyro_vibration_metric'][m]), imu['gyro_vibration_metric'][m].max(),
        [int(imu['accel_clipping[%d]' % k][m][-1] - imu['accel_clipping[%d]' % k][m][0]) for k in range(3)]))
    m = w(sc); print("  raw accel std x %.2f y %.2f z %.2f m/s2" % tuple(sc['accelerometer_m_s2[%d]' % k][m].std() for k in range(3)))
    m = w(am); ctl = np.vstack([am['control[%d]' % k][m] for k in range(4)])
    print("  motor command median per motor %s, overall median %.2f max %.2f" % (np.round(np.median(ctl, axis=1), 2), np.median(ctl), ctl.max()))
    m = w(att); r, p, y = q2rp(att['q[0]'][m], att['q[1]'][m], att['q[2]'][m], att['q[3]'][m])
    print("  attitude: roll mean %+.1f deg (std %.1f), pitch mean %+.1f deg (std %.1f)" % (r.mean(), r.std(), p.mean(), p.std()))
    m = w(mc); print("  stick means: roll %+.2f pitch %+.2f yaw %+.2f throttle %+.2f" % tuple(mc[k][m].mean() for k in ('roll', 'pitch', 'yaw', 'throttle')))
    m = w(lp)
    vx, vy = lp['vx'][m], lp['vy'][m]
    print("  PX4 velocity mean vx %+.2f vy %+.2f m/s; max |v| %.2f m/s; resets xy +%d z +%d heading +%d" % (
        vx.mean(), vy.mean(), np.hypot(vx, vy).max(),
        lp['xy_reset_counter'][m][-1] - lp['xy_reset_counter'][m][0], lp['z_reset_counter'][m][-1] - lp['z_reset_counter'][m][0],
        lp['heading_reset_counter'][m][-1] - lp['heading_reset_counter'][m][0]))
    m = w(dsn); q = dsn['signal_quality'][m]; d = dsn['current_distance'][m]
    print("  rangefinder: %.2f..%.2f m, quality>0 %.0f%% of samples, valid from %.2f m" % (d.min(), d.max(), 100*(q > 0).mean(), d[q > 0].min() if (q > 0).any() else np.nan))
    m = w(sf); print("  EKF using range height %.0f%% of flight, EV pos %.0f%%, EV height %.0f%%, baro %.0f%%" % tuple(100*sf[k][m].mean() for k in ('cs_rng_hgt', 'cs_ev_pos', 'cs_ev_hgt', 'cs_baro_hgt')))
    if itr is not None:
        m = w(itr)
        for k in ('ev_hpos[0]', 'ev_hpos[1]', 'ev_vpos'):
            if k in itr: print("  EV innovation test ratio %s: median %.2f p95 %.2f max %.2f (>1 = rejected by EKF)" % (k, np.median(itr[k][m]), np.percentile(itr[k][m], 95), itr[k][m].max()))
    m = w(vo); g = np.diff(vo['timestamp'][m]) / 1e6
    print("  EV samples %d, max gap %.2f s" % (m.sum(), g.max() if len(g) else -1))
# touchdown shocks
print("\n== touchdowns: peak |accel| within 1 s after each landing")
for (a, b, mode) in flights:
    m = (sc['timestamp'] >= b - 0.5e6) & (sc['timestamp'] <= b + 1.5e6)
    acc = np.linalg.norm(np.vstack([sc['accelerometer_m_s2[%d]' % k][m] for k in range(3)]), axis=0)
    print("  %s peak %.1f m/s2 (%.1f g)" % (wall(b), acc.max(), acc.max() / 9.81))
