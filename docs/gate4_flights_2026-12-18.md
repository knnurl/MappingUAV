# Gate 4 flights, 2026-12-18 (first flights; not yet a verification transcript)

Runbook: `docs/gate4_runbook.txt`. Bench state before this: `docs/gate4_progress_2026-12-01.md`.
Bringup used: `docs/gate4_terminals.txt` (default DDS env; the runbook 0.2 bench env cannot see the XRCE agent).
Pilot flew; the agent watched read-only over XRCE and sent nothing to the vehicle.
Times are the live-watch wall clock. `scripts/analyse_flight_ulg.py LOG.ulg 18:24:12` reproduces them
(the log's first arm is 75 s before the watch's first one).

## Summary

| # | Time | Mode | Airborne | Max height | Notes |
|---|---|---|---|---|---|
| 1 | 18:31:04 | Stabilized | ~9 s | 1.05 m | slid ~0.9 m |
| 2 | 18:31:52 | Stabilized | ~1 min 50 s | 1.64 m | hand-flown around the spot |
| 3 | 18:40:07 | Altitude | ~2 min 30 s | 2.36 m | first Altitude takeoff; height hold worked |
| 4 | 18:52:35 | Altitude | ~1 min 45 s | 2.14 m | mapping flight, 12.7 m across the space and back, 42.6 m path |

Across all four: zero EKF resets in the air, zero EV rejections by the bridge guard, EV innovation test
ratios at most 0.43 (median 0.00), longest EV gap 0.24 s, no accel clipping, touchdowns 1.1-1.2 g.
Not a Gate 4 pass attempt: no Position-mode hover was flown.

## Findings

1. **LIO under real flight vibration is fine** (the open Part 2 question). PX4 accepted every EV sample with
   test ratios ~0. In flight 4 the bag shows PX4 and LIO horizontal positions within 0.14 m (median 0.00)
   for the whole flight, LIO's largest single step 0.105 m.
2. **Altitude-mode takeoff needs a firm stick.** 15 Altitude arms auto-disarmed after 10 s: the throttle PX4
   saw never exceeded +0.24 (-1..1), takeoff_state stayed READY_FOR_TAKEOFF. The flights that took off saw
   +0.67 / +0.76. Push to ~85 % to start the takeoff (climb is capped at MPC_Z_VEL_MAX_UP 0.5 m/s), then centre.
3. **Sideways slide in Stabilized/Altitude = level horizon never calibrated.** SENS_BOARD_X_OFF and
   SENS_BOARD_Y_OFF are 0. On the ground with sticks centred PX4 reads roll +1.1 deg, pitch -1.4 deg; in
   flight the pilot held roll +0.04 / pitch +0.03 stick on average (MPC_MAN_TILT_MAX 35 deg -> ~1.4 / 1.0 deg),
   i.e. cancelling that offset. 1.5 deg gives ~0.26 m/s2: 0.5 m in 2 s. Fix: QGC Level Horizon on a verified
   level surface before the next flight.
4. **Rangefinder height works in the air.** EKF used range height 60-72 % of the longer flights (conditional,
   EKF2_RNG_CTRL 1). distance_sensor.signal_quality is always 0 (driver does not report it).
   Closes the 2026-12-01 open item.
5. **Vibration at hover: worth a look.** vehicle_imu_status accel metric median ~4.5 m/s2 (p95 ~6, max 8.6),
   vs ~0.7 props off and ~1 at low throttle in December; no clipping, estimator unaffected. Check Flight Review's
   vibration plot; balance props / check motor mounts if it is yellow or red.
6. **Guard warnings are real speed.** warned counts (step > 0.10 m between 10 Hz samples) came in bursts during
   manoeuvres; PX4 logged up to 1.9 m/s. 0 rejected. Bursts with the vehicle carried after landing are expected.
7. **Live-watch false alarm, recorded so it is not repeated.** During flight 4 the agent called a PX4/LIO
   divergence from one LIO sample matched to the wrong moment; the bag shows they agreed throughout.
   Compare from a bag or log, not from single live samples.
8. Hover current ~23 A on 6S; battery 95 % -> ~49 % over the four flights.

## Map

`docs/maps/room_flight_2026-12-18.pcd` (1.43 M points, 5 cm voxels, frame `camera_init`) and `.png`
(top and side views with the flight path), built from flight 4's `/cloud_registered`:

    PYTHONNOUSERSITE=1 python3 scripts/build_map_from_bag.py ~/maps/room_flight_2026-12-18 out.pcd 0.05
    scripts/view_map.sh docs/maps/room_flight_2026-12-18.pcd ~/maps/room_flight_2026-12-18   # RViz

The Mid-360 sees to 40 m, so the map spans ~36 x 52 x 20 m of the surrounding building, not just the flown area.
FAST-LIO's own `pcd_save` path is commented out in this build (`laserMapping.cpp`), so `pcd_save_en` cannot
produce a map; recording `/cloud_registered` can. Recording it in flight goes against the runbook's recording
policy; it was done here by operator decision, with no visible effect on LIO (finding 1).

## Raw data (local only, too large for the repo; back up off the Jetson)

| File | Size | sha256 (first 16) |
|---|---|---|
| `~/flight_logs/2026-12-18_ulg/log_19_2026-12-18-18-44-02.ulg` (flights 1-3) | 99 MB | a81934b63fbfaf53 |
| `~/flight_logs/2026-12-18_ulg/log_19_2026-12-18-18-57-52.ulg` (flights 1-4) | 129 MB | c3c8099411530289 |
| `~/flight_logs/gate4_2026-12-18_{1,2,3}/` (flight bags) | 0.1 / 37 / 23 MB | c96abca2cf964239 / f7ad2c839cc2375d / 3bcda5ffa70e74d7 |
| `~/maps/room_flight_2026-12-18/` (flight 4: /cloud_registered, /Odometry, PX4 position, guard) | 427 MB | 37f72f84d176dabe |
| `~/maps/room_2026-12-18_bag/` (ground recording, vehicle static: clouds + raw /livox/lidar + /livox/imu) | 854 MB | ec4fda9d81eb7eeb |

## Open before a Position-mode hover (runbook 3.3)

1. Level Horizon calibration.
2. Tape-measure takeoff-to-landing distance of a flight and compare with LIO's (flight 4: LIO says 1.00 m after
   42.6 m flown) to put a number on LIO drift.
3. Flight Review vibration check.
4. Runbook updates owed: bench DDS env (0.2), Altitude takeoff stick technique, recording policy decision.
