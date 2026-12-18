# Gate 4 progress, 2026-12-01 (bench session, not yet a verification transcript)

Runbook: `docs/gate4_runbook.txt`. Parameter changes and their reverts: `docs/param_changes_2026-12-01.md`.
Status: Part 0 done, Part 1 done (operator), Part 2 partial (low throttle only). Nothing has flown.

## Part 0 (props off)

| Step | Result |
|---|---|
| 0.1 | Params read over USB to `docs/px4_params_2026-12-01.params`; `param_check.py`: 0 of 36 differ. SDLOG_MODE 2, SDLOG_PROFILE 129 already set |
| 0.2-0.3 | Chain up: EV 10.0 Hz, one publisher, FORWARDING rejected=0, PX4 xy/z valid |
| 0.4 | 4 min (18:49:54-18:53:34): reset counters unchanged, FORWARDING forwarded=3747 rejected=0, PX4 drift x 1 cm, y 1.5 cm, z < 0.5 cm |
| 0.4 log | `log_17` (18:43-19:40): zero EKF resets in ~45 min of healthy EV (R1 did not recur) |
| 0.5 | Kill switch on RC6 works (operator). ESCs calibrated in QGC. PWM_MAIN_MIN1-4 1000 -> 1150 (motors stopped instead of slowing on stick input at 1000) |
| 0.6 | LiDAR cut ~19:36:37: BLOCKED latched 19:37:14 (36.8 s gap incl. Mid-360 boot), forwarded count frozen, PX4 rx 0 B/s, xy_valid false, position held within 2 cm. Not confirmed: STALE within 1 s (not logged, not watched live) |

VD-011 evidence (for the operator to judge): guard FORWARDING with zero rejections over the quiet run;
real power cuts at 18:20 (15.5 s), 19:02 (50.8 s, ESC calibration battery unplug) and 19:36 (deliberate)
each latched BLOCKED; no EV reached PX4 afterwards; PX4 did not jump to the new LIO origin.

## Part 1 (operator)
Done, without foam standoffs. TELEM2 lead was broken (no bytes from FC TX) and repaired; strain relief owed.

## Part 2 (props on, strapped) - partial
`log_18` (20:10:40-20:40:20), runs 20:36-20:39, battery 24.6 V:
- Motor command median 0.07, max 0.33; never near hover (MPC_THR_HOVER 0.62).
- EV vs motors-off reference: max 2.8 cm, median 1.7 cm (pass < 3 cm at this throttle).
- Accel clipping 0; accel vibration metric median 0.7-1.0 m/s2, peaks ~2; no EKF resets.
- 20:38:30 run: motors 1 and 3 (front pair) at 1413 us, 2 and 4 at idle 1130 us for ~24 s: Stabilized
  integrator wound up commanding nose-up while strapped. PX4 thinks the frame is nose-down: check the
  base level and QGC roll/pitch on a level surface; Level Horizon calibration if not ~0.
- Not done: hover-throttle hold, vibration verdict at hover, idle-at-1150 check under prop load on record.

Operator decision 2026-12-01: straps unreliable, skip the strapped hover-throttle hold and go to the
tethered hover (later). Runbook Part 2 said "no flight until this passes"; the hover vibration and LIO
check moves into the first flight: watch T3 and the guard on hop 3.1, pull the .ulg after 3.1-3.2.

## Open before flying
1. Level check / Level Horizon calibration (finding above).
2. Rangefinder: valid at 0.8 m by hand (dist_bottom_valid, kinematically consistent) but EKF2 uses it
   only in air (EKF2_RNG_CTRL 1). Confirm rng_hgt=1 in the first hop's .ulg. Until then the LIO-loss
   height fallback is baro, which drifted up to ~0.9 m over 20 min on the bench.
3. TELEM2 lead strain relief.
4. Runbook 0.2 bench DDS env is wrong with the XRCE agent (PX4 got no EV). Working env for all terminals:
   `source ~/colcon_ws/install/setup.bash; unset ROS_LOCALHOST_ONLY CYCLONEDDS_URI`; `ros2 daemon stop`
   once after the unset; echo with `--no-daemon`. Runbook fix owed.
5. After any agent restart, reboot the FC if PX4 topics do not appear (client stays on the dead agent).
6. LiDAR runs off the flight battery: a battery swap restarts LIO and latches the guard BLOCKED; restart T1.
7. COM_LOW_BAT_ACT 0 (warn only, operator choice); land at the first low-battery warning.
8. SiK NETID change half done; wireless QGC unavailable until fixed (see the change note).
9. Ten-second auto-disarm (COM_DISARM_PRFLT 10): take off promptly after arming.

## Bringup that worked (operator terminals; copy-paste version in docs/gate4_terminals.txt)
    T1: source ~/colcon_ws/install/setup.bash; unset ROS_LOCALHOST_ONLY CYCLONEDDS_URI
        ros2 launch drone_bringup gate3_fusion.launch.py \
          serial_dev:=/dev/serial/by-id/usb-FTDI_TTL232RG-VSW3V3_FTADW2E6-if00-port0
    T2: ros2 topic echo --no-daemon /px4_odom_bridge/status
    T3: ros2 topic echo --no-daemon /Odometry --field pose.pose.position

Logs: `~/.qgc-docker/Documents/log_15_...17-57-40.ulg`, `log_17_...19-40-54.ulg`, `log_18_...20-40-20.ulg`.
