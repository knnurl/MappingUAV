# Gate 5 verification: Aerostack2 behaviours

**Status: PASS (operator, 2026-12-22), except the geofence hard-limit action** (finding 5; fix on branch
`fix/geofence-land-mode`, to be checked props-off on the FC before it flies). Part E (systemd, VD-001) not run.

| | |
|---|---|
| Gate | `gate5_as2_behaviors` (runbook `docs/gate5_as2_runbook.txt`) |
| Tokens | `gate4_tethered_hover: PASS`, `gate5_debt_review: PASS` (operator) |
| Status | Part A and Part C done (props off, 2026-12-21/22). Parts D and E not started |
| Operator | Pilot on RC (FlySky). The agent ran T1-T3 and the checks; arming in C4b/C5 was by AS2 service call, only after the pilot put PX4 in Offboard on RC8, props confirmed off |
| Logs | `~/flight_logs/gate5_session/` (t1-t3 logs, `c3.log`, `c4a.log`, `c4b_motors.log`, `c5.log`; local) |

## Decisions recorded

| Decision | Source |
|---|---|
| No tether; containment is the geofence watchdog plus the pilot on RC6 | operator 2026-12-21 |
| Geofence 4 × 4 × 2.5 m: x, y ±2.0 m, ceiling 2.5 m, soft band 0.5 m | operator 2026-12-21 (`geofence.yaml`, f927a25) |
| Floor bound `z_max` 0.3 → 0.8 m: at 0.3 the vehicle on the ground sat in the soft band (watchdog alert at every takeoff and landing, against P5) | operator 2026-12-21 (86369ae) |
| **Rule E: Offboard is entered from RC8 only; AS2 may arm only while PX4 reports Offboard** | operator 2026-12-21; implemented in the offboard hold patch, `bench_box.py` and the rig (86369ae) |
| C4 motor-output limit 0.04 (0..1) | operator 2026-12-21 |

## Part A

| Item | Result |
|---|---|
| A0 | Both platform patches applied on 482563b and built; offboard tests 29/29 (22 guard, 7 node; rule E added), none skipped; lint clean |
| A1 | `wp-h-sim` merged to `main` (6729bef): 15/15 packages build; `run_all_tests.sh` passes (402 pure, 234 node, 27 C++) |
| A2 | `external_odom: false` |
| A3 | x [−2.0, 2.0], y [−2.0, 2.0], z [−2.5, 0.8], soft margin 0.5, hysteresis 0.2 |
| A4 | `min_thrust 0.15`; C4 limit 0.04 |
| A5 | `bench_box.py` never requests Offboard: waits up to 60 s for RC8, then arms |
| A6 | `scripts/flight_log_session.sh` records the AS2 topics (platform info, self-localization, motion reference, controller, battery, alerts). AS2 1.1.3 has no `behavior_status` topics: behaviours are actions (`/drone0/TakeoffBehavior`, `GoToBehavior`, `LandBehavior`, `FollowPathBehavior`) |
| A7 | `drone-xrce-agent.service` takes `${DRONE_SERIAL_DEV}`; set it before Part E |

## Part C (props off)

Session 2026-12-22 14:57-15:10, fresh battery 24.40 V (99 %). C1, C2, C6 were run on 2026-12-21 and repeated on
2026-12-22 after the rule E rebuild.

| Step | Result |
|---|---|
| C1 | All four `/fmu/out` topics (`vehicle_control_mode`, `vehicle_odometry`, `sensor_combined`, `battery_status`); both services `/drone0/set_arming_state`, `/drone0/set_offboard_mode`; T3 "External odometry mode: false". **PASS** |
| C2 | `/fmu/in/vehicle_visual_odometry`: 2 publishers (bridge RELIABLE, platform BEST_EFFORT, created but silent); PX4 `uorb top` 10 Hz. **PASS** |
| C3 | OI-10 truth table below. **PASS** |
| C4a | Armed from RC5 in POSITION (15:07:19): nothing on `/fmu/in/trajectory_setpoint` or `/fmu/in/vehicle_rates_setpoint` for 5 s; heartbeat `offboard_control_mode` 100 Hz in PX4. **PASS** |
| C4b | RC8 Offboard, then AS2 arm (15:02:43.8, "Armed by external command"): T3 "OFFBOARD HOLD on the ground: zero velocity, no takeoff", nav_state 14; `actuator_motors` 0.002 / 0.000 / 0.002 / 0.000 throughout (limit 0.04); pilot confirmed the motors spun at idle; PX4 auto-disarmed after 10 s ("auto preflight disarming"); T3 "AS2 commands disabled until the platform node is restarted". **PASS** |
| C5 | RC8 Offboard 15:09:04 → AS2 arm 15:09:05 → pilot flipped RC8 off 15:09:12: nav_state 2, armed, T3 `OFFBOARD_DISABLED` and the K2 latch; **0 setpoints from the Jetson after the exit** (766 during the Offboard ground hold, ~100 Hz zero velocity); motors at idle throughout; PX4 auto-disarmed at 15:09:15 before the kill switch was used. **PASS except the kill step** (kill switch tested 2026-12-01; repeat it here if wanted: arm in Offboard and kill at once) |
| C6 | `/geofence/state` 2 Hz, `data: 0` on the ground (after the `z_max` fix; it read 1 before); bridge state 1; T2 log matches A3. **PASS** |
| C7 | `/drone0/sensor_measurements/battery` present; voltage matches PX4. `percentage` is on a 0-100 scale (40.2 when PX4 said 39.8 %), not ROS's 0-1; the explorer normalises both. **PASS with note** |

### OI-10 truth table

| Row | Situation | PX4 nav_state / armed | AS2 platform/info | T3 log |
|---|---|---|---|---|
| a | RC7 POSITION, disarmed | 2 / no | offboard false, armed false | "Offboard heartbeat only" |
| b1 | RC8 off; AS2 arm request (safety switch on, and again off) | 15 / no | offboard false | "Arm refused: PX4 is not in Offboard: Offboard is entered from the RC switch only"; service success=False |
| b2 | RC8 Offboard, disarmed; 3 samples over 16 s | 14 / no | **offboard true**, armed false | `OFFBOARD_ENABLED`, "OFFBOARD HOLD on the ground" |
| c | RC8 off | 15 (RC7 mode) / no | offboard false | `OFFBOARD_DISABLED` |
| d | RC5 arm in POSITION | 2 / yes | armed true, offboard false | ARMING, then the K2 latch on disarm |

`platform/info.offboard` follows PX4's `vehicle_control_mode.flag_control_offboard_enabled`: true only while PX4 is
actually in Offboard. PX4 accepts and holds Offboard while disarmed. This closes OI-10.

## Part D (props on, free flight, 2026-12-22 afternoon)

Pilot flew and ran T5; the agent watched read-only (no commands to the vehicle). Times local. Battery: 6S 6800 mAh
for D0a/D0b, then 6S 10000 mAh 30C (`BAT1_CAPACITY` 6800 -> 10000, `BAT_AVRG_CURRENT` 23 -> 26, saved). Hover
current 24.7 A (6.8 Ah pack), 27 A (10 Ah pack). Hold figures are from the agent watcher (D0) and from copies of the
T4 bags (D1, D2); the PX4 `.ulg` is still to be downloaded.

| Step | Time | Flown | Evidence | Result |
|---|---|---|---|---|
| D0a | 16:40:47-16:41:45 | Position hover at about 1 m; RC8 to Offboard 16:40:59 for 20 s; re-entry 16:41:25 for 2 s with T3 latched | T3 "OFFBOARD HOLD in the air at NED 0.25 -0.35 -0.89"; drift 0.07 m horizontal, 0.04 m vertical; re-entry held, drift 0.07 m | hold within ±10 cm; 20 s instead of 30 s, accepted by the operator |
| D0b | 16:50:55-16:51:22 | Position hover, RC8 off; `set_offboard_mode` call at 16:51:02 | success=False; T3 "Offboard request refused: PX4 is not in Offboard: Offboard is entered from the RC switch only"; no Offboard entry | pass on step 2; step 3 (`gate5_cmd.sh takeoff`) not run |
| D0c | 17:32:19-17:33:21 | fresh T3; RC8 Offboard 17:32:36-17:32:41; `goto 1.0 0 1.0` at 17:32:51 with RC8 off | T3 hold at NED 0.44 -0.32 -0.71; go_to "Behavior reject, platform is not flying"; no motion | partial (the second RC8 re-entry was not flown); accepted by the operator |
| D1 | 17:42:13-17:43:15 | AS2 arm in Offboard, takeoff to 0.75 m at 0.3 m/s, hover, AS2 land at 0.3 m/s | takeoff_success 17:42:27; hover 17:42:29-17:43:02: max deviation x 7.0, y 5.9, z 8.0 cm, mean height 0.74 m | within ±10 cm; about 33 s instead of 60 s, accepted by the operator |
| D2 | 17:52:15-17:53:36 | takeoff 0.8, `goto 1.0 0 0.8`, `goto 0 0 0.8`, land at 0.2 m/s | leg out NED dx -0.03, dy +1.02 m; leg back dx -0.04, dy -0.99 m; height 0.73-0.81 m | P3: legs in the commanded direction (forward = NED +y) |
| D3 | 18:03:14-18:04:31 (0.2 m/s); 18:11:36-18:12:22 (0.5 m/s) | `bench_box.py` | both runs: takeoff, 5 go_to, land all SUCCESS; no geofence or guard alert | 2 complete runs, one at 0.5 m/s; P4 asks 3 consecutive at 0.5 m/s: operator's call |
| D4 | 18:28:37-18:29:32 | fresh T3; AS2 takeoff 0.8, Offboard hover, RC8 off at 18:29:11, hand landing | takeoff_success 18:28:52 (max 0.82 m); T3 OFFBOARD_DISABLED at 18:29:11, PX4 to Position; disarmed 18:29:32; no alerts | takeover works; hold after the takeover to be read from the `.ulg` (T4 was not recording) |
| goto test | 18:47:41-18:50:24 | takeoff 0.8; goto (1,0,0.8), (1,0,1.5), (1,0,1.2), (0,0,0.8), (1,1,1.2), (1,-1,1.2); land at 0.2 m/s | all SUCCESS; settled error 0-8 cm horizontal, 0-2 cm vertical; left (+y) and right (-y) correct; max height 1.52 m | go_to in x, y and z verified |
| (unplanned) | 18:13:41-18:15:18; 18:16:25-18:17:07 | pilot in Position to the forward edge | HARD at NED y 2.01 / 2.02 m, LAND confirmed by PX4; pilot override at once; second landing completed, auto-disarm in LAND | geofence land path works; uncommanded yaw, see finding 5 |

Operator verdict (2026-12-22, about 18:35): **Gate 5 passed except the geofence hard-limit action** (finding 5).
`docs/gate_status.yaml` is the operator's.

## Findings

1. Every disarm or Offboard exit, including PX4's 10 s auto-disarm and an RC disarm, latches the platform (K2): T3
   was restarted after C3, C4a, C4b and C5. Part D needs a T3 restart before every flight.
2. `COM_DISARM_PRFLT` 10 s bounds every ground step: takeoff must follow arming within 10 s in Part D.
3. Preflight warnings "Yaw estimate error" / "heading estimate not stable" appear only before EV reaches PX4.
4. A T3 started while armed, or while RC8 is in Offboard, latches at the next disarm or RC8 exit: restart T3 on the
   ground, disarmed, with RC8 off (D2 attempt at 17:51 was refused for this reason).
5. Geofence LAND turned the vehicle: after the HARD breach at 18:16:58 the heading went from 95° to 198° during the
   descent and on the floor, with a 0.75 m slide; the first landing (18:14:02) turned 93° -> 80° before the pilot
   overrode. Confirmed in the `.ulg`: PX4's own yaw setpoint swept about 45°/s in LAND (`MPC_YAW_MODE` 0, facing the
   landing point). The watchdog sent `NAV_LAND` with every parameter 0 (param4 = yaw 0 rad, param5/6 = lat/lon 0, where
   MAVLink asks for NaN). Fix on branch `fix/geofence-land-mode`: switch PX4 to its Land mode (`DO_SET_MODE`
   AUTO.LAND), no yaw or position. Pure tests pass; node tests and a ground check pending; not flown.
6. PX4 did not auto-disarm after the D2 landing (26 s, until the kill switch). Cause (from the `.ulg`): after AS2's
   land success the last descent velocity keeps being sent; PX4's land detector needs a commanded descent of at least
   about 0.9 x `LNDMC_Z_VEL_MAX` (0.25) = 0.225 m/s. D1 and D3 landed at 0.3 m/s: D1 auto-disarmed 8 s after AS2's
   success; in D3 the pilot flipped RC8 off before that. D2 and the goto test landed at 0.2 m/s (`gate5_cmd.sh` default
   changed that afternoon at the pilot's request) and never reached ground contact. Land at >= 0.3 m/s, or RC8 off with
   the throttle down after touchdown (disarm within about 5-9 s).
7. Each new ROS 2 node (CLI call, T3 or preflight start) gives 1-3 EKF resets of about 1 cm (max 1.0 cm xy, 2.0 cm z).
   Twice a T3 start stalled the LIO stream past the guard's 1 s limit (3.2 s at 17:35:56, 1.1 s at 18:19:54), the
   bridge BLOCKED and T1 had to be restarted; a ground test of single node starts showed LIO gaps of at most 0.11 s.
   A third 1.1 s gap came at 18:34:40 on the ground with no T3 start (QGC log download running); cause open.
   P5 ("zero EKF resets") is deferred by the operator.
8. Reading a live rosbag `.db3`, even read-only, crashed the T4 recorder ("database is locked"): read copies only.
9. A stack started with `CYCLONEDDS_URI` (exported in `~/.bashrc`) was split from T5 and the preflight; the export
   was disabled on the Jetson at 17:25 with the operator's agreement.
10. Position takeoff needs a firm throttle (about 80 %) straight after arming, or the 10 s auto-disarm fires.
11. An AS2 takeoff aborted with RC8 never ends: the goal stays RUNNING, T5 `takeoff` waits, and the next Ctrl-C of
    T3 aborts `takeoff_behavior_node` (exit -6, Ubuntu crash report; 18:26:56 and 18:28:07). No effect in flight.
    Until fixed: after aborting a takeoff with RC8, Ctrl-C T5 as well.
12. AS2's takeoff leaves the ground about 8 s after the goal starts (D1, D4) with the 10 Ah pack; at 18:27:27 the
    vehicle slid 0.22 m sideways while light on its skids and the pilot aborted.

## Debt status (evidence for the operator)

| Entry | Evidence so far | Suggests |
|---|---|---|
| VD-005 (platform against the real FC) | C1, C2, C3, C4: topics, QoS, offboard flag, heartbeat, arming path all as designed | closable on this evidence |
| OI-10 | truth table above | closable |
| VD-010 (offboard hold patch closed loop) | ground half (C4b, C5); in-air half: D0a and D0c entries held within 7 cm, a latched re-entry also held | closable on this evidence, operator's call |
| VD-004 (AS2 takeoff/go_to/land) | D1, D2, D3: takeoff, go_to, land all succeeded on the vehicle; findings 5 and 6 open | after D4 and the land findings |
| VD-001 (systemd) | not yet | Part E |

Only the operator closes debt entries and writes `gate_status.yaml`.
