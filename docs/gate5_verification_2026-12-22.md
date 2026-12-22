# Gate 5 verification: Aerostack2 behaviours (in progress)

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

## Findings

1. Every disarm or Offboard exit, including PX4's 10 s auto-disarm and an RC disarm, latches the platform (K2): T3
   was restarted after C3, C4a, C4b and C5. Part D needs a T3 restart before every flight.
2. `COM_DISARM_PRFLT` 10 s bounds every ground step: takeoff must follow arming within 10 s in Part D.
3. Preflight warnings "Yaw estimate error" / "heading estimate not stable" appear only before EV reaches PX4.

## Debt status (evidence for the operator)

| Entry | Evidence so far | Suggests |
|---|---|---|
| VD-005 (platform against the real FC) | C1, C2, C3, C4: topics, QoS, offboard flag, heartbeat, arming path all as designed | closable on this evidence |
| OI-10 | truth table above | closable |
| VD-010 (offboard hold patch closed loop) | ground half shown (C4b, C5: hold on the ground, no takeoff, no setpoints outside Offboard); the in-air half needs D0 | after D0 |
| VD-004 (AS2 takeoff/go_to/land) | not yet | Part D |
| VD-001 (systemd) | not yet | Part E |

Only the operator closes debt entries and writes `gate_status.yaml`.
