# Gate 4 verification: tethered hover, flown 2026-12-21

| | |
|---|---|
| Gate | `gate4_tethered_hover` |
| Criterion (master plan) | Position hold within ±10 cm for 2 continuous minutes in POSITION mode, zero EKF resets, no LIO degradation |
| Result | Best continuous hands-off hold **92 s within ±4.3 cm** (x 4.3, y 2.5, z 4.3 cm); zero EKF resets and zero guard rejections in flight; EV test ratios ≤ 0.09. Short of the 120 s duration; see "Operator decision" |
| Gate token | Not written by the agent. `docs/gate_status.yaml` is the operator's |
| Pilot | Operator, FlySky transmitter. The agent watched read-only over XRCE and sent nothing to the vehicle |
| Evidence | Bags `~/flight_logs/gate4_2026-12-21_{1,2,3}`, PX4 log `~/flight_logs/2026-12-21_ulg/log_1_2026-12-21-18-39-26.ulg` (local, not in the repo); `scripts/gate4_hold_check.py`, `scripts/analyse_flight_ulg.py` |

Previous records: bench session `docs/gate4_progress_2026-12-01.md`, first flights `docs/gate4_flights_2026-12-18.md`.

## Operator decision

The operator judged the 92 s hold sufficient for Gate 4 in place of 120 s ("93 sec is enough instead of
120sec. position mode was very successful", 2026-12-21). The master plan is edit-locked, so the written
criterion stays 120 s; this record states the deviation and the evidence. The runbook also asked for two
passing runs; this session has one long hold (run 3) and one short one (run 2, below).

## Setup that differed from the runbook

| Item | Runbook | Flown | Why |
|---|---|---|---|
| Containment | tether, 3 × 3 × 2.5 m | **free flight** in a clear area | operator decision 2026-12-21 |
| Takeoff | Altitude | Altitude, after several auto-disarms (below) | — |
| Bench DDS env (step 0.2) | `ROS_LOCALHOST_ONLY=1` + `cyclonedds_bench.xml` | default env (`docs/gate4_terminals.txt`) | the bench env cannot see the XRCE agent |

FC changes before the flight (logged with reverts in `docs/param_changes_2026-12-01.md`, dump
`docs/px4_params_2026-12-21_final.params`, `param_check.py` 0 of 36 differ): Level Horizon calibrated
(`SENS_BOARD_X/Y_OFF` 0.451 / −0.732; attitude at rest −0.05° / 0.00°, was +1.1° / −1.4°),
`COM_LOW_BAT_ACT 2`, `COM_OBL_RC_ACT 1`, `COM_RC_OVERRIDE 3`, `BAT_AVRG_CURRENT 23`. Battery 6S 6800 mAh,
93 % at start.

Ground load test the same afternoon (props on, disarmed): full stack + D435 colour 640×480@30 + browser
stream for 3 min. LIO and EV 10.00 Hz, camera 29.98 Hz, guard FORWARDING 0 rejected, 0 EKF resets.

## Runs

| Bag | Time | Airborne | Position mode, airborne | Max height | Resets (xy/z/heading) | Guard |
|---|---|---|---|---|---|---|
| `_1` | ~17:38, 118 s | — | — | — | — | recorded before the flight stack was up; no vehicle_status; not scored |
| `_2` | 18:05:35–18:09:35 | ~2 min | 18 s at 0.20–0.26 m, 10 s at 0.62–0.71 m | 1.29 m | 9/4/2 → 9/4/2 | FORWARDING, 0 rejected |
| `_3` | 18:13:12–18:18:57 | ~4 min | **18:14:57–18:18:49 (232 s)** | 1.93 m | 9/4/2 → 9/4/2 | FORWARDING, 0 rejected |

xy and z position valid throughout every armed period.

### Run 3, the Gate 4 hold

| Phase | Time | What happened |
|---|---|---|
| Entry | 18:14:57 | switched Altitude → Position at ~1.6 m with the throttle (left) stick not fully centred: climbed ~1 cm/s to ~1.83 m until the pilot re-centred it |
| **Hands-off hold** | **18:15:03–18:16:35 (92 s)** | speed ~0.02 m/s; **max deviation x 4.3 cm, y 2.5 cm, z 4.3 cm** around a mean height of 1.88 m; LIO cross-check within 4.5 cm |
| Manual flight | 18:16:37–18:18:40 | flown around in Position by the pilot: 30 m path, up to 8 m from the entry point, at the 1.0 m/s Position speed cap (`MPC_XY_VEL_MAX`) |
| Landing | 18:18:49 | disarmed in Position |

The full 93 s from the mode switch (18:14:57) is within ±9.5 cm horizontally but 25.7 cm vertically, because
the first ~6 s were the climb from the off-centre throttle stick (pilot input, not a control fault); the 92 s window
starting after it is the hold.

`scripts/gate4_hold_check.py ~/flight_logs/gate4_2026-12-21_3 92` → PASS (x 0.043, y 0.025, z 0.043 m);
with the default 120 s → FAIL (no 120 s hands-off window).

### Run 2

Position held for 10 s at 0.62–0.71 m within ±6 cm (8 s window: x 6.2, y 5.1, z 4.0 cm). The earlier 18 s
stretch was at 0.20–0.26 m, below the scorer's 0.3 m airborne floor. Pilot report: "position mode however is
perfectly holding in place."

## Battery and power

From `battery_status` (power module, 5 Hz) while airborne; C-rate against the 6S 6800 mAh pack (rated 100C).

| | 2026-12-21 (2 flights, 384 s airborne) | 2026-12-18 (4 flights, 438 s airborne) |
|---|---|---|
| Mean current / power | 23.4 A / 516 W → 3.4C | 21.1 A / 476 W → 3.1C |
| Highest 1 s average | 25.7 A / 560 W → 3.8C | 26.0 A / 600 W → 3.8C |
| Peak sample | 28.2 A / 618 W → 4.2C | 33.9 A / 734 W → 5.0C |
| Lowest voltage in flight | 21.01 V (3.50 V/cell) | 21.15 V (3.53 V/cell) |
| Energy used in the air | 55 Wh | 58 Wh |

Peak draw so far is 5C, about 5 % of the nominal rating; sub-second spikes are not resolved at 5 Hz. Full
throttle is estimated (not measured) at roughly 70 A ≈ 10C. A 6S pack of 25-30C or more covers this airframe;
capacity and weight, not C-rate, set flight time: ~520 W hover from ~151 Wh gives ~14 min to a 20 % reserve.

## Findings

1. **Position hold works.** With LIO as the only horizontal source, the vehicle held within ±4.3 cm for 92 s
   at ~1.9 m. EV was accepted throughout; no estimator resets in either run.
2. **Altitude mode still drifts left-back** (pilot report), although Level Horizon is calibrated. The log explains
   it: to hold still in Position (sticks centred, mean stick input 0.00), the vehicle needs a mean attitude of
   **roll +1.2°, pitch −0.8°** (right and nose-down), i.e. its thrust pushes left-back when the body is "level".
   Altitude mode holds the body level, so it drifts that way at ~0.2 m/s². Motor outputs point the same way:
   rear motors (2, 4) ~11 % harder than the front (CG aft of centre), and the CCW pair (1, 2) harder than the CW
   pair (3, 4) (a slightly twisted motor mount). Not a Gate 4 issue (Position cancels it). Options: move the
   battery forward / check motor mounts for twist, or fold the hover attitude into `SENS_BOARD_X/Y_OFF`.
3. **Altitude takeoff: the stick was not raised within the 10 s window.** The log's throttle (−1 bottom … +1 top)
   on the four Altitude arms that auto-disarmed peaked at −1.00, 0.00, −1.00 and +0.22: the stick stayed at the
   bottom or at most around centre, and PX4 stayed in READY_FOR_TAKEOFF. The two takeoffs saw +0.71 and +0.75. The
   channel works across its range, so this is technique and timing, not calibration: raise the stick firmly
   above ~75 % within 10 s of arming. Same as 2026-12-18.
4. **Throttle stick has no spring.** "Hands off" in Position kept a small offset above centre, so the vehicle
   climbed ~1 cm/s after the switch until the pilot trimmed it.
5. **EV guard radius tripped on the ground.** At 18:20:54, after landing, the vehicle was carried ~24 m from the
   point where T1 started; the guard latched BLOCKED on G4 (`position 20.1 m from the origin exceeds
   max_radius_m 20.0 m`) and PX4 lost xy validity, with one dead-reckoning xy reset. Behaviour as designed, but
   the 20 m radius is smaller than this venue: size `ev_max_radius_m` (and a real geofence) to the venue before
   longer flights or mapping.
6. **Guard "warned" counts** (steps > 0.10 m at 10 Hz) came in bursts at takeoff and when the drone was carried;
   LIO sampled live at those moments moved < 2 cm per step while hovering. No rejections in flight.

## PX4 log

`scripts/analyse_flight_ulg.py log_1_2026-12-21-18-39-26.ulg 18:04:06`. The log clock runs 2 min 02 s ahead of the
watch and bags; times below are watch times.

| | Run 2 (18:07:08–18:09:17, 129 s airborne) | Run 3 (18:14:32–18:18:47, 255 s airborne) |
|---|---|---|
| EKF resets (xy / z / heading) | 0 / 0 / 0 | 0 / 0 / 0 |
| EV innovation test ratio, max (> 1 = rejected) | 0.05 | 0.09 |
| EV fused / longest EV gap | 100 % / 0.22 s | 99 % / 0.28 s |
| Rangefinder used for height | 51 % | 89 % |
| Vibration (accel metric) median / max, clipping | 4.4 / 9.3 m/s², none | 4.6 / 7.7 m/s², none |
| Mean attitude, mean sticks | roll +1.1°, pitch −0.7°; sticks ~0 | roll +1.2°, pitch −0.8°; sticks 0.00 |
| Motor command median (1, 2, 3, 4) | 0.46, 0.52, 0.41, 0.45 | 0.48, 0.55, 0.45, 0.49 |
| Touchdown peak | 1.1 g | 1.1 g |

Vibration is the same as on 2026-12-18 and the estimator is unaffected; the Flight Review check remains on the
to-do list.

## Open items

- Operator: Gate 4 token in `gate_status.yaml`; whether a second ≥ 92 s run is wanted.
- Altitude takeoff technique: stick above ~75 % within 10 s of arming (finding 3).
- `ev_max_radius_m` and geofence sized to the venue (finding 5).
- Altitude-mode drift: CG / motor mounts or hover-attitude trim (finding 2); Flight Review vibration check (carried over).
- Maps in flight: `scripts/flight_bag.sh NAME --map` now records `/cloud_registered`; no map was recorded today.
