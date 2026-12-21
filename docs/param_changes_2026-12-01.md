# FC parameter changes, 2026-12-01 (Gate 4 Part 0 bench session)

Baseline before any change: `docs/px4_params_2026-12-01.params` (read over USB at ~17:55,
`param_check.py`: 0 differ).

| Parameter | Before | After | Why | To revert |
|---|---|---|---|---|
| ESC calibration | never done | done in QGC (Power > Calibrate), operator confirmed "Calibration complete" + ESC beeps | motors started unevenly / unexpectedly at low throttle | re-run the calibration; there is no parameter to restore |
| `PWM_MAIN_MIN1` | 1000 | 1150 | idle spin when armed (all motors start just above ~1100-1120 on the QGC Actuators slider, props off) | set 1000 |
| `PWM_MAIN_MIN2` | 1000 | 1150 | same | set 1000 |
| `PWM_MAIN_MIN3` | 1000 | 1150 | same | set 1000 |
| `PWM_MAIN_MIN4` | 1000 | 1150 | same | set 1000 |

Unchanged and relied on: `PWM_MAIN_DIS1-4` 1000 (motors stopped while disarmed), `PWM_MAIN_MAX1-4` 2000.

Verified by read-back over USB at ~19:10: MIN1-4 = 1150, DIS1 = 1000, MAX1 = 2000.

Revert all at once in the QGC MAVLink console:

    param set PWM_MAIN_MIN1 1000
    param set PWM_MAIN_MIN2 1000
    param set PWM_MAIN_MIN3 1000
    param set PWM_MAIN_MIN4 1000

Still to check after this change (props off): armed in Stabilized at zero throttle, all four motors
idle slowly and evenly; kill switch (RC6) stops them at once and disarms after 5 s.

Pending operator decisions, not applied: `COM_LOW_BAT_ACT` 0 -> 2 (land at critical; optionally
`BAT_LOW_THR` 0.15 -> 0.25 and `BAT_CRIT_THR` 0.07 -> 0.15 for test flights).
`MAV_0_CONFIG` stays 101: the operator wants TELEM1 kept; fix the cross-talk with the SiK NETID below.

## SiK radio NETID (saved for later, not applied)

Read 2026-12-01 ~19:35 with the ground radio on the Jetson
(`/dev/serial/by-id/usb-FTDI_FT231X_USB_UART_DU0E6F4P-if00-port0`, 57600):
both radios RFD SiK 2.0 on HM-TRP, 433 MHz, all factory defaults (S3 NETID=25, S1=57, S2=64, S4=20,
S5 ECC=0, S6 MAVLINK=1, S14 RTSCTS=0). Linked, RSSI 215/213. Only this PX4 (sys 1) heard; the
ArduPilot was silent at the time.

Plan: NETID 25 -> 77, drone radio first (after the ground radio changes it can no longer reach it):

    +++            (1 s silence before and after, expect OK)
    RTS3=77
    RT&W
    RTZ
    ATS3=77
    AT&W
    ATZ

Check: `ATI7` shows packets again; only PX4 sys 1 heartbeats; no "PreArm:" text for 2 min
(runbook 1.3). Revert: the same with 25. Optional with it: `MAV_0_FORWARD` 1 -> 0.

### Attempted ~20:05, NOT finished - radios currently NOT linked

Done with a second ground radio, `usb-FTDI_FT231X_USB_UART_D30IKV3M` (the radio read above was
`DU0E6F4P`; that one is still NETID 25). Before the change, D30IKV3M's remote relayed this PX4's
heartbeats (sys 1, PX4), so the remote was this drone's TELEM1 radio.

- Drone (TELEM1) radio: `RTS3=77` + `RT&W` accepted, `RTI5` read back NETID=77, then `RTZ`.
  Silent since on both 77 and 25: probably on 77 but did not come back up after the remote reboot.
- Ground radio D30IKV3M: NETID 77, saved, verified with `ATS3?`.

To recover: power-cycle the drone radio (TELEM1 unplug 5 s, or FC power cycle), check its LED
(solid green = linked), then look for the link with the ground radio on 77; if absent, try 25.
If still nothing, connect the drone radio straight to the Jetson (USB or FTDI) and read `ATI5`.
The other ground radio DU0E6F4P needs NETID 77 too before it can talk to this drone.

## 2026-12-21

Dump `docs/px4_params_2026-12-21.params` (over USB, before the change below): `param_check.py` 0 of 36 differ.
Changed since 2026-12-01 by someone other than this log: `PWM_MAIN_MIN1-4` 1150 -> **1130** (idle tuned down),
accelerometer re-calibrated (`CAL_ACC0_*OFF`), `PUBLISH_FLOW 1` appeared. `SENS_BOARD_X/Y_OFF` still 0 (Level
Horizon not yet done).

| Parameter | Before | After | Why | To revert |
|---|---|---|---|---|
| `COM_LOW_BAT_ACT` | 0 (warn only) | **2** (Land mode at critical) | operator: land at critically low battery instead of warning only | `param set COM_LOW_BAT_ACT 0` |
| Level Horizon (QGC) | `SENS_BOARD_X/Y_OFF` 0 / 0 | **0.451 / -0.732** | operator calibrated on a spirit-levelled surface; attitude at rest now roll -0.05, pitch 0.00 deg (was +1.1 / -1.4) | re-run Level Horizon, or set both to 0 |
| `COM_OBL_RC_ACT` | 0 (Position) | **1** (Altitude) | operator: on Offboard loss the Jetson (and EV) is likely gone, so fall back to Altitude, not a possibly drifting Position hold | `param set COM_OBL_RC_ACT 0` |
| `COM_RC_OVERRIDE` | 1 (sticks override auto modes) | **3** (also override Offboard) | operator: stick movement takes control back from the Jetson in Offboard too | `param set COM_RC_OVERRIDE 1` |
| `BAT_AVRG_CURRENT` | 15 A | **23 A** | measured hover current 2026-12-18 (6S 6800 mAh); only affects PX4's flight-time-remaining estimate | `param set BAT_AVRG_CURRENT 15` |

Thresholds unchanged: low 15 % (warning), critical 7 % (lands), emergency 5 %. Verified by read-back while disarmed.
