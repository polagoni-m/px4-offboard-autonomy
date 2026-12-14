# Test debrief: position_loss_mpc_seed1

**Verdict: ANOMALIES FLAGGED** (tracking)

| Scenario | Controller | Seed | Final state | Run length | Analysed phase |
|---|---|---|---|---|---|
| position_loss | mpc | 1 | ABORTED | 43.4 s | MISSION |

## What happened

```
t+  14.5 s  PREFLIGHT -> OFFBOARD_REQUEST: preflight checks passed
t+  15.6 s  OFFBOARD_REQUEST -> ARMING: PX4 in OFFBOARD
t+  15.6 s  ARMING -> TAKEOFF: armed
t+  22.5 s  TAKEOFF -> MISSION: takeoff altitude reached
t+  31.0 s  MISSION -> FAILSAFE_LAND: position estimate lost
t+  40.0 s  FAILSAFE_LAND -> ABORTED: landed after failsafe: position estimate lost
```

## Checks

| Check | Verdict | Measured | Limit |
|---|---|---|---|
| tracking | **FLAG** | RMSE 0.110 m, max 0.587 m over MISSION | RMSE <= 0.25 m and max <= 0.5 m |
| lag | **OK** | measured velocity lags the command by 105 ms (peak correlation 1.00) | <= 0.3 s |
| oscillation | **OK** | high-passed error RMS 2.8 cm, peak 0.50 Hz holds 23 % of in-band power, zero-crossing rate 2.18 Hz | flag if hp RMS > 0.02 m and peak share > 0.5 |
| saturation | **OK** | 0.0 % of airborne time saturated (thrust at MPC_THR_MAX = 1.00: 0.0 %, motor >= 0.99: 0.0 %) | <= 0.05 |
| dropouts | **OK** | 0 gaps > 60 ms (longest 23 ms, 0.00 s missing) while streaming | <= 0 gaps |

![debrief plots](debrief.png)

## Suggested next steps

1. Tracking error above limit: look at the lag and oscillation rows for the mechanism, compare with the controller's nominal runs, and re-fly the same seed to tell a one-off from a regression.

<sub>telemetry_analyzer, 2026-12-13T23:49:05; sources: status.csv, setpoints.csv, events.csv, px4.ulg</sub>
