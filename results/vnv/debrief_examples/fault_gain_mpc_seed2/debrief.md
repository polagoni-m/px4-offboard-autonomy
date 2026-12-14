# Test debrief: fault_gain_mpc_seed2

**Verdict: ANOMALIES FLAGGED** (tracking, oscillation)

| Scenario | Controller | Seed | Final state | Run length | Analysed phase |
|---|---|---|---|---|---|
| fault_gain | mpc | 2 | COMPLETE | 64.6 s | MISSION |

## What happened

```
t+  14.6 s  PREFLIGHT -> OFFBOARD_REQUEST: preflight checks passed
t+  15.6 s  OFFBOARD_REQUEST -> ARMING: PX4 in OFFBOARD
t+  15.6 s  ARMING -> TAKEOFF: armed
t+  22.6 s  TAKEOFF -> MISSION: takeoff altitude reached
t+  53.2 s  MISSION -> LANDING: mission complete
t+  61.5 s  LANDING -> COMPLETE: landed and disarmed
```

Non-default PX4 parameters in the ULog: `MPC_XY_VEL_P_ACC` = 6 (default 1.8)

## Checks

| Check | Verdict | Measured | Limit |
|---|---|---|---|
| tracking | **FLAG** | RMSE 0.195 m, max 0.527 m over MISSION | RMSE <= 0.25 m and max <= 0.5 m |
| lag | **OK** | measured velocity lags the command by 123 ms (peak correlation 0.94) | <= 0.3 s |
| oscillation | **FLAG** | high-passed error RMS 9.4 cm, peak 1.25 Hz holds 99 % of in-band power, zero-crossing rate 1.29 Hz | flag if hp RMS > 0.02 m and peak share > 0.5 |
| saturation | **OK** | 0.0 % of airborne time saturated (thrust at MPC_THR_MAX = 1.00: 0.0 %, motor >= 0.99: 0.0 %) | <= 0.05 |
| dropouts | **OK** | 0 gaps > 60 ms (longest 26 ms, 0.00 s missing) while streaming | <= 0 gaps |

![debrief plots](debrief.png)

## Suggested next steps

1. Tracking error above limit: look at the lag and oscillation rows for the mechanism, compare with the controller's nominal runs, and re-fly the same seed to tell a one-off from a regression.
2. Sustained oscillation at 1.25 Hz: compare PX4 velocity/rate gains with their defaults (listed below if changed) and look for added delay, which erodes phase margin. Reduce the gain or remove the delay and re-fly.

<sub>telemetry_analyzer, 2026-12-13T23:49:15; sources: status.csv, setpoints.csv, events.csv, px4.ulg</sub>
