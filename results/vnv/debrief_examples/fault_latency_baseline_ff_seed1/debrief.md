# Test debrief: fault_latency_baseline_ff_seed1

**Verdict: ANOMALIES FLAGGED** (tracking, lag)

| Scenario | Controller | Seed | Final state | Run length | Analysed phase |
|---|---|---|---|---|---|
| fault_latency | baseline_ff | 1 | COMPLETE | 64.4 s | MISSION |

## What happened

```
t+  14.5 s  PREFLIGHT -> OFFBOARD_REQUEST: preflight checks passed
t+  15.5 s  OFFBOARD_REQUEST -> ARMING: PX4 in OFFBOARD
t+  15.5 s  ARMING -> TAKEOFF: armed
t+  22.4 s  TAKEOFF -> MISSION: takeoff altitude reached
t+  53.0 s  MISSION -> LANDING: mission complete
t+  61.0 s  LANDING -> COMPLETE: landed and disarmed
```

## Checks

| Check | Verdict | Measured | Limit |
|---|---|---|---|
| tracking | **FLAG** | RMSE 0.583 m, max 0.936 m over MISSION | RMSE <= 0.25 m and max <= 0.5 m |
| lag | **FLAG** | measured velocity lags the command by 475 ms (peak correlation 1.00) | <= 0.3 s |
| oscillation | **OK** | high-passed error RMS 0.8 cm, peak 0.50 Hz holds 53 % of in-band power, zero-crossing rate 5.65 Hz | flag if hp RMS > 0.02 m and peak share > 0.5 |
| saturation | **OK** | 0.0 % of airborne time saturated (thrust at MPC_THR_MAX = 1.00: 0.0 %, motor >= 0.99: 0.0 %) | <= 0.05 |
| dropouts | **OK** | 0 gaps > 60 ms (longest 26 ms, 0.00 s missing) while streaming | <= 0 gaps |

![debrief plots](debrief.png)

## Suggested next steps

1. Tracking error above limit: look at the lag and oscillation rows for the mechanism, compare with the controller's nominal runs, and re-fly the same seed to tell a one-off from a regression.
2. Response lags the command: check the command round trip and loop period in status.csv for added transport or executor delay; for the MPC, compare the model time constant with the identified lag (fit_velocity_lag).

<sub>telemetry_analyzer, 2026-12-13T23:49:15; sources: status.csv, setpoints.csv, events.csv, px4.ulg</sub>
