# Test debrief: nominal_mpc_seed2

**Verdict: NO ANOMALY FLAGGED**

| Scenario | Controller | Seed | Final state | Run length | Analysed phase |
|---|---|---|---|---|---|
| nominal | mpc | 2 | COMPLETE | 64.2 s | MISSION |

## What happened

```
t+  14.4 s  PREFLIGHT -> OFFBOARD_REQUEST: preflight checks passed
t+  15.5 s  OFFBOARD_REQUEST -> ARMING: PX4 in OFFBOARD
t+  15.5 s  ARMING -> TAKEOFF: armed
t+  22.3 s  TAKEOFF -> MISSION: takeoff altitude reached
t+  52.9 s  MISSION -> LANDING: mission complete
t+  60.9 s  LANDING -> COMPLETE: landed and disarmed
```

## Checks

| Check | Verdict | Measured | Limit |
|---|---|---|---|
| tracking | **OK** | RMSE 0.055 m, max 0.245 m over MISSION | RMSE <= 0.25 m and max <= 0.5 m |
| lag | **OK** | measured velocity lags the command by 74 ms (peak correlation 1.00) | <= 0.3 s |
| oscillation | **OK** | high-passed error RMS 0.5 cm, peak 0.50 Hz holds 70 % of in-band power, zero-crossing rate 10.70 Hz | flag if hp RMS > 0.02 m and peak share > 0.5 |
| saturation | **OK** | 0.0 % of airborne time saturated (thrust at MPC_THR_MAX = 1.00: 0.0 %, motor >= 0.99: 0.0 %) | <= 0.05 |
| dropouts | **OK** | 0 gaps > 60 ms (longest 22 ms, 0.00 s missing) while streaming | <= 0 gaps |

![debrief plots](debrief.png)

## Suggested next steps

1. No check flagged. Archive the run as a nominal reference; nothing to follow up from this flight.

<sub>telemetry_analyzer, 2026-12-13T23:49:07; sources: status.csv, setpoints.csv, events.csv, px4.ulg</sub>
