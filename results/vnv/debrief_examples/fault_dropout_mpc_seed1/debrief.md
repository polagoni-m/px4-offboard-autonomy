# Test debrief: fault_dropout_mpc_seed1

**Verdict: ANOMALIES FLAGGED** (dropouts)

| Scenario | Controller | Seed | Final state | Run length | Analysed phase |
|---|---|---|---|---|---|
| fault_dropout | mpc | 1 | COMPLETE | 64.3 s | MISSION |

## What happened

```
t+  14.2 s  PREFLIGHT -> OFFBOARD_REQUEST: preflight checks passed
t+  15.2 s  OFFBOARD_REQUEST -> ARMING: PX4 in OFFBOARD
t+  15.2 s  ARMING -> TAKEOFF: armed
t+  22.1 s  TAKEOFF -> MISSION: takeoff altitude reached
t+  52.7 s  MISSION -> LANDING: mission complete
t+  60.8 s  LANDING -> COMPLETE: landed and disarmed
```

## Checks

| Check | Verdict | Measured | Limit |
|---|---|---|---|
| tracking | **OK** | RMSE 0.061 m, max 0.237 m over MISSION | RMSE <= 0.25 m and max <= 0.5 m |
| lag | **OK** | measured velocity lags the command by 75 ms (peak correlation 1.00) | <= 0.3 s |
| oscillation | **OK** | high-passed error RMS 0.6 cm, peak 0.50 Hz holds 71 % of in-band power, zero-crossing rate 11.05 Hz | flag if hp RMS > 0.02 m and peak share > 0.5 |
| saturation | **OK** | 0.0 % of airborne time saturated (thrust at MPC_THR_MAX = 1.00: 0.0 %, motor >= 0.99: 0.0 %) | <= 0.05 |
| dropouts | **FLAG** | 7 gaps > 60 ms (longest 420 ms, 2.78 s missing) while streaming | <= 0 gaps |

![debrief plots](debrief.png)

## Suggested next steps

1. 7 setpoint gaps while streaming: check host load and timer overruns (loop_period_ms), and the DDS transport. Gaps longer than COM_OF_LOSS_T trigger PX4's offboard-loss failsafe.

<sub>telemetry_analyzer, 2026-12-13T23:49:11; sources: status.csv, setpoints.csv, events.csv, px4.ulg</sub>
