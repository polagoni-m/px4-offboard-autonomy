# Test debrief: fault_thrust_mpc_seed1

**Verdict: ANOMALIES FLAGGED** (saturation, dropouts)

| Scenario | Controller | Seed | Final state | Run length | Analysed phase |
|---|---|---|---|---|---|
| fault_thrust | mpc | 1 | COMPLETE | 64.4 s | MISSION |

## What happened

```
t+  14.6 s  PREFLIGHT -> OFFBOARD_REQUEST: preflight checks passed
t+  15.6 s  OFFBOARD_REQUEST -> ARMING: PX4 in OFFBOARD
t+  15.7 s  ARMING -> TAKEOFF: armed
t+  22.8 s  TAKEOFF -> MISSION: takeoff altitude reached
t+  53.3 s  MISSION -> LANDING: mission complete
t+  61.3 s  LANDING -> COMPLETE: landed and disarmed
```

Non-default PX4 parameters in the ULog: `MPC_THR_MAX` = 0.75 (default 1)

## Checks

| Check | Verdict | Measured | Limit |
|---|---|---|---|
| tracking | **OK** | RMSE 0.086 m, max 0.496 m over MISSION | RMSE <= 0.25 m and max <= 0.5 m |
| lag | **OK** | measured velocity lags the command by 88 ms (peak correlation 1.00) | <= 0.3 s |
| oscillation | **OK** | high-passed error RMS 0.5 cm, peak 0.50 Hz holds 78 % of in-band power, zero-crossing rate 12.61 Hz | flag if hp RMS > 0.02 m and peak share > 0.5 |
| saturation | **FLAG** | 7.0 % of airborne time saturated (thrust at MPC_THR_MAX = 0.75: 7.0 %, motor >= 0.99: 0.0 %) | <= 0.05 |
| dropouts | **FLAG** | 1 gaps > 60 ms (longest 154 ms, 0.13 s missing) while streaming | <= 0 gaps |

![debrief plots](debrief.png)

## Suggested next steps

1. Thrust or motors at their limit for 7 % of the flight: check MPC_THR_MAX / MPC_THR_HOVER and vehicle mass, or lower the trajectory acceleration limits to restore control margin.
2. 1 setpoint gaps while streaming: check host load and timer overruns (loop_period_ms), and the DDS transport. Gaps longer than COM_OF_LOSS_T trigger PX4's offboard-loss failsafe.

<sub>telemetry_analyzer, 2026-12-13T23:49:20; sources: status.csv, setpoints.csv, events.csv, px4.ulg</sub>
