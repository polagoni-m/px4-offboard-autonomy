# Regression summary: baseline_ff -> mpc

Controller comparison on the evaluation set (same build, same faults and nominal seeds): release A = the 13 baseline_ff runs, release B = the 13 mpc runs. "fixed" = only seen with baseline_ff, "new" = only seen with mpc.

13 runs in `baseline_ff`, 13 runs in `mpc`. **8 new, 9 fixed, 6 persisting** clusters.

| Status | Ticket | Severity | Subsystem | Title | Runs in baseline_ff | Runs in mpc | Problem report |
|---|---|---|---|---|---|---|---|
| new | REG-003 | high | controller | Roll/pitch rate spike [controller] | 0/13 | 2/13 | - |
| new | REG-011 | medium | controller | Analyzer: oscillating tracking error [controller] | 0/13 | 2/13 | - |
| new | REG-012 | medium | offboard link | Analyzer: oscillating tracking error [offboard link] | 0/13 | 2/13 | - |
| new | REG-015 | medium | controller | Sustained roll/pitch rate oscillation [controller] | 0/13 | 2/13 | - |
| new | REG-019 | medium | estimator | Height and vertical velocity estimate disagree [estimator] | 0/13 | 1/13 | - |
| new | REG-020 | medium | host timing | Height and vertical velocity estimate disagree [host timing] | 0/13 | 1/13 | PR-002 |
| new | REG-021 | medium | host timing | Recorder stall: setpoints arrive late in a burst [host timing] | 0/13 | 1/13 | PR-003 |
| new | REG-022 | medium | controller | Mission tracking error above 0.5 m [controller] | 0/13 | 1/13 | - |
| persisting | REG-001 | high | offboard link | Commands reach PX4 late (command-path delay) [offboard link] | 2/13 | 2/13 | - |
| persisting | REG-002 | high | controller | Collective thrust at MPC_THR_MAX while airborne [controller] | 2/13 | 2/13 | - |
| persisting | REG-006 | medium | offboard link | Offboard setpoint stream stops [offboard link] | 2/13 | 2/13 | - |
| persisting | REG-007 | medium | controller | Collective thrust at MPC_THR_MAX while airborne [controller] | 2/13 | 2/13 | - |
| persisting | REG-013 | medium | controller | Analyzer: mission tracking RMSE / max above limit [controller] | 1/13 | 1/13 | - |
| persisting | REG-016 | medium | host timing | Recorder stall: setpoints arrive late in a burst [host timing] | 1/13 | 1/13 | PR-003 |
| fixed | REG-004 | high | offboard link | Mission tracking error above 0.5 m [offboard link] | 2/13 | 0/13 | - |
| fixed | REG-005 | high | offboard link | Mission tracking error above 0.5 m [offboard link] | 1/13 | 0/13 | - |
| fixed | REG-008 | medium | offboard link | Analyzer: mission tracking RMSE / max above limit [offboard link] | 3/13 | 0/13 | - |
| fixed | REG-009 | medium | host timing | Height and vertical velocity estimate disagree [host timing] | 3/13 | 0/13 | - |
| fixed | REG-010 | medium | offboard link | Analyzer: velocity response lags the command [offboard link] | 2/13 | 0/13 | - |
| fixed | REG-014 | medium | PX4 failsafe | PX4 failsafe flag raised while airborne [PX4 failsafe] | 2/13 | 0/13 | - |
| fixed | REG-017 | medium | estimator | Height and vertical velocity estimate disagree [estimator] | 1/13 | 0/13 | - |
| fixed | REG-018 | medium | estimator | Height and vertical velocity estimate disagree [estimator] | 1/13 | 0/13 | - |
| fixed | REG-023 | medium | controller | Mission tracking error above 0.5 m [controller] | 1/13 | 0/13 | - |
