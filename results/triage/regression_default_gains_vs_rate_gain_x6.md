# Regression summary: default_gains -> rate_gain_x6

Release A: the 6 nominal V&V runs (runs/vnv/nominal, build 00997de, PX4 defaults). Release B: 4 nominal runs of the same build with a deliberately injected regression, PX4 roll/pitch rate-loop P gain MC_ROLLRATE_P = MC_PITCHRATE_P = 0.9 (default 0.15), flown for this comparison (mpc and baseline_ff, seeds 1-2). Raw logs of release B were deleted after the scan; the scan records are in results/triage/scans/release_b.

6 runs in `default_gains`, 4 runs in `rate_gain_x6`. **5 new, 1 fixed, 0 persisting** clusters.

| Status | Ticket | Severity | Subsystem | Title | Runs in default_gains | Runs in rate_gain_x6 | Problem report |
|---|---|---|---|---|---|---|---|
| new | REG-001 | high | controller | Collective thrust at MPC_THR_MAX while airborne [controller] | 0/6 | 4/4 | - |
| new | REG-002 | high | controller | Mission tracking error above 0.5 m [controller] | 0/6 | 1/4 | - |
| new | REG-003 | high | controller | Mission tracking error above 0.5 m [controller] | 0/6 | 1/4 | - |
| new | REG-004 | medium | controller | Sustained roll/pitch rate oscillation [controller] | 0/6 | 4/4 | - |
| new | REG-005 | medium | controller | Analyzer: mission tracking RMSE / max above limit [controller] | 0/6 | 3/4 | - |
| fixed | REG-006 | medium | host timing | Height and vertical velocity estimate disagree [host timing] | 1/6 | 0/4 | PR-002 |
