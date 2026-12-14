# Triage report

40 runs scanned; 79 anomaly instances (run x event type x subsystem, severity >= medium) in 31 clusters, one ticket each. PX4 SITL + Gazebo runs only. Times are PX4 time (ULog clock, s since boot) and seconds after the node entered TAKEOFF. Runs with missing detector inputs (a detector could not run, so no ticket does not mean clean): 0.

| Ticket | Severity | Suspected subsystem | Title | Runs | Events | Problem report |
|---|---|---|---|---|---|---|
| TRI-001 | high | offboard link | Commands reach PX4 late (command-path delay) [offboard link] | 4 | 4 | - |
| TRI-002 | high | controller | Collective thrust at MPC_THR_MAX while airborne [controller] | 4 | 8 | - |
| TRI-003 | high | PX4 failsafe | Node enters a failsafe state [PX4 failsafe] | 2 | 2 | - |
| TRI-004 | high | controller | Node enters a failsafe state [controller] | 2 | 2 | - |
| TRI-005 | high | estimator | Node enters a failsafe state [estimator] | 2 | 2 | - |
| TRI-006 | high | PX4 failsafe | PX4 leaves OFFBOARD while airborne before the node asks to land [PX4 failsafe] | 2 | 2 | - |
| TRI-007 | high | controller | Roll/pitch rate spike [controller] | 2 | 2 | - |
| TRI-008 | high | offboard link | Offboard setpoint stream stops [offboard link] | 2 | 2 | - |
| TRI-009 | high | offboard link | Mission tracking error above 0.5 m [offboard link] | 2 | 8 | - |
| TRI-010 | high | offboard link | Mission tracking error above 0.5 m [offboard link] | 1 | 2 | - |
| TRI-011 | medium | controller | Analyzer: mission tracking RMSE / max above limit [controller] | 10 | 10 | - |
| TRI-012 | medium | controller | Analyzer: velocity response lags the command [controller] | 6 | 6 | - |
| TRI-013 | medium | offboard link | Offboard setpoint stream stops [offboard link] | 4 | 28 | - |
| TRI-014 | medium | controller | Collective thrust at MPC_THR_MAX while airborne [controller] | 4 | 4 | - |
| TRI-015 | medium | controller | Analyzer: oscillating tracking error [controller] | 3 | 3 | - |
| TRI-016 | medium | offboard link | Analyzer: mission tracking RMSE / max above limit [offboard link] | 3 | 3 | - |
| TRI-017 | medium | host timing | Height and vertical velocity estimate disagree [host timing] | 3 | 3 | - |
| TRI-018 | medium | controller | Mission tracking error above 0.5 m [controller] | 3 | 4 | - |
| TRI-019 | medium | offboard link | Analyzer: velocity response lags the command [offboard link] | 2 | 2 | - |
| TRI-020 | medium | offboard link | Analyzer: oscillating tracking error [offboard link] | 2 | 2 | - |
| TRI-021 | medium | PX4 failsafe | PX4 failsafe flag raised while airborne [PX4 failsafe] | 2 | 2 | - |
| TRI-022 | medium | offboard link | PX4 failsafe flag raised while airborne [offboard link] | 2 | 2 | - |
| TRI-023 | medium | controller | Sustained roll/pitch rate oscillation [controller] | 2 | 2 | - |
| TRI-024 | medium | host timing | Recorder stall: setpoints arrive late in a burst [host timing] | 2 | 2 | PR-003 |
| TRI-025 | medium | controller | Collective thrust at MPC_THR_MAX while airborne [controller] | 2 | 2 | - |
| TRI-026 | medium | estimator | Height and vertical velocity estimate disagree [estimator] | 1 | 1 | - |
| TRI-027 | medium | estimator | Height and vertical velocity estimate disagree [estimator] | 1 | 1 | - |
| TRI-028 | medium | estimator | Height and vertical velocity estimate disagree [estimator] | 1 | 2 | - |
| TRI-029 | medium | host timing | Height and vertical velocity estimate disagree [host timing] | 1 | 1 | PR-002 |
| TRI-030 | medium | host timing | Recorder stall: setpoints arrive late in a burst [host timing] | 1 | 1 | PR-003 |
| TRI-031 | medium | controller | Mission tracking error above 0.5 m [controller] | 1 | 1 | - |

## TRI-001: Commands reach PX4 late (command-path delay) [offboard link]

- **Severity:** high; **suspected subsystem:** offboard link
- **Count:** 4 events in 4 runs; value range 0.300-0.310 s
- **First bad:** `fault_latency_baseline_ff_seed1` at PX4 t = 13.67 s (0.00 s after TAKEOFF): PX4 receives the velocity command 310 ms after the node computed it (RMS mismatch 0.003 at that shift vs 0.171 m/s unshifted, 181 ULog samples)
- **Repro artifact:** `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1`, scenario fault_latency, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_latency --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-TRK-003 (FAIL)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1 | - | 1 | 13.67 | 0.00 |
| runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed2 | - | 1 | 13.66 | 0.00 |
| runs/analyzer_eval/fault_latency/fault_latency_mpc_seed1 | - | 1 | 14.10 | 0.00 |
| runs/analyzer_eval/fault_latency/fault_latency_mpc_seed2 | - | 1 | 13.70 | 0.00 |

## TRI-002: Collective thrust at MPC_THR_MAX while airborne [controller]

- **Severity:** high; **suspected subsystem:** controller
- **Count:** 8 events in 4 runs; value range 0.051-0.070 duty
- **First bad:** `fault_thrust_baseline_ff_seed1` at PX4 t = 16.74 s (3.01 s after TAKEOFF): thrust at MPC_THR_MAX=0.75 (or a motor >= 0.99) for 1.94 s; run duty 5.1 % of airborne time
- **Repro artifact:** `runs/analyzer_eval/fault_thrust/fault_thrust_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_thrust/fault_thrust_baseline_ff_seed1`, scenario fault_thrust, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_thrust --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-ALT-002 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_thrust/fault_thrust_baseline_ff_seed1 | - | 2 | 16.74 | 3.01 |
| runs/analyzer_eval/fault_thrust/fault_thrust_baseline_ff_seed2 | - | 2 | 16.80 | 3.03 |
| runs/analyzer_eval/fault_thrust/fault_thrust_mpc_seed1 | - | 2 | 17.57 | 3.72 |
| runs/analyzer_eval/fault_thrust/fault_thrust_mpc_seed2 | - | 2 | 17.66 | 3.78 |

## TRI-003: Node enters a failsafe state [PX4 failsafe]

- **Severity:** high; **suspected subsystem:** PX4 failsafe
- **Count:** 2 events in 2 runs; value range 1.000-1.000 event
- **First bad:** `link_loss_mpc_seed1` at PX4 t = 29.60 s (15.98 s after TAKEOFF): node event: MISSION -> PX4_FAILSAFE: PX4 left OFFBOARD (failsafe or override)
- **Repro artifact:** `runs/docker_check/runs/failsafe/link_loss_mpc_seed1/px4.ulg` (run folder `runs/docker_check/runs/failsafe/link_loss_mpc_seed1`, scenario link_loss, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario link_loss --controllers mpc --seeds 1`
- **Requirements:** FC-FS-002 (PASS), FC-FS-003 (PASS), FC-FS-004 (PASS), FC-MODE-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/docker_check/runs/failsafe/link_loss_mpc_seed1 | - | 1 | 29.60 | 15.98 |
| runs/vnv/failsafe/link_loss_mpc_seed1 | - | 1 | 29.74 | 16.08 |

## TRI-004: Node enters a failsafe state [controller]

- **Severity:** high; **suspected subsystem:** controller
- **Count:** 2 events in 2 runs; value range 1.000-1.000 event
- **First bad:** `geofence_mpc_seed1` at PX4 t = 26.43 s (12.56 s after TAKEOFF): node event: MISSION -> FAILSAFE_LAND: geofence breach
- **Repro artifact:** `runs/docker_check/runs/failsafe/geofence_mpc_seed1/px4.ulg` (run folder `runs/docker_check/runs/failsafe/geofence_mpc_seed1`, scenario geofence, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario geofence --controllers mpc --seeds 1`
- **Requirements:** FC-FS-002 (PASS), FC-FS-003 (PASS), FC-FS-004 (PASS), FC-MODE-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/docker_check/runs/failsafe/geofence_mpc_seed1 | - | 1 | 26.43 | 12.56 |
| runs/vnv/failsafe/geofence_mpc_seed1 | - | 1 | 26.34 | 12.58 |

## TRI-005: Node enters a failsafe state [estimator]

- **Severity:** high; **suspected subsystem:** estimator
- **Count:** 2 events in 2 runs; value range 1.000-1.000 event
- **First bad:** `position_loss_mpc_seed1` at PX4 t = 28.73 s (14.90 s after TAKEOFF): node event: MISSION -> FAILSAFE_LAND: position estimate lost
- **Repro artifact:** `runs/vnv/failsafe/position_loss_mpc_seed1/px4.ulg` (run folder `runs/vnv/failsafe/position_loss_mpc_seed1`, scenario position_loss, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario position_loss --controllers mpc --seeds 1`
- **Requirements:** FC-FS-002 (PASS), FC-FS-003 (PASS), FC-FS-004 (PASS), FC-MODE-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/docker_check/runs/failsafe/position_loss_mpc_seed1 | - | 1 | 29.01 | 15.15 |
| runs/vnv/failsafe/position_loss_mpc_seed1 | - | 1 | 28.73 | 14.90 |

## TRI-006: PX4 leaves OFFBOARD while airborne before the node asks to land [PX4 failsafe]

- **Severity:** high; **suspected subsystem:** PX4 failsafe
- **Count:** 2 events in 2 runs; value range 18.000-18.000 nav_state
- **First bad:** `link_loss_mpc_seed1` at PX4 t = 29.60 s (15.97 s after TAKEOFF): PX4 left OFFBOARD (14 -> 18) while armed, before the node requested a landing; vehicle_status.failsafe=1; log: [failsafe] Failsafe activated
- **Repro artifact:** `runs/docker_check/runs/failsafe/link_loss_mpc_seed1/px4.ulg` (run folder `runs/docker_check/runs/failsafe/link_loss_mpc_seed1`, scenario link_loss, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario link_loss --controllers mpc --seeds 1`
- **Requirements:** FC-FS-001 (PASS), FC-FS-004 (PASS), FC-FS-005 (PASS), FC-MODE-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/docker_check/runs/failsafe/link_loss_mpc_seed1 | - | 1 | 29.60 | 15.97 |
| runs/vnv/failsafe/link_loss_mpc_seed1 | - | 1 | 29.74 | 16.08 |

## TRI-007: Roll/pitch rate spike [controller]

- **Severity:** high; **suspected subsystem:** controller
- **Count:** 2 events in 2 runs; value range 3.411-5.337 rad/s
- **First bad:** `fault_gain_mpc_seed2` at PX4 t = 21.59 s (7.80 s after TAKEOFF): roll/pitch rate peak 5.34 rad/s
- **Repro artifact:** `runs/analyzer_eval/fault_gain/fault_gain_mpc_seed2/px4.ulg` (run folder `runs/analyzer_eval/fault_gain/fault_gain_mpc_seed2`, scenario fault_gain, controller mpc, seed 2)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_gain --controllers mpc --seeds 2`
- **Requirements:** FC-TRK-002 (PASS), FC-POS-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_gain/fault_gain_mpc_seed1 | - | 1 | 28.41 | 14.62 |
| runs/analyzer_eval/fault_gain/fault_gain_mpc_seed2 | - | 1 | 21.59 | 7.80 |

## TRI-008: Offboard setpoint stream stops [offboard link]

- **Severity:** high; **suspected subsystem:** offboard link
- **Count:** 2 events in 2 runs; value range 1.060-1.080 s
- **First bad:** `link_loss_mpc_seed1` at PX4 t = 28.52 s (14.90 s after TAKEOFF): no setpoint published for 1080 ms (node stamp and receive time agree) at the edge of the streaming window
- **Repro artifact:** `runs/docker_check/runs/failsafe/link_loss_mpc_seed1/px4.ulg` (run folder `runs/docker_check/runs/failsafe/link_loss_mpc_seed1`, scenario link_loss, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario link_loss --controllers mpc --seeds 1`
- **Requirements:** FC-TIM-001 (PASS), FC-TIM-003 (PASS), FC-FS-001 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/docker_check/runs/failsafe/link_loss_mpc_seed1 | - | 1 | 28.52 | 14.90 |
| runs/vnv/failsafe/link_loss_mpc_seed1 | - | 1 | 28.68 | 15.02 |

## TRI-009: Mission tracking error above 0.5 m [offboard link]

- **Severity:** high; **suspected subsystem:** offboard link (secondary to command_delay in the same run)
- **Count:** 8 events in 2 runs; value range 0.735-0.936 m
- **First bad:** `fault_latency_baseline_ff_seed1` at PX4 t = 23.81 s (10.14 s after TAKEOFF): |p - p_ref| above 0.5 m for 4.76 s in MISSION (peak 0.91 m)
- **Repro artifact:** `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1`, scenario fault_latency, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_latency --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-TRK-002 (PASS), FC-TRK-003 (FAIL)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1 | - | 4 | 23.81 | 10.14 |
| runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed2 | - | 4 | 23.88 | 10.22 |

## TRI-010: Mission tracking error above 0.5 m [offboard link]

- **Severity:** high; **suspected subsystem:** offboard link (secondary to setpoint_dropout in the same run)
- **Count:** 2 events in 1 runs; value range 0.501-0.840 m
- **First bad:** `fault_dropout_baseline_ff_seed1` at PX4 t = 25.74 s (11.99 s after TAKEOFF): |p - p_ref| above 0.5 m for 2.12 s in MISSION (peak 0.84 m)
- **Repro artifact:** `runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed1`, scenario fault_dropout, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_dropout --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-TRK-002 (PASS), FC-TRK-003 (FAIL)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed1 | - | 2 | 25.74 | 11.99 |

## TRI-011: Analyzer: mission tracking RMSE / max above limit [controller]

- **Severity:** medium; **suspected subsystem:** controller
- **Count:** 10 events in 10 runs; value range 0.110-0.649 rmse_m
- **First bad:** `step_baseline_ff_seed1` at PX4 t = 13.77 s (0.00 s after TAKEOFF): analyzer tracking: RMSE 0.493 m, max 2.003 m over TAKEOFF
- **Repro artifact:** `runs/docker_check/runs/step/step_baseline_ff_seed1/px4.ulg` (run folder `runs/docker_check/runs/step/step_baseline_ff_seed1`, scenario step, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario step --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-TRK-002 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_gain/fault_gain_mpc_seed2 | - | 1 | 20.71 | 6.92 |
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1 | - | 1 | 20.49 | 6.82 |
| runs/docker_check/runs/failsafe/position_loss_mpc_seed1 | - | 1 | 21.01 | 7.15 |
| runs/docker_check/runs/step/step_baseline_ff_seed1 | - | 1 | 13.77 | 0.00 |
| runs/docker_check/runs/step/step_mpc_seed1 | - | 1 | 15.71 | 0.00 |
| runs/vnv/failsafe/position_loss_mpc_seed1 | - | 1 | 20.71 | 6.89 |
| runs/vnv/step/step_baseline_ff_seed1 | - | 1 | 13.71 | 0.00 |
| runs/vnv/step/step_baseline_ff_seed2 | - | 1 | 13.71 | 0.00 |
| runs/vnv/step/step_mpc_seed1 | - | 1 | 13.75 | 0.00 |
| runs/vnv/step/step_mpc_seed2 | - | 1 | 13.82 | 0.00 |

## TRI-012: Analyzer: velocity response lags the command [controller]

- **Severity:** medium; **suspected subsystem:** controller
- **Count:** 6 events in 6 runs; value range 1.053-1.952 lag_s
- **First bad:** `step_baseline_ff_seed1` at PX4 t = 13.77 s (0.00 s after TAKEOFF): analyzer lag: measured velocity lags the command by 1053 ms (peak correlation 0.61)
- **Repro artifact:** `runs/docker_check/runs/step/step_baseline_ff_seed1/px4.ulg` (run folder `runs/docker_check/runs/step/step_baseline_ff_seed1`, scenario step, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario step --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/docker_check/runs/step/step_baseline_ff_seed1 | - | 1 | 13.77 | 0.00 |
| runs/docker_check/runs/step/step_mpc_seed1 | - | 1 | 15.71 | 0.00 |
| runs/vnv/step/step_baseline_ff_seed1 | - | 1 | 13.71 | 0.00 |
| runs/vnv/step/step_baseline_ff_seed2 | - | 1 | 13.71 | 0.00 |
| runs/vnv/step/step_mpc_seed1 | - | 1 | 13.75 | 0.00 |
| runs/vnv/step/step_mpc_seed2 | - | 1 | 13.82 | 0.00 |

## TRI-013: Offboard setpoint stream stops [offboard link]

- **Severity:** medium; **suspected subsystem:** offboard link
- **Count:** 28 events in 4 runs; value range 0.400-0.440 s
- **First bad:** `fault_dropout_baseline_ff_seed2` at PX4 t = 24.39 s (10.34 s after TAKEOFF): no setpoint published for 420 ms (node stamp and receive time agree)
- **Repro artifact:** `runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed2/px4.ulg` (run folder `runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed2`, scenario fault_dropout, controller baseline_ff, seed 2)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_dropout --controllers baseline_ff --seeds 2`
- **Requirements:** FC-TIM-001 (PASS), FC-TIM-003 (PASS), FC-FS-001 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed1 | - | 7 | 24.37 | 10.62 |
| runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed2 | - | 7 | 24.39 | 10.34 |
| runs/analyzer_eval/fault_dropout/fault_dropout_mpc_seed1 | - | 7 | 23.89 | 10.50 |
| runs/analyzer_eval/fault_dropout/fault_dropout_mpc_seed2 | - | 7 | 27.00 | 10.58 |

## TRI-014: Collective thrust at MPC_THR_MAX while airborne [controller]

- **Severity:** medium; **suspected subsystem:** controller
- **Count:** 4 events in 4 runs; value range 0.021-0.025 duty
- **First bad:** `fault_thrust_mild_baseline_ff_seed1` at PX4 t = 16.74 s (3.08 s after TAKEOFF): thrust at MPC_THR_MAX=0.78 (or a motor >= 0.99) for 0.92 s; run duty 2.5 % of airborne time
- **Repro artifact:** `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1`, scenario fault_thrust_mild, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_thrust_mild --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-ALT-002 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1 | - | 1 | 16.74 | 3.08 |
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed2 | - | 1 | 17.63 | 3.14 |
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_mpc_seed1 | - | 1 | 17.89 | 4.06 |
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_mpc_seed2 | - | 1 | 17.80 | 4.12 |

## TRI-015: Analyzer: oscillating tracking error [controller]

- **Severity:** medium; **suspected subsystem:** controller
- **Count:** 3 events in 3 runs; value range 0.028-0.094 hp_rms_m
- **First bad:** `fault_gain_mpc_seed1` at PX4 t = 20.66 s (6.88 s after TAKEOFF): analyzer oscillation: high-passed error RMS 5.4 cm, peak 1.25 Hz holds 99 % of in-band power, zero-crossing rate 1.34 Hz
- **Repro artifact:** `runs/analyzer_eval/fault_gain/fault_gain_mpc_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_gain/fault_gain_mpc_seed1`, scenario fault_gain, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_gain --controllers mpc --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-POS-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_gain/fault_gain_mpc_seed1 | - | 1 | 20.66 | 6.88 |
| runs/analyzer_eval/fault_gain/fault_gain_mpc_seed2 | - | 1 | 20.71 | 6.92 |
| runs/docker_check/runs/failsafe/position_loss_mpc_seed1 | - | 1 | 21.01 | 7.15 |

## TRI-016: Analyzer: mission tracking RMSE / max above limit [offboard link]

- **Severity:** medium; **suspected subsystem:** offboard link (secondary to command_delay in the same run; secondary to setpoint_dropout in the same run)
- **Count:** 3 events in 3 runs; value range 0.291-0.583 rmse_m
- **First bad:** `fault_latency_baseline_ff_seed1` at PX4 t = 20.61 s (6.94 s after TAKEOFF): analyzer tracking: RMSE 0.583 m, max 0.936 m over MISSION
- **Repro artifact:** `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1`, scenario fault_latency, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_latency --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-TRK-002 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed1 | - | 1 | 20.80 | 7.05 |
| runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1 | - | 1 | 20.61 | 6.94 |
| runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed2 | - | 1 | 20.66 | 7.00 |

## TRI-017: Height and vertical velocity estimate disagree [host timing]

- **Severity:** medium; **suspected subsystem:** host timing (ULog sample gap > 4 x median period (host stall))
- **Count:** 3 events in 3 runs; value range 0.386-0.756 m
- **First bad:** `fault_latency_baseline_ff_seed2` at PX4 t = 50.63 s (36.97 s after TAKEOFF): integral of vz over 1 s differs from the height change by 0.39 m; largest ULog sample gap in the window 40 ms
- **Repro artifact:** `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed2/px4.ulg` (run folder `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed2`, scenario fault_latency, controller baseline_ff, seed 2)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_latency --controllers baseline_ff --seeds 2`
- **Requirements:** FC-ALT-001 (PASS), FC-ALT-002 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed2 | - | 1 | 50.63 | 36.97 |
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1 | - | 1 | 50.96 | 37.30 |
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed2 | - | 1 | 52.31 | 37.81 |

## TRI-018: Mission tracking error above 0.5 m [controller]

- **Severity:** medium; **suspected subsystem:** controller
- **Count:** 4 events in 3 runs; value range 0.503-0.587 m
- **First bad:** `position_loss_mpc_seed1` at PX4 t = 28.73 s (14.90 s after TAKEOFF): |p - p_ref| above 0.5 m for 0.06 s in MISSION (peak 0.59 m)
- **Repro artifact:** `runs/vnv/failsafe/position_loss_mpc_seed1/px4.ulg` (run folder `runs/vnv/failsafe/position_loss_mpc_seed1`, scenario position_loss, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario position_loss --controllers mpc --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-TRK-002 (PASS), FC-TRK-003 (FAIL)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_gain/fault_gain_mpc_seed2 | - | 2 | 29.21 | 15.42 |
| runs/docker_check/runs/failsafe/position_loss_mpc_seed1 | - | 1 | 29.01 | 15.15 |
| runs/vnv/failsafe/position_loss_mpc_seed1 | - | 1 | 28.73 | 14.90 |

## TRI-019: Analyzer: velocity response lags the command [offboard link]

- **Severity:** medium; **suspected subsystem:** offboard link (secondary to command_delay in the same run)
- **Count:** 2 events in 2 runs; value range 0.475-0.486 lag_s
- **First bad:** `fault_latency_baseline_ff_seed1` at PX4 t = 20.61 s (6.94 s after TAKEOFF): analyzer lag: measured velocity lags the command by 475 ms (peak correlation 1.00)
- **Repro artifact:** `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1`, scenario fault_latency, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_latency --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed1 | - | 1 | 20.61 | 6.94 |
| runs/analyzer_eval/fault_latency/fault_latency_baseline_ff_seed2 | - | 1 | 20.66 | 7.00 |

## TRI-020: Analyzer: oscillating tracking error [offboard link]

- **Severity:** medium; **suspected subsystem:** offboard link (secondary to command_delay in the same run)
- **Count:** 2 events in 2 runs; value range 0.022-0.027 hp_rms_m
- **First bad:** `fault_latency_mpc_seed2` at PX4 t = 20.63 s (6.93 s after TAKEOFF): analyzer oscillation: high-passed error RMS 2.7 cm, peak 0.75 Hz holds 96 % of in-band power, zero-crossing rate 1.36 Hz
- **Repro artifact:** `runs/analyzer_eval/fault_latency/fault_latency_mpc_seed2/px4.ulg` (run folder `runs/analyzer_eval/fault_latency/fault_latency_mpc_seed2`, scenario fault_latency, controller mpc, seed 2)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_latency --controllers mpc --seeds 2`
- **Requirements:** FC-TRK-001 (PASS), FC-POS-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_latency/fault_latency_mpc_seed1 | - | 1 | 21.10 | 7.00 |
| runs/analyzer_eval/fault_latency/fault_latency_mpc_seed2 | - | 1 | 20.63 | 6.93 |

## TRI-021: PX4 failsafe flag raised while airborne [PX4 failsafe]

- **Severity:** medium; **suspected subsystem:** PX4 failsafe
- **Count:** 2 events in 2 runs; value range 1.000-1.000 flag
- **First bad:** `fault_gain_baseline_ff_seed2` at PX4 t = 18.86 s (5.05 s after TAKEOFF): failsafe_flags.battery_unhealthy set while airborne; log: [failsafe] Failsafe activated
- **Repro artifact:** `runs/analyzer_eval/fault_gain/fault_gain_baseline_ff_seed2/px4.ulg` (run folder `runs/analyzer_eval/fault_gain/fault_gain_baseline_ff_seed2`, scenario fault_gain, controller baseline_ff, seed 2)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_gain --controllers baseline_ff --seeds 2`
- **Requirements:** FC-FS-001 (PASS), FC-FS-004 (PASS), FC-MODE-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_gain/fault_gain_baseline_ff_seed2 | - | 1 | 18.86 | 5.05 |
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed2 | - | 1 | 19.59 | 5.09 |

## TRI-022: PX4 failsafe flag raised while airborne [offboard link]

- **Severity:** medium; **suspected subsystem:** offboard link
- **Count:** 2 events in 2 runs; value range 1.000-1.000 flag
- **First bad:** `link_loss_mpc_seed1` at PX4 t = 29.58 s (15.96 s after TAKEOFF): failsafe_flags.offboard_control_signal_lost set while airborne; log: [failsafe] Failsafe activated
- **Repro artifact:** `runs/docker_check/runs/failsafe/link_loss_mpc_seed1/px4.ulg` (run folder `runs/docker_check/runs/failsafe/link_loss_mpc_seed1`, scenario link_loss, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario link_loss --controllers mpc --seeds 1`
- **Requirements:** FC-FS-001 (PASS), FC-FS-004 (PASS), FC-MODE-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/docker_check/runs/failsafe/link_loss_mpc_seed1 | - | 1 | 29.58 | 15.96 |
| runs/vnv/failsafe/link_loss_mpc_seed1 | - | 1 | 29.73 | 16.07 |

## TRI-023: Sustained roll/pitch rate oscillation [controller]

- **Severity:** medium; **suspected subsystem:** controller
- **Count:** 2 events in 2 runs; value range 2.447-4.081 rad/s
- **First bad:** `fault_gain_mpc_seed2` at PX4 t = 18.23 s (4.44 s after TAKEOFF): 2 s RMS of the roll/pitch rate up to 4.08 rad/s for 34.1 s
- **Repro artifact:** `runs/analyzer_eval/fault_gain/fault_gain_mpc_seed2/px4.ulg` (run folder `runs/analyzer_eval/fault_gain/fault_gain_mpc_seed2`, scenario fault_gain, controller mpc, seed 2)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_gain --controllers mpc --seeds 2`
- **Requirements:** FC-TRK-001 (PASS), FC-POS-003 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_gain/fault_gain_mpc_seed1 | - | 1 | 22.61 | 8.82 |
| runs/analyzer_eval/fault_gain/fault_gain_mpc_seed2 | - | 1 | 18.23 | 4.44 |

## TRI-024: Recorder stall: setpoints arrive late in a burst [host timing]

- **Severity:** medium; **suspected subsystem:** host timing
- **Count:** 2 events in 2 runs; value range 0.113-0.154 s
- **First bad:** `fault_thrust_mild_baseline_ff_seed1` at PX4 t = 28.78 s (15.12 s after TAKEOFF): recorder received nothing for 113 ms while the node stamps stay 20 ms apart (late burst)
- **Repro artifact:** `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1`, scenario fault_thrust_mild, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_thrust_mild --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TIM-002 (PASS), FC-TIM-003 (PASS)
- **Problem report:** PR-003 (open): Telemetry analyzer, dropouts check: 3 false positives in 22 runs without an injected dropout (gaps of 113, 154 and 679 ms).

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_thrust/fault_thrust_mpc_seed1 | - | 1 | 41.80 | 27.96 |
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1 | - | 1 | 28.78 | 15.12 |

## TRI-025: Collective thrust at MPC_THR_MAX while airborne [controller]

- **Severity:** medium; **suspected subsystem:** controller
- **Count:** 2 events in 2 runs; value range 0.003-0.004 duty
- **First bad:** `step_mpc_seed2` at PX4 t = 28.66 s (14.84 s after TAKEOFF): thrust at MPC_THR_MAX=1.00 (or a motor >= 0.99) for 0.14 s; run duty 0.4 % of airborne time
- **Repro artifact:** `runs/vnv/step/step_mpc_seed2/px4.ulg` (run folder `runs/vnv/step/step_mpc_seed2`, scenario step, controller mpc, seed 2)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario step --controllers mpc --seeds 2`
- **Requirements:** FC-TRK-001 (PASS), FC-ALT-002 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/vnv/step/step_mpc_seed1 | - | 1 | 28.67 | 14.92 |
| runs/vnv/step/step_mpc_seed2 | - | 1 | 28.66 | 14.84 |

## TRI-026: Height and vertical velocity estimate disagree [estimator]

- **Severity:** medium; **suspected subsystem:** estimator
- **Count:** 1 events in 1 runs; value range 0.273-0.273 m
- **First bad:** `fault_dropout_baseline_ff_seed1` at PX4 t = 27.59 s (13.84 s after TAKEOFF): integral of vz over 1 s differs from the height change by 0.27 m; largest ULog sample gap in the window 8 ms
- **Repro artifact:** `runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed1`, scenario fault_dropout, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_dropout --controllers baseline_ff --seeds 1`
- **Requirements:** FC-ALT-001 (PASS), FC-ALT-002 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_dropout/fault_dropout_baseline_ff_seed1 | - | 1 | 27.59 | 13.84 |

## TRI-027: Height and vertical velocity estimate disagree [estimator]

- **Severity:** medium; **suspected subsystem:** estimator
- **Count:** 1 events in 1 runs; value range 0.297-0.297 m
- **First bad:** `fault_thrust_mild_baseline_ff_seed1` at PX4 t = 47.92 s (34.26 s after TAKEOFF): integral of vz over 1 s differs from the height change by 0.30 m; largest ULog sample gap in the window 12 ms
- **Repro artifact:** `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1`, scenario fault_thrust_mild, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_thrust_mild --controllers baseline_ff --seeds 1`
- **Requirements:** FC-ALT-001 (PASS), FC-ALT-002 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1 | - | 1 | 47.92 | 34.26 |

## TRI-028: Height and vertical velocity estimate disagree [estimator]

- **Severity:** medium; **suspected subsystem:** estimator
- **Count:** 2 events in 1 runs; value range 0.325-0.371 m
- **First bad:** `fault_thrust_mild_mpc_seed2` at PX4 t = 33.43 s (19.75 s after TAKEOFF): integral of vz over 1 s differs from the height change by 0.37 m; largest ULog sample gap in the window 28 ms
- **Repro artifact:** `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_mpc_seed2/px4.ulg` (run folder `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_mpc_seed2`, scenario fault_thrust_mild, controller mpc, seed 2)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_thrust_mild --controllers mpc --seeds 2`
- **Requirements:** FC-ALT-001 (PASS), FC-ALT-002 (PASS)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_mpc_seed2 | - | 2 | 33.43 | 19.75 |

## TRI-029: Height and vertical velocity estimate disagree [host timing]

- **Severity:** medium; **suspected subsystem:** host timing (ULog sample gap > 4 x median period (host stall))
- **Count:** 1 events in 1 runs; value range 0.525-0.525 m
- **First bad:** `nominal_mpc_seed1` at PX4 t = 34.04 s (19.21 s after TAKEOFF): integral of vz over 1 s differs from the height change by 0.53 m; largest ULog sample gap in the window 40 ms
- **Repro artifact:** `runs/vnv/nominal/nominal_mpc_seed1/px4.ulg` (run folder `runs/vnv/nominal/nominal_mpc_seed1`, scenario nominal, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario nominal --controllers mpc --seeds 1`
- **Requirements:** FC-ALT-001 (PASS), FC-ALT-002 (PASS)
- **Problem report:** PR-002 (analysed): One of three MPC nominal runs (nominal_mpc_seed1) had a mission RMS error of 0.147 m (limit 0.10 m); the other two had 0.055 m and 0.051 m.

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/vnv/nominal/nominal_mpc_seed1 | - | 1 | 34.04 | 19.21 |

## TRI-030: Recorder stall: setpoints arrive late in a burst [host timing]

- **Severity:** medium; **suspected subsystem:** host timing
- **Count:** 1 events in 1 runs; value range 0.679-0.679 s
- **First bad:** `fault_thrust_mild_mpc_seed1` at PX4 t = 26.84 s (13.00 s after TAKEOFF): recorder received nothing for 679 ms while the node stamps stay 20 ms apart (late burst)
- **Repro artifact:** `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_mpc_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_mpc_seed1`, scenario fault_thrust_mild, controller mpc, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_thrust_mild --controllers mpc --seeds 1`
- **Requirements:** FC-TIM-002 (PASS), FC-TIM-003 (PASS)
- **Problem report:** PR-003 (open): Telemetry analyzer, dropouts check: 3 false positives in 22 runs without an injected dropout (gaps of 113, 154 and 679 ms).

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_mpc_seed1 | - | 1 | 26.84 | 13.00 |

## TRI-031: Mission tracking error above 0.5 m [controller]

- **Severity:** medium; **suspected subsystem:** controller
- **Count:** 1 events in 1 runs; value range 0.544-0.544 m
- **First bad:** `fault_thrust_mild_baseline_ff_seed1` at PX4 t = 47.34 s (33.68 s after TAKEOFF): |p - p_ref| above 0.5 m for 0.06 s in MISSION (peak 0.54 m)
- **Repro artifact:** `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1/px4.ulg` (run folder `runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1`, scenario fault_thrust_mild, controller baseline_ff, seed 1)
- **Re-run:** `ros2 run px4_offboard_eval run_experiments --out runs/repro --scenario fault_thrust_mild --controllers baseline_ff --seeds 1`
- **Requirements:** FC-TRK-001 (PASS), FC-TRK-002 (PASS), FC-TRK-003 (FAIL)
- **Problem report:** none matches

| Run | Release | Events | First bad [PX4 s] | After TAKEOFF [s] |
|---|---|---|---|---|
| runs/analyzer_eval/fault_thrust_mild/fault_thrust_mild_baseline_ff_seed1 | - | 1 | 47.34 | 33.68 |
