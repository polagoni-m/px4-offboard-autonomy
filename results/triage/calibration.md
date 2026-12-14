# Triage calibration statistics

Development runs only (seed 99): runs/dev and runs/triage_dev. These numbers set the CALIB values in vnv/triage/rules.yaml before any evaluation run was scanned.

| Run | Scenario | Extra PX4 params | Loop-gain fault | Rate peak [rad/s] | Rate 2 s RMS max [rad/s] | Height/vz 1 s mismatch max [m] | cpuload max | Command delay [s] |
|---|---|---|---|---|---|---|---|---|
| runs/dev/drop/fault_dropout_mpc_seed99 | fault_dropout | - | no | 0.5151 | 0.1579 | 0.3363 | 0.4 | 0.01 |
| runs/dev/gain10/nominal_mpc_seed99 | nominal | MPC_XY_VEL_P_ACC=10 | yes | 5.8717 | 4.245 | 0.1485 | 0.36 | 0.01 |
| runs/dev/gain6/nominal_mpc_seed99 | nominal | MPC_XY_VEL_P_ACC=6 | yes | 5.4098 | 4.1477 | 0.2874 | 0.38 | 0.01 |
| runs/dev/lat/fault_latency_baseline_ff_seed99 | fault_latency | - | no | 0.8181 | 0.5054 | 0.1868 | 0.38 | 0.24 |
| runs/dev/lat/fault_latency_mpc_seed99 | fault_latency | - | no | 0.1802 | 0.0971 | 0.4844 | 0.38 | 0.28 |
| runs/dev/step_baseline_ff_seed99 | step | - | no | 1.905 | 0.508 | 0.0967 | 0.36 | 0.0 |
| runs/dev/step_mpc_seed99 | step | - | no | 1.264 | 0.523 | 0.1325 | 0.4 | 0.01 |
| runs/dev/thr065/nominal_mpc_seed99 | nominal | MPC_THR_MAX=0.65 | no | 0.6937 | 0.1464 | 0.0245 | 0.3469 | 0.01 |
| runs/dev/thr072/nominal_mpc_seed99 | nominal | MPC_THR_MAX=0.72 | no | 0.3648 | 0.1737 | 0.0707 | 0.38 | 0.01 |
| runs/dev/thr078/nominal_mpc_seed99 | nominal | MPC_THR_MAX=0.78 | no | 0.1133 | 0.0716 | 0.1082 | 0.38 | 0.01 |
| runs/triage_dev/rate045/nominal_mpc_seed99 | nominal | MC_ROLLRATE_P=0.45 MC_PITCHRATE_P=0.45 | yes | 0.1652 | 0.0711 | 0.1329 | 0.4 | 0.01 |
| runs/triage_dev/rate090/nominal_mpc_seed99 | nominal | MC_ROLLRATE_P=0.9 MC_PITCHRATE_P=0.9 | yes | 1.6822 | 0.8064 | 0.0572 | 0.32 | 0.0 |

## Derived thresholds

- rates.spike_rad_s = 1.5 x 1.905 (largest peak, runs without a loop-gain fault) = 2.86
- rates.sustained_rms_rad_s = 1.5 x 0.523 = 0.78
- estimator.max_mismatch_m = 2 x median of per-run worst (0.133) = 0.27
- host.cpu_load = 2 x 0.4 = 0.80
- command_delay: runs without a delay fault 0.0..0.01 s, latency runs [0.24, 0.28] s -> max_delay_s 0.10 (5 control ticks)
