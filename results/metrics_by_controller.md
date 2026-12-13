## Tracking (MISSION phase), mean ± std over seeds

| Controller | Runs (complete) | Mission RMSE [m] | Max error [m] | RMSE xy / z [m] | Mission time [s] | Arm-to-disarm [s] |
|---|---|---|---|---|---|---|
| baseline_pos | 5 (5) | 1.584 ± 0.007 | 2.566 ± 0.019 | 1.573 ± 0.007 / 0.189 ± 0.002 | 30.6 ± 0.0 | 45.6 ± 0.2 |
| baseline_ff | 5 (5) | 0.149 ± 0.006 | 0.301 ± 0.012 | 0.140 ± 0.006 / 0.052 ± 0.001 | 30.6 ± 0.0 | 45.7 ± 0.1 |
| mpc | 5 (5) | 0.054 ± 0.001 | 0.222 ± 0.011 | 0.042 ± 0.001 / 0.034 ± 0.001 | 30.6 ± 0.0 | 45.7 ± 0.1 |

## Timing

| Controller | Setpoint rate [Hz] | Setpoint period std [ms] | Setpoint period p99 |dev| [ms] | Max gap [ms] | Loop period std [ms] | Latency median / p99 [ms] | Runs with usable time sync | Latency samples excluded (time-sync) | Command RTT median / max [ms] | MPC solve mean / p99 [ms] |
|---|---|---|---|---|---|---|---|---|---|---|
| baseline_pos | 50.00 ± 0.00 | 0.27 ± 0.04 | 0.92 ± 0.12 | 22.5 ± 0.6 | 0.08 ± 0.03 | 4.08 ± 0.49 / 7.31 ± 1.91 | 5/5 | 0.317 ± 0.111 | 11.6 ± 3.9 / 14.3 ± 3.0 | n/a / n/a |
| baseline_ff | 50.00 ± 0.00 | 0.25 ± 0.02 | 0.85 ± 0.06 | 22.2 ± 0.7 | 0.08 ± 0.01 | 4.16 ± 0.17 / 7.78 ± 1.82 | 4/5 | 0.345 ± 0.089 | 8.4 ± 3.2 / 11.0 ± 1.7 | n/a / n/a |
| mpc | 50.00 ± 0.00 | 0.25 ± 0.03 | 0.87 ± 0.07 | 22.0 ± 0.9 | 0.07 ± 0.01 | 4.25 ± 0.41 / 7.84 ± 1.37 | 5/5 | 0.294 ± 0.102 | 9.4 ± 1.9 / 13.6 ± 3.2 | 0.094 ± 0.003 / 0.168 ± 0.010 |
