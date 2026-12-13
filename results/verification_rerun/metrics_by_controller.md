## Tracking (MISSION phase), mean ± std over seeds

| Controller | Runs (complete) | Mission RMSE [m] | Max error [m] | RMSE xy / z [m] | Mission time [s] | Arm-to-disarm [s] |
|---|---|---|---|---|---|---|
| baseline_pos | 5 (5) | 1.586 ± 0.014 | 2.581 ± 0.038 | 1.575 ± 0.014 / 0.190 ± 0.005 | 30.6 ± 0.0 | 45.6 ± 0.1 |
| baseline_ff | 5 (5) | 0.154 ± 0.007 | 0.311 ± 0.017 | 0.144 ± 0.007 / 0.054 ± 0.003 | 30.6 ± 0.0 | 45.6 ± 0.1 |
| mpc | 5 (5) | 0.055 ± 0.001 | 0.228 ± 0.007 | 0.042 ± 0.001 / 0.035 ± 0.001 | 30.6 ± 0.0 | 45.6 ± 0.1 |

## Timing

| Controller | Setpoint rate [Hz] | Setpoint period std [ms] | Setpoint period p99 |dev| [ms] | Max gap [ms] | Loop period std [ms] | Latency median / p99 [ms] | Runs with usable time sync | Latency samples excluded (time-sync) | Command RTT median / max [ms] | MPC solve mean / p99 [ms] |
|---|---|---|---|---|---|---|---|---|---|---|
| baseline_pos | 50.00 ± 0.00 | 0.85 ± 0.48 | 3.23 ± 2.15 | 31.3 ± 9.4 | 0.34 ± 0.34 | 4.51 ± 0.62 / 18.15 ± 8.64 | 3/5 | 0.445 ± 0.242 | 10.4 ± 1.6 / 15.2 ± 1.4 | n/a / n/a |
| baseline_ff | 50.00 ± 0.00 | 0.37 ± 0.12 | 1.35 ± 0.52 | 23.9 ± 2.3 | 1.27 ± 2.26 | 5.83 ± 2.17 / 20.19 ± 21.80 | 5/5 | 0.307 ± 0.090 | 12.0 ± 4.4 / 15.7 ± 4.4 | n/a / n/a |
| mpc | 50.00 ± 0.00 | 1.89 ± 3.16 | 3.01 ± 3.37 | 88.4 ± 137.2 | 0.17 ± 0.10 | 6.42 ± 4.16 / 19.28 ± 10.30 | 4/5 | 0.290 ± 0.087 | 12.3 ± 1.4 / 15.9 ± 2.3 | 0.115 ± 0.011 / 0.273 ± 0.072 |
